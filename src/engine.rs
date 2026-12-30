// SPDX-License-Identifier: GPL-2.0-or-later
//! MT6885 L1 and L5 search scheduling and location reports.
use crate::{
    nav::{Navigation, UNIX_OFFSET, WEEK},
    protocol::{Band, Transport, invalid, words},
    solve::{self, Channel, Observation},
};
use std::{collections::VecDeque, io};

pub const V1_SIZE: usize = 108;
pub const V2_SIZE: usize = V1_SIZE + 64;
// Re-arm a slightly mistimed DSP at the same target as its peer. The
// tolerance for actually pairing measurements is much narrower.
const REARM_MS: i32 = 100;
const PAIR_MS: u32 = 2;

#[derive(Default)]
struct Tracker {
    channels: [Channel; 32],
    temp: Option<u16>,
    last_ms: Option<u32>,
    epochs: u64,
    peak: usize,
    measurements: u64,
    candidates: u64,
    peak_state: u8,
    placeholders: u64,
    lock_reports: u64,
    strongest: u8,
    priority: u32,
}

#[derive(Default)]
pub struct Engine {
    nav: [Navigation; 32],
    l1: Tracker,
    l5: Tracker,
    paired: u64,
    close: u64,
    synchronous: u64,
    matched: u64,
    near: u64,
    continuous: u64,
    last_pair: [Option<u32>; 32],
    recent: VecDeque<[f64; 3]>,
    last_time: i64,
    synced: usize,
    clean: u64,
    fixes: u64,
}
impl Tracker {
    fn commands(&self, ms: u32, now: f64) -> io::Result<[(u16, Vec<u8>); 5]> {
        let temp = self.temp.ok_or_else(|| invalid("missing temperature"))?;
        let next = ms.wrapping_add(1000);
        let tick = words(&[(next >> 16) as u16, next as u16]);
        // No learned oscillator correction at cold start.
        let mut dcxo = vec![0];
        for t in [temp.wrapping_sub(800), temp, temp.wrapping_add(800)] {
            dcxo.extend(words(&[t, 0, 0, 0]));
        }
        // E1 FE01 includes a full Z count, high half-word first, and
        // three trailing mode bytes. The older 17-byte form drops the MSBs.
        let z = (((now + 1.) % WEEK) / 1.5) as u32;
        let mut time = words(&[0xfffd, 0xffff, 0x1bb4, 0, 0]);
        time.push(0);
        time.extend(words(&[(z >> 16) as u16, z as u16]));
        time.extend([0; 3]);
        // Keep active acquisitions first. Prefer satellites heard on L1
        // for the second receiver, then rotate the remaining search slots.
        let first = (self.epochs.saturating_sub(1) / 55 % 4) as usize * 8;
        let rank = |i: usize| {
            if self.channels[i].state >= 12 {
                0
            } else if self.priority & (1 << i) != 0 {
                1
            } else {
                2
            }
        };
        let mut search = vec![1, 0];
        for i in (0..3)
            .flat_map(|r| (first..32).chain(0..first).filter(move |&i| rank(i) == r))
            .take(24)
        {
            search.extend([i as u8 + 1, 1]);
            search[1] += 1;
        }
        Ok([
            (0xfe00, tick),
            (0xfe10, dcxo),
            (0xfe01, time),
            (0xfe03, vec![0, 0]),
            (0xfe03, search),
        ])
    }
    fn feed(&mut self, band: Band, kind: u16, p: &[u8]) -> io::Result<bool> {
        let (thermal, clock) = match band {
            Band::L1 => (46, 54),
            Band::L5 => (42, 47),
        };
        match kind {
            0xfe42 if p.len() == thermal => self.temp = Some(u16::from_le_bytes([p[12], p[13]])),
            0xfe29 if p.len() == 67 && p[2] == 1 && (1..=32).contains(&p[1]) => {
                self.measurements += 1;
                self.candidates += u64::from(p[6] >= 12);
                self.peak_state = self.peak_state.max(p[6]);
                self.lock_reports += u64::from(p[6] == 64);
                self.strongest = self.strongest.max(p[3]);
                self.channels[usize::from(p[1] - 1)] = Channel::parse(p)
            }
            0xfe29 => self.placeholders += 1,
            0xfe2c => {
                if p.len() != clock {
                    return Err(invalid("bad GPS clock report"));
                }
                let ms = u32::from_le_bytes([p[2], p[3], p[0], p[1]]);
                if self.last_ms == Some(ms) || self.temp.is_none() {
                    self.channels.fill(Channel::default());
                    return Ok(false);
                }
                self.last_ms = Some(ms);
                self.epochs += 1;
                self.peak = self
                    .peak
                    .max(self.channels.iter().filter(|c| c.state == 64).count());
                return Ok(true);
            }
            _ => {}
        }
        Ok(false)
    }
}

impl Engine {
    pub fn epochs(&self) -> u64 {
        self.l1.epochs
    }

    pub fn feed(&mut self, band: Band, kind: u16, p: &[u8], now: f64) -> io::Result<bool> {
        if band == Band::L5 {
            return self.l5.feed(band, kind, p);
        }
        if kind == 0xfe2b && p.len() == 46 && (1..=32).contains(&p[2]) {
            self.clean += u64::from(self.nav[usize::from(p[2] - 1)].feed(p, now));
        }
        let ready = self.l1.feed(band, kind, p)?;
        if ready {
            self.l5.priority = self
                .l1
                .channels
                .iter()
                .enumerate()
                .fold(0, |mask, (i, c)| mask | (u32::from(c.state == 64) << i));
        }
        Ok(ready)
    }

    // Both links need the same target time. Arm both with FE1C before
    // letting either DSP start the next measurement with FE05.
    pub fn schedule<T: Transport>(
        &self,
        l1: &mut T,
        mut l5: Option<&mut T>,
        now: f64,
    ) -> io::Result<()> {
        let tick = self.l1.last_ms.ok_or_else(|| invalid("missing L1 tick"))?;
        let commands = if l5.is_some()
            && self
                .l5
                .last_ms
                .is_some_and(|b| (b.wrapping_sub(tick) as i32).unsigned_abs() <= REARM_MS as u32)
        {
            Some(self.l5.commands(tick, now)?)
        } else {
            l5 = None;
            None
        };
        for (i, (id, payload)) in self.l1.commands(tick, now)?.iter().enumerate() {
            l1.send(*id, payload)?;
            if let (Some(second), Some(other)) = (&mut l5, &commands) {
                second.send(other[i].0, &other[i].1)?;
            }
        }
        for (id, payload) in [(0xfe1c, &[][..]), (0xfe05, &[0x29, 0][..])] {
            l1.send(id, payload)?;
            if let Some(second) = &mut l5 {
                second.send(id, payload)?;
            }
        }
        Ok(())
    }

    // Both DSPs report the same millisecond counter, sometimes 2 ms apart.
    // Consume a missing epoch on its own link, retaining a future one until
    // the other link catches up. Never reuse the previous second's tracks.
    pub fn needs_l5(&mut self) -> bool {
        if matches!((self.l1.last_ms, self.l5.last_ms), (Some(a),Some(b)) if (a.wrapping_sub(b) as i32) <= REARM_MS)
        {
            return false;
        }
        self.l5.channels.fill(Channel::default());
        true
    }
    pub fn epoch(&mut self, now: f64) -> [u8; V2_SIZE] {
        let mut out = [0; V2_SIZE];
        out[..4].copy_from_slice(b"OGP2");
        if let (Some(a), Some(b)) = (self.l1.last_ms, self.l5.last_ms) {
            let skew = b.wrapping_sub(a) as i32;
            if skew.unsigned_abs() <= PAIR_MS {
                self.matched += 1;
                self.synchronous += u64::from(skew == 0);
                for (i, (l1, l5)) in self
                    .l1
                    .channels
                    .iter()
                    .zip(self.l5.channels.iter())
                    .enumerate()
                {
                    if l5.state == 64 {
                        out[V1_SIZE + 2 * i] = l5.cn0;
                        out[V1_SIZE + 2 * i + 1] =
                            1 | (u8::from(self.nav[i].orbit(now).is_some()) << 2);
                    }
                    if let Some(d) = l1.range_difference(l5, skew) {
                        self.paired += 1;
                        self.close += u64::from(d.abs() < 100.);
                        self.near += u64::from(d.abs() < 30.);
                        if d.abs() < 100.
                            && self.last_pair[i].is_some_and(|ms| a.wrapping_sub(ms) == 1000)
                        {
                            self.continuous += 1;
                        }
                        self.last_pair[i] = (d.abs() < 100.).then_some(a);
                    }
                }
                self.l5.channels.fill(Channel::default());
            }
        }
        let tow = now % WEEK;
        let mut obs = Vec::new();
        let mut used = Vec::new();
        let mut synced = 0;
        for (i, m) in self.l1.channels.iter().enumerate() {
            if m.state != 64 {
                continue;
            }
            let orbit = self.nav[i].orbit(now);
            out[44 + 2 * i] = m.cn0;
            out[45 + 2 * i] = 1 | (u8::from(orbit.is_some()) << 2);
            if let Some(tx) = m.transmit(tow) {
                synced += 1;
                if let Some(o) = orbit {
                    obs.push(Observation::new(o, tx, tow));
                    used.push(i);
                }
            }
        }
        self.l1.channels.fill(Channel::default());
        self.synced = self.synced.max(synced);
        let Some(solution) = solve::solve(&obs) else {
            self.recent.clear();
            return out;
        };
        let time = ((now - solution.bias + UNIX_OFFSET) * 1000.).round() as i64;
        if time <= self.last_time || time - self.last_time > 2500 {
            self.recent.clear();
        }
        self.last_time = time;
        if self.recent.len() == 3 {
            self.recent.pop_front();
        }
        self.recent.push_back(solution.pos);
        if self.recent.len() < 3
            || self
                .recent
                .iter()
                .any(|&p| solve::distance(p, solution.pos) >= 100.)
        {
            return out;
        }
        self.fixes += 1;
        out[4..12].copy_from_slice(&time.to_le_bytes());
        let [lat, lon, h] = solution.geodetic;
        for (field, value) in
            out[12..44]
                .as_chunks_mut::<8>()
                .0
                .iter_mut()
                .zip([lat, lon, h, solution.hdop])
        {
            field.copy_from_slice(&value.to_le_bytes());
        }
        for i in used {
            out[45 + 2 * i] |= 2;
        }
        out
    }
    pub fn report(&self, now: f64) {
        let count = self.nav.iter().filter(|n| n.orbit(now).is_some()).count();
        eprintln!(
            "epochs={} peak_locked={} peak_synced={} clean_lnav={} orbits={} stable_epochs={}",
            self.l1.epochs, self.l1.peak, self.synced, self.clean, count, self.fixes
        );
        if self.l5.epochs > 0 {
            eprintln!(
                "l5_epochs={} l5_peak_locked={} paired={} within_100m={} measurements={} lock_reports={} peak_cn0={} candidates={} peak_state={} other_channels={}",
                self.l5.epochs,
                self.l5.peak,
                self.paired,
                self.close,
                self.l5.measurements,
                self.l5.lock_reports,
                self.l5.strongest,
                self.l5.candidates,
                self.l5.peak_state,
                self.l5.placeholders
            );
            eprintln!(
                "matched={} simultaneous={} within_30m={} consecutive={}",
                self.matched, self.synchronous, self.near, self.continuous
            );
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    struct Mock(Vec<(u16, Vec<u8>)>);
    impl Transport for Mock {
        fn send(&mut self, id: u16, p: &[u8]) -> io::Result<()> {
            self.0.push((id, p.to_vec()));
            Ok(())
        }
        fn receive(&mut self) -> io::Result<(u16, Vec<u8>)> {
            unreachable!()
        }
    }
    #[test]
    fn e1_clock_and_search_payloads() {
        let mut t = Tracker {
            temp: Some(24500),
            priority: 1 << 31,
            ..Tracker::default()
        };
        t.channels[23].state = 24;
        let commands = t.commands(0, 150000. - 1.).unwrap();
        let time = &commands[2].1;
        assert_eq!(time.len(), 18);
        assert_eq!(&time[11..15], &words(&[1, 34464]));
        let list = &commands[4].1;
        assert_eq!(list[1] as usize, (list.len() - 2) / 2);
        assert_eq!(&list[..6], &[1, 24, 24, 1, 32, 1]);
        let mut mask = 0u32;
        for entry in list[2..].as_chunks::<2>().0 {
            mask |= 1 << (entry[0] - 1);
        }
        assert_eq!(mask.count_ones(), 24);
    }
    #[test]
    fn separate_search_clocks_and_satellites() {
        let mut gps = Engine::default();
        let mut mock = Mock(vec![]);
        let now = WEEK * 2400. + 8.;
        let mut ch = [0u8; 67];
        ch[1..4].copy_from_slice(&[3, 1, 35]);
        ch[6] = 64;
        for (band, thermal, len, tick) in
            [(Band::L1, 46, 54, 0u32), (Band::L5, 42, 47, u32::MAX - 1)]
        {
            let mut clock = vec![0; len];
            clock[..4].copy_from_slice(&tick.rotate_left(16).to_le_bytes());
            gps.feed(band, 0xfe42, &vec![0; thermal], now).unwrap();
            gps.feed(band, 0xfe29, &ch, now).unwrap();
            assert!(gps.feed(band, 0xfe2c, &clock, now).unwrap());
        }
        let mut second = Mock(vec![]);
        gps.schedule(&mut mock, Some(&mut second), now).unwrap();
        assert_eq!(mock.0.len(), 7);
        assert_eq!(second.0.len(), 7);
        assert_eq!(mock.0[0].1, words(&[0, 1000]));
        assert_eq!(mock.0[0], second.0[0]);
        assert!(!gps.needs_l5());
        let report = gps.epoch(now);
        assert_eq!(&report[48..50], &[35, 1]);
        assert_eq!(&report[V1_SIZE + 4..V1_SIZE + 6], &[35, 1]);
        assert_eq!(gps.paired, 1);
        assert!(gps.l5.channels.iter().all(|m| m.state == 0));
        gps.l1.last_ms = Some(500);
        gps.l5.last_ms = Some(488);
        gps.l5.channels[2] = Channel::parse(&ch);
        assert!(!gps.needs_l5());
        gps.schedule(&mut mock, Some(&mut second), now + 0.5)
            .unwrap();
        assert_eq!(second.0[7].1, words(&[0, 1500]));
        assert_eq!(gps.epoch(now + 0.5)[V1_SIZE..], [0; 64]);
        gps.l1.last_ms = Some(1000);
        assert!(gps.needs_l5());
        gps.l5.last_ms = Some(2000);
        gps.l5.channels[2] = Channel::parse(&ch);
        assert!(!gps.needs_l5());
        assert_eq!(gps.epoch(now + 1.)[V1_SIZE..], [0; 64]);
        assert_eq!(gps.l5.channels[2].state, 64);
        assert_eq!(gps.paired, 1);
        gps.l1.last_ms = Some(2000);
        assert_eq!(gps.epoch(now + 2.)[V1_SIZE + 4..V1_SIZE + 6], [35, 1]);
        assert_eq!(gps.l5.channels[2].state, 0);
        assert!(gps.feed(Band::L5, 0xfe2c, &[0; 54], now).is_err());
    }
    #[test]
    fn synthetic_cold_start() {
        // tests/native_vectors.py generates these frames from a simulated
        // receiver at Greenwich. No measurements from real users are stored.
        let now = 2444. * WEEK + 208800.;
        let mut gps = Engine::default();
        let mut mock = Mock(vec![]);
        let frames: Vec<_> = include_str!("../tests/greenwich.txt")
            .lines()
            .map(|line| {
                let (key, hex) = line.split_once(' ').unwrap();
                (
                    key,
                    (0..hex.len())
                        .step_by(2)
                        .map(|i| u8::from_str_radix(&hex[i..i + 2], 16).unwrap())
                        .collect::<Vec<_>>(),
                )
            })
            .collect();
        for offset in [0, 0, 30] {
            for (_, p) in frames.iter().filter(|(tag, _)| *tag == "nav") {
                let mut data = p.clone();
                let how = ((data[10] as u32) << 16 | (data[13] as u32) << 8 | data[12] as u32)
                    + ((offset / 6) << 7);
                data[10] = (how >> 16) as u8;
                data[13] = (how >> 8) as u8;
                data[12] = how as u8;
                let t = 2444. * WEEK + f64::from((how >> 7) * 6);
                gps.feed(Band::L1, 0xfe2b, &data, t).unwrap();
            }
            assert_eq!(gps.nav.iter().any(|n| n.orbit(now).is_some()), offset == 30);
        }
        gps.feed(Band::L1, 0xfe42, &[0; 46], now).unwrap();
        for i in 0..4u8 {
            let t = now + f64::from(i);
            for (_, p) in frames.iter().filter(|(tag, _)| *tag == i.to_string()) {
                gps.feed(Band::L1, 0xfe29, p, t).unwrap();
            }
            let mut clock = [0; 54];
            clock[2] = i;
            assert!(gps.feed(Band::L1, 0xfe2c, &clock, t).unwrap());
            gps.schedule(&mut mock, None, t).unwrap();
            let report = gps.epoch(t);
            assert_eq!(&report[..4], b"OGP2");
            assert_eq!(report[V1_SIZE..], [0; 64]);
            let time = i64::from_le_bytes(report[4..12].try_into().unwrap());
            if i != 2 {
                assert_eq!(time, 0);
                continue;
            }
            assert_eq!(time, ((t + UNIX_OFFSET) * 1000.) as i64);
            let field = |j: usize| f64::from_le_bytes(report[j..j + 8].try_into().unwrap());
            assert!((field(12) - 51.4769).abs() < 0.0001 && (field(20) + 0.0005).abs() < 0.0001);
            assert!((field(28) - 70.).abs() < 25. && (0.1..10.).contains(&field(36)));
            assert!(
                report[44..V1_SIZE]
                    .as_chunks::<2>()
                    .0
                    .iter()
                    .filter(|p| p[1] == 7)
                    .count()
                    >= 4
            );
        }
        assert_eq!(mock.0.len(), 28);
        assert_eq!(mock.0[4].1.len(), 50);
        assert_eq!(mock.0[6], (0xfe05, vec![0x29, 0]));
    }
}
