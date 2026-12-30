// SPDX-License-Identifier: GPL-2.0-or-later
//! MT6885 L1 search scheduling and location reports.
use crate::{
    nav::{Navigation, UNIX_OFFSET, WEEK},
    protocol::{Transport, invalid, words},
    solve::{self, Channel, Observation},
};
use std::{collections::VecDeque, io};

#[derive(Default)]
pub struct Engine {
    nav: [Navigation; 32],
    channels: [Channel; 32],
    temp: Option<u16>,
    last_ms: Option<u32>,
    recent: VecDeque<[f64; 3]>,
    last_time: i64,
    pub epochs: u64,
    peak: usize,
    synced: usize,
    clean: u64,
    fixes: u64,
}
impl Engine {
    fn command(&self, link: &mut impl Transport, ms: u32, now: f64) -> io::Result<()> {
        let temp = self.temp.ok_or_else(|| invalid("missing L1 temperature"))?;
        let next = ms.wrapping_add(1000);
        link.send(0xfe00, &words(&[(next >> 16) as u16, next as u16]))?;
        // No learned oscillator correction at cold start.
        let mut dcxo = vec![0];
        for t in [temp.wrapping_sub(800), temp, temp.wrapping_add(800)] {
            dcxo.extend(words(&[t, 0, 0, 0]));
        }
        link.send(0xfe10, &dcxo)?;
        let z = (((now + 1.) % WEEK) / 1.5) as u32 as u16;
        let mut time = words(&[0xfffd, 0xffff, 0x1bb4, 0, 0]);
        time.extend([0, 1, 0]);
        time.extend(words(&[z, 0]));
        link.send(0xfe01, &time)?;
        link.send(0xfe03, &[0, 0])?;
        // Preserve tracks and ongoing acquisitions. Rotate the remaining
        // slots to cover the eight PRNs outside each 24-channel window.
        let first = (self.epochs / 55 % 4) as usize * 8;
        let order = (0..32).filter(|&i| self.channels[i].state >= 12).chain(
            (first..32)
                .chain(0..first)
                .filter(|&i| self.channels[i].state < 12),
        );
        let mut search = vec![1, 0x2e];
        for i in order.take(24) {
            search.extend([i as u8 + 1, 1]);
        }
        link.send(0xfe03, &search)?;
        link.send(0xfe1c, &[])?;
        link.send(0xfe05, &[0x29, 0])
    }
    pub fn feed(
        &mut self,
        link: &mut impl Transport,
        kind: u16,
        p: &[u8],
        now: f64,
    ) -> io::Result<Option<[u8; 108]>> {
        match kind {
            0xfe42 if p.len() == 46 => self.temp = Some(u16::from_le_bytes([p[12], p[13]])),
            0xfe29 if p.len() == 67 && p[2] == 1 && (1..=32).contains(&p[1]) => {
                self.channels[usize::from(p[1] - 1)] = Channel::parse(p)
            }
            0xfe2b if p.len() == 46 && (1..=32).contains(&p[2]) => {
                self.clean += u64::from(self.nav[usize::from(p[2] - 1)].feed(p, now));
            }
            0xfe2c => {
                if p.len() != 54 {
                    return Err(invalid("bad L1 clock report"));
                }
                let ms = u32::from_le_bytes([p[2], p[3], p[0], p[1]]);
                if self.last_ms.replace(ms) == Some(ms) {
                    self.channels.fill(Channel::default());
                    return Ok(None);
                }
                self.command(link, ms, now)?;
                return Ok(Some(self.epoch(now)));
            }
            _ => {}
        }
        Ok(None)
    }
    fn epoch(&mut self, now: f64) -> [u8; 108] {
        let tow = now % WEEK;
        let mut out = [0; 108];
        out[..4].copy_from_slice(b"OGP1");
        let mut obs = Vec::new();
        let mut used = Vec::new();
        let (mut locked, mut synced) = (0, 0);
        for (i, m) in self.channels.iter().enumerate() {
            if m.state != 64 {
                continue;
            }
            locked += 1;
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
        self.channels.fill(Channel::default());
        self.epochs += 1;
        self.peak = self.peak.max(locked);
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
            self.epochs, self.peak, self.synced, self.clean, count, self.fixes
        );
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
                gps.feed(&mut mock, 0xfe2b, &data, t).unwrap();
            }
            assert_eq!(gps.nav.iter().any(|n| n.orbit(now).is_some()), offset == 30);
        }
        gps.feed(&mut mock, 0xfe42, &[0; 46], now).unwrap();
        for i in 0..4u8 {
            let t = now + f64::from(i);
            for (_, p) in frames.iter().filter(|(tag, _)| *tag == i.to_string()) {
                gps.feed(&mut mock, 0xfe29, p, t).unwrap();
            }
            let mut clock = [0; 54];
            clock[2] = i;
            let report = gps.feed(&mut mock, 0xfe2c, &clock, t).unwrap().unwrap();
            assert_eq!(&report[..4], b"OGP1");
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
                report[44..]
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
