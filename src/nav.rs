// SPDX-License-Identifier: GPL-2.0-or-later
//! GPS LNAV subframes 1–3, broadcast orbit and satellite clock (IS-GPS-200).
use std::f64::consts::PI;

pub const WEEK: f64 = 604800.;
pub const OMEGA: f64 = 7.2921151467e-5;
// GPS time started on 1980-01-06 and has led UTC by 18 s since 2017.
pub const UNIX_OFFSET: f64 = 315964800. - 18.;

pub fn wrap(seconds: f64) -> f64 {
    seconds - WEEK * (seconds / WEEK).round()
}

#[derive(Clone, Copy)]
struct Frame([u32; 10]);
impl Frame {
    // The DSP has already removed D30* inversion. Each word has 24 data
    // bits, numbered from one, followed by no parity in this representation.
    fn bits(self, first: usize, count: usize) -> u32 {
        (first - 1..first - 1 + count).fold(0, |value, i| {
            (value << 1) | ((self.0[i / 24] >> (23 - i % 24)) & 1)
        })
    }
    fn signed(self, first: usize, count: usize, scale: i32) -> f64 {
        let shift = 32 - count;
        let field = (self.bits(first, count) << shift) as i32 >> shift;
        f64::from(field) * 2f64.powi(scale)
    }
}

#[derive(Clone, Copy, PartialEq)]
pub struct Orbit {
    issue: u32,
    week: u32,
    toe: f64,
    toc: f64,
    af0: f64,
    af1: f64,
    af2: f64,
    tgd: f64,
    sqrt_a: f64,
    e: f64,
    dn: f64,
    m0: f64,
    i0: f64,
    idot: f64,
    omega0: f64,
    omegadot: f64,
    w: f64,
    cuc: f64,
    cus: f64,
    crc: f64,
    crs: f64,
    cic: f64,
    cis: f64,
}
impl Orbit {
    fn decode([a, b, c]: [Frame; 3], now: f64) -> Option<Self> {
        let issue = a.bits(71, 2) << 8 | a.bits(169, 8);
        if a.bits(65, 6) != 0
            || a.bits(61, 4) == 15
            || issue & 255 != b.bits(49, 8)
            || issue & 255 != c.bits(217, 8)
        {
            return None;
        }
        let o = Self {
            issue,
            week: a.bits(49, 10),
            toe: f64::from(b.bits(217, 16) * 16),
            toc: f64::from(a.bits(177, 16) * 16),
            af0: a.signed(217, 22, -31),
            af1: a.signed(201, 16, -43),
            af2: a.signed(193, 8, -55),
            tgd: a.signed(161, 8, -31),
            sqrt_a: f64::from(b.bits(185, 32)) * 2f64.powi(-19),
            e: f64::from(b.bits(137, 32)) * 2f64.powi(-33),
            dn: b.signed(73, 16, -43) * PI,
            m0: b.signed(89, 32, -31) * PI,
            i0: c.signed(113, 32, -31) * PI,
            idot: c.signed(225, 14, -43) * PI,
            omega0: c.signed(65, 32, -31) * PI,
            omegadot: c.signed(193, 24, -43) * PI,
            w: c.signed(161, 32, -31) * PI,
            cuc: b.signed(121, 16, -29),
            cus: b.signed(169, 16, -29),
            crc: c.signed(145, 16, -5),
            crs: b.signed(57, 16, -5),
            cic: c.signed(49, 16, -29),
            cis: c.signed(97, 16, -29),
        };
        ((5100.0..5200.).contains(&o.sqrt_a)
            && o.e < 0.05
            && (0.85..1.05).contains(&o.i0)
            && o.af0.abs() < 1e-3
            && o.week == ((now / WEEK) as u32 & 1023)
            && o.toe < WEEK
            && o.toc < WEEK
            && o.current(now % WEEK))
        .then_some(o)
    }
    fn current(&self, tow: f64) -> bool {
        wrap(tow - self.toe).abs() <= 7200. && wrap(tow - self.toc).abs() <= 7200.
    }
    // Earth-fixed position in metres and L1 clock correction in seconds.
    pub fn satellite(&self, tx: f64) -> ([f64; 3], f64) {
        let a = self.sqrt_a * self.sqrt_a;
        let tk = wrap(tx - self.toe);
        let mean = self.m0 + ((3.986005e14 / a.powi(3)).sqrt() + self.dn) * tk;
        let mut anomaly = mean;
        for _ in 0..10 {
            anomaly = mean + self.e * anomaly.sin();
        }
        let (sin, cos) = anomaly.sin_cos();
        let phi = ((1. - self.e * self.e).sqrt() * sin).atan2(cos - self.e) + self.w;
        let (s, c) = (2. * phi).sin_cos();
        let (su, cu) = (phi + self.cus * s + self.cuc * c).sin_cos();
        let r = a * (1. - self.e * cos) + self.crs * s + self.crc * c;
        let (si, ci) = (self.i0 + self.idot * tk + self.cis * s + self.cic * c).sin_cos();
        let (so, co) = (self.omega0 + (self.omegadot - OMEGA) * tk - OMEGA * self.toe).sin_cos();
        let (x, y) = (r * cu, r * su);
        let dt = wrap(tx - self.toc);
        let clock = self.af0 + (self.af1 + self.af2 * dt) * dt
            - 4.442807633e-10 * self.e * self.sqrt_a * sin
            - self.tgd;
        ([x * co - y * ci * so, x * so + y * ci * co, y * si], clock)
    }
}

#[derive(Default)]
pub struct Navigation {
    parts: [Option<Frame>; 3],
    last: [Option<u32>; 3],
    pending: Option<Orbit>,
    confirmed: Option<(f64, Orbit)>,
}
impl Navigation {
    pub fn orbit(&self, now: f64) -> Option<&Orbit> {
        self.confirmed
            .as_ref()
            .filter(|(seen, o)| (now - seen).abs() <= 7200. && o.current(now % WEEK))
            .map(|(_, o)| o)
    }
    pub fn feed(&mut self, p: &[u8], now: f64) -> bool {
        if p.len() != 46 || p[..2] != [0, 0] || !(1..=3).contains(&p[4]) {
            return false;
        }
        let frame = Frame(std::array::from_fn(|i| {
            let j = 6 + 4 * i;
            u32::from_be_bytes([0, p[j], p[j + 3], p[j + 2]])
        }));
        let id = p[4] as usize;
        let how = frame.bits(25, 17) * 6;
        if frame.bits(1, 8) != 0x8b
            || frame.bits(44, 3) != id as u32
            || frame.bits(42, 1) != 0
            || how >= 604800
            || wrap(f64::from(how) - now % WEEK).abs() >= 3.
            || self.last[id - 1] == Some(how)
        {
            return false;
        }
        self.last[id - 1] = Some(how);
        if id == 1 && frame.bits(65, 6) != 0 {
            self.confirmed = None;
            self.pending = None;
            self.parts = [None; 3];
            return false;
        }
        self.parts[id - 1] = Some(frame);
        if let [Some(a), Some(b), Some(c)] = self.parts
            && let Some(orbit) = Orbit::decode([a, b, c], now)
        {
            // No parity bits are available. Require a separate transmission
            // of all three subframes with identical navigation parameters.
            self.parts = [None; 3];
            if self.pending.replace(orbit) == Some(orbit) {
                self.confirmed = Some((now, orbit));
            }
        }
        true
    }
}
