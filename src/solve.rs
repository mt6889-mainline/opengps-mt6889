// SPDX-License-Identifier: GPL-2.0-or-later
//! Single-frequency pseudorange positioning. Keep satellite transmit times
//! week-relative so a double has sub-nanosecond resolution.
use crate::nav::{OMEGA, Orbit, WEEK};
const C: f64 = 299792458.;
type Vec3 = [f64; 3];
type Matrix = [[f64; 4]; 4];

#[derive(Default, Clone, Copy)]
pub struct Channel {
    pub state: u8,
    pub cn0: u8,
    z: u16,
    chips: f64,
}
impl Channel {
    pub fn parse(p: &[u8]) -> Self {
        let word = |i: usize| u16::from_le_bytes([p[i], p[i + 1]]);
        Self {
            state: p[6],
            cn0: p[3],
            z: word(23),
            chips: f64::from(p[25]) * 65536. + f64::from(word(27)) + f64::from(word(29)) / 65536.,
        }
    }
    // Diagnostic code comparison only. L5 chips run at ten times the L1
    // C/A rate. Subtract the DSP epoch offset before comparing code delays.
    pub fn range_difference(&self, l5: &Self, skew_ms: i32) -> Option<f64> {
        if self.state != 64 || l5.state != 64 || self.chips >= 1534500. || l5.chips >= 15345000. {
            return None;
        }
        let z = i32::from(l5.z.wrapping_sub(self.z) as i16);
        let z = if z.abs() == 403199 % 65536 {
            -z.signum()
        } else {
            z
        };
        Some(
            C * (f64::from(z) * 1.5 + (l5.chips / 10. - self.chips) / 1023000.
                - f64::from(skew_ms) / 1000.),
        )
    }
    pub fn transmit(&self, tow: f64) -> Option<f64> {
        if self.state != 64 || self.chips >= 1534500. {
            return None;
        }
        // Unfold the low 16 bits of the Z count, including a transmission
        // just before a GPS week boundary received just after it.
        for offset in [0., WEEK, -WEEK] {
            let hint = ((tow + offset) / 1.5).round() as i32;
            let z = hint - i32::from((hint as u16).wrapping_sub(self.z) as i16);
            if !(0..403200).contains(&z) {
                continue;
            }
            let tx = f64::from(z) * 1.5 + self.chips / 1023000. - offset;
            if (tow - tx).abs() < 1. {
                return Some(tx);
            }
        }
        None
    }
}

pub struct Observation {
    sat: Vec3,
    metres: f64,
}
impl Observation {
    pub fn new(orbit: &Orbit, tx: f64, tow: f64) -> Self {
        let (_, bias) = orbit.satellite(tx);
        let (sat, clock) = orbit.satellite(tx - bias);
        Self {
            sat,
            metres: C * ((tow - tx) + clock),
        }
    }
}

pub struct Solution {
    pub pos: Vec3,
    pub geodetic: Vec3,
    pub hdop: f64,
    pub bias: f64,
}
fn norm(v: Vec3) -> f64 {
    v.iter().map(|x| x * x).sum::<f64>().sqrt()
}
pub fn distance(a: Vec3, b: Vec3) -> f64 {
    norm(std::array::from_fn(|i| a[i] - b[i]))
}

// Invert the four-parameter normal matrix with partial pivoting. Its spatial
// block also gives the geometry contribution to horizontal dilution.
fn inverse(mut a: Matrix) -> Option<Matrix> {
    let mut b = [[0.; 4]; 4];
    for (i, row) in b.iter_mut().enumerate() {
        row[i] = 1.;
    }
    for j in 0..4 {
        let k = (j..4).max_by(|&l, &r| a[l][j].abs().total_cmp(&a[r][j].abs()))?;
        a.swap(j, k);
        b.swap(j, k);
        let pivot = a[j][j];
        if !pivot.is_finite() || pivot.abs() < 1e-10 {
            return None;
        }
        for v in a[j].iter_mut().chain(&mut b[j]) {
            *v /= pivot;
        }
        for i in 0..4 {
            if i != j {
                let factor = a[i][j];
                for k in 0..4 {
                    a[i][k] -= factor * a[j][k];
                    b[i][k] -= factor * b[j][k];
                }
            }
        }
    }
    Some(b)
}
fn geodetic([x, y, z]: Vec3, cov: Matrix) -> Option<(Vec3, f64)> {
    const A: f64 = 6378137.;
    const F: f64 = 1. / 298.257223563;
    const E2: f64 = F * (2. - F);
    let d = x.hypot(y);
    let lon = y.atan2(x);
    let mut lat = z.atan2(d * (1. - E2));
    for _ in 0..6 {
        let n = A / (1. - E2 * lat.sin().powi(2)).sqrt();
        lat = (z + E2 * n * lat.sin()).atan2(d);
    }
    let (s, c) = lat.sin_cos();
    let height = d * c + z * s - A * (1. - E2 * s * s).sqrt();
    let up = [c * lon.cos(), c * lon.sin(), s];
    let mut h2 = 0.;
    for i in 0..3 {
        h2 += cov[i][i];
        for j in 0..3 {
            h2 -= up[i] * cov[i][j] * up[j];
        }
    }
    ((-500.0..10000.).contains(&height) && h2 > 0. && h2 <= 100.)
        .then_some(([lat.to_degrees(), lon.to_degrees(), height], h2.sqrt()))
}

pub fn solve(obs: &[Observation]) -> Option<Solution> {
    if obs.len() < 4 {
        return None;
    }
    let mut ranges: Vec<_> = obs.iter().map(|o| o.metres).collect();
    ranges.sort_by(f64::total_cmp);
    let mut bias = ranges[ranges.len() / 2] - C * 0.07;
    let mut pos = [0.; 3];
    for _ in 0..12 {
        let mut normal = [[0.; 4]; 4];
        let mut rhs = [0.; 4];
        let mut worst = 0f64;
        for o in obs {
            // Correct for Earth rotation during flight, excluding the
            // receiver's clock error and host scheduling delay.
            let (s, c) = (OMEGA * (o.metres - bias) / C).sin_cos();
            let [x, y, z] = o.sat;
            let delta = [pos[0] - x * c - y * s, pos[1] + x * s - y * c, pos[2] - z];
            let range = norm(delta);
            let residual = o.metres - range - bias;
            worst = worst.max(residual.abs());
            let h = [delta[0] / range, delta[1] / range, delta[2] / range, 1.];
            for i in 0..4 {
                rhs[i] += h[i] * residual;
                for j in 0..4 {
                    normal[i][j] += h[i] * h[j];
                }
            }
        }
        let cov = inverse(normal)?;
        let step = cov.map(|row| row.iter().zip(rhs).map(|(x, y)| x * y).sum::<f64>());
        for i in 0..3 {
            pos[i] += step[i];
        }
        bias += step[3];
        if norm([step[0], step[1], step[2]]) < 0.01 && step[3].abs() < 0.01 {
            if worst >= 80. || !(6.3e6..6.4e6).contains(&norm(pos)) {
                return None;
            }
            let (geodetic, hdop) = geodetic(pos, cov)?;
            return Some(Solution {
                pos,
                geodetic,
                hdop,
                bias: bias / C,
            });
        }
    }
    None
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn l5_range_clock_offset() {
        let mut a = Channel {
            state: 64,
            cn0: 35,
            z: 0,
            chips: 1023.,
        };
        let mut b = Channel {
            state: 64,
            cn0: 30,
            z: 403199u32 as u16,
            chips: 15345000. - 10230.,
        };
        assert!(a.range_difference(&b, -2).unwrap().abs() < 1e-5);
        a.z = 1;
        b.z = 0;
        assert!(a.range_difference(&b, -2).unwrap().abs() < 1e-5);
        b.state = 32;
        assert!(a.range_difference(&b, -2).is_none());
    }
    #[test]
    fn week_wrap() {
        let mut m = Channel {
            state: 64,
            z: 403199u32 as u16,
            chips: 1.45 * 1023000.,
            cn0: 35,
        };
        assert!((m.transmit(0.02).unwrap() + 0.05).abs() < 1e-8);
        m.chips = 1534500.;
        assert!(m.transmit(0.02).is_none());
    }
    #[test]
    fn reject_poor_geometry() {
        let same: Vec<_> = (0..7)
            .map(|_| Observation {
                sat: [2e7, 1e7, 1e7],
                metres: 2e7,
            })
            .collect();
        assert!(solve(&same).is_none());
        assert!(solve(&same[..3]).is_none());
    }
}
