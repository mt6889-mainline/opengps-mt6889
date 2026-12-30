// SPDX-License-Identifier: GPL-2.0-or-later
//! MT6885 L1 and L5 E1 framing and ROM download. The stock library is never executed.
use sha2::{Digest, Sha256};
use std::{
    collections::VecDeque,
    io::{self, Error, ErrorKind},
};

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Band {
    L1,
    L5,
}

impl Band {
    fn header(self) -> [u16; 4] {
        match self {
            Self::L1 => [34835, 0x7400, 0x7404, 0x007b],
            Self::L5 => [18312, 0x6000, 0x6004, 0x007b],
        }
    }
    pub fn firmware(self, bytes: &[u8]) -> io::Result<&[u8]> {
        let words16 = self.header();
        let size = 8 + 2 * usize::from(words16[0]);
        let header = words(&words16);
        let hash = match self {
            Self::L1 => "a0ff4e95e3004c859814d7f676aa1ecb72d3e70d885967fa06f130d6193279de",
            Self::L5 => "6a02b245b45d5665e1be6baaa965f277cb7c26f48824bd0332693c3c95796ffa",
        };
        for (i, _) in bytes.windows(8).enumerate().filter(|(_, b)| *b == header) {
            if let Some(image) = bytes.get(i..i + size)
                && digest(image) == hash
            {
                return Ok(image);
            }
        }
        Err(invalid("no verified MT6885 E1 image for this band"))
    }
}

pub fn invalid(message: &'static str) -> Error {
    Error::new(ErrorKind::InvalidData, message)
}

fn digest(bytes: &[u8]) -> String {
    Sha256::digest(bytes)
        .iter()
        .map(|b| format!("{b:02x}"))
        .collect()
}

pub fn words(data: &[u16]) -> Vec<u8> {
    data.iter().flat_map(|x| x.to_le_bytes()).collect()
}

// The board uses the 26 MHz reference on co-clock buffer 2.
// Keep the calibration words in the order used by the E1 ROM.
fn config(band: Band, dual: bool, n: u16) -> Vec<u8> {
    let mut fields = vec![26, 0, 0, 451, 677, 0, 0];
    fields.extend(band.header());
    let mask = if dual { 3 } else { 1 };
    fields.extend([
        n, 0, 0, 5, 157, 15471, 35208, 1186, 2, 220, 193, 40, 19036, 30, 14277, 40, 19036, 25999,
        7, 1, 40, 255, 128, 71, 100, 80, 216, 80, 187, 3, 60, 111, 137, 136, 2, 251, 1, 0x6885,
        0x0a00, 0, mask, 0x4f4e,
    ]);
    words(&fields)
}

fn chunks(payload: &[u8]) -> Vec<&[u8]> {
    let mut out = Vec::new();
    for (i, block) in payload.chunks(1400).enumerate() {
        let extra = block.iter().filter(|&&b| matches!(b, 0xaa | 0xde)).count();
        let last = (i + 1) * 1400 >= payload.len();
        if extra >= 14 && (!last || block.len() + extra >= 1414) {
            let (a, b) = block.split_at(700);
            out.extend([a, b]);
        } else {
            out.push(block);
        }
    }
    out
}

pub trait Transport {
    fn send(&mut self, kind: u16, payload: &[u8]) -> io::Result<()>;
    fn receive(&mut self) -> io::Result<(u16, Vec<u8>)>;
}

pub fn configure(
    link: &mut impl Transport,
    band: Band,
    dual: bool,
    payload: &[u8],
) -> io::Result<()> {
    let blocks = chunks(payload);
    if !(1..=254).contains(&blocks.len()) {
        return Err(invalid("bad firmware length"));
    }
    link.send(0xfe08, &config(band, dual, blocks.len() as u16))
}

pub fn boot(link: &mut impl Transport, payload: &[u8]) -> io::Result<()> {
    let blocks = chunks(payload);
    let (kind, ack) = link.receive()?;
    if kind != 0xfe31 || ack != [0, 0, 0x13, 0x19, 0, 0, 0, 0, 0, 0] {
        return Err(invalid("unexpected GPS ROM response"));
    }
    for (i, block) in blocks.iter().enumerate() {
        let index = ((i + 1) as u16).to_le_bytes();
        let mut data = index.to_vec();
        data.extend_from_slice(block);
        link.send(0xfe0c, &data)?;
        let (kind, ack) = link.receive()?;
        if kind != 0xfe32 || ack != index {
            return Err(invalid("wrong GPS firmware ACK"));
        }
    }
    Ok(())
}

fn checksum(bytes: &[u8]) -> u16 {
    bytes.iter().fold(0u16, |s, &v| s.wrapping_add(v.into()))
}

pub fn encode(kind: u16, payload: &[u8]) -> io::Result<Vec<u8>> {
    if payload.len() > 2038 {
        return Err(invalid("oversized GPS frame"));
    }
    let mut body = words(&[payload.len() as u16 + 4, kind]);
    body.extend_from_slice(payload);
    body.extend(checksum(&body).to_le_bytes());
    let mut packet = vec![0xaa, 0xf0];
    for b in body {
        match b {
            0xaa => packet.extend([0xde, 0xdf]),
            0xde => packet.extend([0xde, 0xe0]),
            _ => packet.push(b),
        }
    }
    packet.extend([0xaa, 0x0f]);
    if packet.len() > 2048 {
        return Err(invalid("escaped GPS packet exceeds DMA buffer"));
    }
    Ok(packet)
}

#[derive(Default)]
pub struct Decoder {
    partial: Vec<u8>,
    escape: bool,
    marker: bool,
    inside: bool,
    pub frames: VecDeque<(u16, Vec<u8>)>,
}
impl Decoder {
    pub fn feed(&mut self, raw: &[u8]) -> io::Result<()> {
        // DMA padding between packets is normal. Even delimiters and escape
        // sequences can straddle consecutive reads.
        for &b in raw {
            if self.marker {
                self.marker = false;
                if b == 0xf0 {
                    self.partial.clear();
                    self.inside = true;
                    self.escape = false;
                    continue;
                }
                if self.inside {
                    if b != 0x0f || self.escape {
                        return Err(invalid("bad GPS delimiter"));
                    }
                    let p = &self.partial;
                    let n = p.len();
                    if n < 6
                        || (u16::from_le_bytes([p[0], p[1]]) & 0xfff) as usize + 2 != n
                        || checksum(&p[..n - 2]) != u16::from_le_bytes([p[n - 2], p[n - 1]])
                    {
                        return Err(invalid("GPS length or checksum mismatch"));
                    }
                    self.frames
                        .push_back((u16::from_le_bytes([p[2], p[3]]), p[4..n - 2].to_vec()));
                    self.inside = false;
                    continue;
                }
            }
            if b == 0xaa {
                self.marker = true;
                continue;
            }
            if !self.inside {
                continue;
            }
            if self.partial.len() >= 4097 {
                return Err(invalid("unterminated GPS frame"));
            }
            if self.escape {
                self.partial.push(match b {
                    0xdf => 0xaa,
                    0xe0 => 0xde,
                    _ => return Err(invalid("bad GPS escape")),
                });
                self.escape = false;
            } else if b == 0xde {
                self.escape = true;
            } else {
                self.partial.push(b);
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn configuration_and_split() {
        assert_eq!(
            digest(&config(Band::L1, false, 50)),
            "9b739f2b765b1e354827de8341c3a98ba22c139189ff4fa7eee2990782eb6eeb"
        );
        let mut buf = vec![0u8; 2800];
        buf[..14].fill(0xaa);
        buf[1400..1413].fill(0xde);
        assert_eq!(
            chunks(&buf).iter().map(|b| b.len()).collect::<Vec<_>>(),
            [700, 700, 1400]
        );
        assert!(Band::L1.firmware(&buf).is_err());
        assert!(Band::L5.firmware(&buf).is_err());
    }
    #[test]
    fn dual_profiles() {
        assert_eq!(
            digest(&config(Band::L1, true, 50)),
            "ebe232ecc0e5b0bc4b8d6c7578372ebbea1c2ac50c068497d0ad6b34be1ddd1c"
        );
        assert_eq!(
            digest(&config(Band::L5, true, 28)),
            "17b870dd6fd78b7a925e6f854150ed1825199eef05d7c26de679d77eeca77451"
        );
    }
    #[test]
    fn fragments_and_checksum() {
        let mut wire = encode(0xfe29, &[0xaa, 0xde, 1]).unwrap();
        let mut decoder = Decoder::default();
        for c in [vec![0; 3], wire.clone(), wire.clone()].concat() {
            decoder.feed(&[c]).unwrap();
        }
        assert_eq!(decoder.frames.len(), 2);
        assert_eq!(
            decoder.frames.pop_front().unwrap(),
            (0xfe29, vec![0xaa, 0xde, 1])
        );
        wire[4] ^= 1;
        assert!(decoder.feed(&wire).is_err());
    }
    #[test]
    fn rejects_replayed_ack() {
        struct Fake(u16);
        impl Transport for Fake {
            fn send(&mut self, kind: u16, _: &[u8]) -> io::Result<()> {
                self.0 = kind;
                Ok(())
            }
            fn receive(&mut self) -> io::Result<(u16, Vec<u8>)> {
                Ok(if self.0 == 0xfe08 {
                    (0xfe31, vec![0, 0, 0x13, 0x19, 0, 0, 0, 0, 0, 0])
                } else {
                    (0xfe32, vec![1, 0])
                })
            }
        }
        assert!(boot(&mut Fake(0xfe08), &[0; 1400]).is_ok());
        assert!(boot(&mut Fake(0xfe08), &[0; 1500]).is_err());
    }
}
