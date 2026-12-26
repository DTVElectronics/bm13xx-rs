//! Frames as a chip sees them. Written without looking at how `bm13xx` does it, so that a mistake
//! there does not cancel out here.

/// CRC-5 with polynomial x^5 + x^2 + 1, all bits of the register set at the start.
///
/// Bits are shifted in one at a time as a chip would do it, `bits` of them, first bit on top.
pub(crate) fn crc5(bytes: &[u8], bits: usize) -> u8 {
    let mut reg = [true; 5];
    for i in 0..bits {
        let input = bytes[i / 8] & (0x80 >> (i % 8)) != 0;
        let out = reg[4] != input;
        reg = [out, reg[0], reg[1] != out, reg[2], reg[3]];
    }
    (0..5).map(|i| (reg[i] as u8) << i).sum()
}

fn crc16_table() -> &'static [u16; 256] {
    static TABLE: std::sync::OnceLock<[u16; 256]> = std::sync::OnceLock::new();
    TABLE.get_or_init(|| {
        std::array::from_fn(|i| {
            (0..8).fold((i as u16) << 8, |crc, _| {
                (crc << 1) ^ if crc >> 15 == 1 { 0x1021 } else { 0 }
            })
        })
    })
}

/// CRC-16/CCITT with all bits set at the start.
pub(crate) fn crc16(bytes: &[u8]) -> u16 {
    bytes.iter().fold(0xffff, |crc, &byte| {
        (crc << 8) ^ crc16_table()[(crc >> 8) as usize ^ byte as usize]
    })
}

/// A command a chip has understood.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Command {
    /// Take this address.
    SetAddress(u8),
    /// Stop passing commands on.
    ChainInactive,
    /// Write a register.
    Write {
        /// Address, `None` for all chips.
        to: Option<u8>,
        /// The register.
        register: u8,
        /// The value.
        value: u32,
    },
    /// Read a register.
    Read {
        /// Address, `None` for all chips.
        from: Option<u8>,
        /// The register.
        register: u8,
    },
    /// The content of a job frame, from the job number to the last byte before the checksum.
    Job(Vec<u8>),
}

/// Collects bytes until they make a command.
#[derive(Debug, Clone, Default)]
pub(crate) struct Decoder {
    held: Vec<u8>,
    last_byte: u64,
    /// Bytes in a job frame with length byte 0x36: 88 for a full header, 56 for one midstate.
    /// The length byte is the same, so this depends on the chip.
    pub short_job: usize,
}

impl Decoder {
    pub fn clear(&mut self) {
        self.held.clear();
    }

    /// Bytes of a frame that is not complete.
    pub fn held(&self) -> usize {
        self.held.len()
    }

    /// Take one byte. `patience`: after how long a pause a frame is given up, if ever.
    pub fn push(&mut self, at: u64, byte: u8, patience: Option<u64>) -> Option<Command> {
        if patience.is_some_and(|patience| at.saturating_sub(self.last_byte) >= patience) {
            self.held.clear();
        }
        self.last_byte = at;
        self.held.push(byte);
        loop {
            match self.held[..] {
                [0x55] | [0x55, 0xaa] | [] => return None,
                [0x55, 0xaa, ..] => {}
                // Not a frame: look for the next possible start.
                _ => {
                    self.held.remove(0);
                    continue;
                }
            }
            let header = self.held[2];
            let Some(&length) = self.held.get(3) else {
                return None;
            };
            let total = match (header, length) {
                (0x40 | 0x42 | 0x52 | 0x53, 5) => 7,
                (0x41 | 0x51, 9) => 11,
                (0x21, 0x36) => self.short_job,
                // The full header with the other length byte in use.
                (0x21, 0x56) => 88,
                (0x21, 0x96) => 152,
                _ => {
                    self.held.remove(0);
                    continue;
                }
            };
            if self.held.len() < total {
                return None;
            }
            let frame = std::mem::take(&mut self.held);
            return understand(&frame);
        }
    }
}

/// Check a frame of the right length and take it apart.
fn understand(frame: &[u8]) -> Option<Command> {
    let end = frame.len();
    if frame[2] == 0x21 {
        let sent = u16::from_be_bytes([frame[end - 2], frame[end - 1]]);
        return (crc16(&frame[2..end - 2]) == sent)
            .then(|| Command::Job(frame[4..end - 2].to_vec()));
    }
    // Five bits are the checksum. A chip that looks at the other three would be easier to talk to,
    // so assume that it does not.
    let body = &frame[2..end - 1];
    if crc5(body, body.len() * 8) != frame[end - 1] & 0x1f {
        return None;
    }
    let to = (frame[2] & 0x10 == 0).then_some(frame[4]);
    Some(match frame[2] & 0x0f {
        0 => Command::SetAddress(frame[4]),
        1 => Command::Write {
            to,
            register: frame[5],
            value: u32::from_be_bytes([frame[6], frame[7], frame[8], frame[9]]),
        },
        2 => Command::Read {
            from: to,
            register: frame[5],
        },
        _ => Command::ChainInactive,
    })
}

/// A reply frame. `version` is present once version rolling is on.
pub(crate) fn reply(payload: [u8; 6], version: Option<u16>, is_nonce: bool) -> Vec<u8> {
    let mut out = vec![0xaa, 0x55];
    out.extend(payload);
    if let Some(version) = version {
        out.extend(version.to_be_bytes());
    }
    let flags = if is_nonce { 0x80 } else { 0 };
    out.push(flags);
    let bits = (out.len() - 3) * 8 + 3;
    let crc = crc5(&out[2..], bits);
    *out.last_mut().expect("not empty") |= crc;
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn checksums_of_known_frames() {
        assert_eq!(crc5(&[0x53, 5, 0, 0], 32), 3);
        assert_eq!(crc5(&[0x41, 9, 0x40, 0x18, 0, 0, 0x7a, 0x31], 64), 0x11);
        assert_eq!(crc16(b"123456789"), 0x29b1);
        assert_eq!(
            reply([0x13, 0x97, 0x18, 0, 0, 0], None, false),
            [0xaa, 0x55, 0x13, 0x97, 0x18, 0, 0, 0, 6]
        );
        assert_eq!(
            reply([0x07, 0x35, 0xcd, 0xcf, 2, 0x5e], Some(0x002e), true),
            [0xaa, 0x55, 7, 0x35, 0xcd, 0xcf, 2, 0x5e, 0, 0x2e, 0x96]
        );
    }

    #[test]
    fn a_pause_ends_a_frame_only_if_the_chip_is_impatient() {
        let frame = [0x55, 0xaa, 0x52, 5, 0, 0, 0x0a];
        let run = |patience| {
            let mut decoder = Decoder::default();
            for &byte in &frame[..4] {
                assert_eq!(decoder.push(0, byte, patience), None);
            }
            frame[4..]
                .iter()
                .filter_map(|&b| decoder.push(5000, b, patience))
                .next()
        };
        assert_eq!(
            run(None),
            Some(Command::Read {
                from: None,
                register: 0
            })
        );
        assert_eq!(run(Some(1000)), None);
    }
}
