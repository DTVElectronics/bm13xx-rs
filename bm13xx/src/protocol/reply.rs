//! Frames received from the chips.

use super::crc::crc5;

/// Length of a reply before version rolling is switched on.
pub const SHORT_REPLY: usize = 9;
/// Length of a reply once version rolling is on: two more bytes carry the version.
pub const LONG_REPLY: usize = 11;

/// Which reply length to expect.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum ReplyLength {
    /// 9 bytes.
    Short,
    /// 11 bytes.
    Long,
    /// Either, while the chips switch over. `settled` says that no more bytes are on their way, so
    /// that 9 bytes are not the beginning of 11.
    Either {
        /// No byte came for a while.
        settled: bool,
    },
}

/// A nonce as the chip reports it, before the job and chip are worked out.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct RawNonce {
    /// The nonce to put in the header.
    pub nonce: u32,
    /// The byte before the job byte: on chips that roll the version, leading zero bits of the hash
    /// beyond the ticket mask, and the top bit of the job number.
    pub extra: u8,
    /// Job number and small core (or midstate) packed together; how depends on the chip.
    pub job: u8,
    /// The version bits the chip rolled, at their place in the header. `None` in a 9-byte reply.
    pub version_bits: Option<u32>,
}

impl RawNonce {
    /// The nonce as the chip sees it: first byte on the wire on top. Core and chip are fields of
    /// this number.
    pub const fn as_searched(&self) -> u32 {
        self.nonce.swap_bytes()
    }
}

/// A reply.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Reply {
    /// The value of a register.
    Register {
        /// Address of the chip that answers.
        chip: u8,
        /// The register.
        register: u8,
        /// Its value.
        value: u32,
    },
    /// A nonce.
    Nonce(RawNonce),
}

/// What [`parse`] found at the start of the received bytes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Parsed {
    /// More bytes are needed.
    Incomplete,
    /// An intact frame of `len` bytes.
    Frame {
        /// Its length.
        len: usize,
        /// Its content.
        reply: Reply,
    },
    /// This many bytes belong to no intact frame.
    Garbage {
        /// How many bytes to drop.
        len: usize,
        /// Whether they looked like a frame but the checksum was wrong.
        bad_checksum: bool,
    },
}

/// Look for a reply at the start of `bytes`.
///
/// After a bad checksum only one byte is given up, so a damaged frame never takes the next one
/// with it.
pub fn parse(bytes: &[u8], length: ReplyLength) -> Parsed {
    let garbage = |len, bad_checksum| Parsed::Garbage { len, bad_checksum };
    match bytes {
        [] => return Parsed::Incomplete,
        [0xaa] | [0xaa, 0x55, ..] => {}
        [_, rest @ ..] => {
            // Up to the next byte that could begin a frame.
            let skip = rest.iter().position(|&b| b == 0xaa).unwrap_or(rest.len());
            return garbage(1 + skip, false);
        }
    }
    let intact = |len: usize| bytes.len() >= len && crc5(&bytes[2..len]) == 0;
    let len = match length {
        ReplyLength::Short if bytes.len() < SHORT_REPLY => return Parsed::Incomplete,
        ReplyLength::Short => intact(SHORT_REPLY).then_some(SHORT_REPLY),
        ReplyLength::Long if bytes.len() < LONG_REPLY => return Parsed::Incomplete,
        ReplyLength::Long => intact(LONG_REPLY).then_some(LONG_REPLY),
        ReplyLength::Either { settled } => {
            if bytes.len() < SHORT_REPLY || (bytes.len() < LONG_REPLY && !settled) {
                return Parsed::Incomplete;
            }
            let next_follows = bytes.len() < LONG_REPLY || bytes[9..11] == [0xaa, 0x55];
            if next_follows && intact(SHORT_REPLY) {
                Some(SHORT_REPLY)
            } else if intact(LONG_REPLY) {
                Some(LONG_REPLY)
            } else {
                intact(SHORT_REPLY).then_some(SHORT_REPLY)
            }
        }
    };
    let Some(len) = len else {
        return garbage(1, true);
    };
    let value = [bytes[2], bytes[3], bytes[4], bytes[5]];
    let reply = if bytes[len - 1] & 0x80 == 0 {
        Reply::Register {
            chip: bytes[6],
            register: bytes[7],
            value: u32::from_be_bytes(value),
        }
    } else {
        Reply::Nonce(RawNonce {
            nonce: u32::from_le_bytes(value),
            extra: bytes[6],
            job: bytes[7],
            version_bits: (len == LONG_REPLY)
                .then(|| (u16::from_be_bytes([bytes[8], bytes[9]]) as u32) << 13),
        })
    };
    Parsed::Frame { len, reply }
}
