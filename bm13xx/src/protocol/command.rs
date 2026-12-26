//! Frames sent to the chips.

use super::crc::{crc5, crc16};
use super::job::{Header, Midstates};

/// Longest frame: a job with four midstates.
pub const MAX_FRAME: usize = 152;

/// Which chips a command addresses, by their address on the wire.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Destination {
    /// Every chip.
    All,
    /// The chip with this address.
    Chip(u8),
}

const PREAMBLE: [u8; 2] = [0x55, 0xaa];
const ALL: u8 = 0x10;
const SET_ADDRESS: u8 = 0x40;
const WRITE: u8 = 0x41;
const READ: u8 = 0x42;
const INACTIVE: u8 = 0x43;
const JOB: u8 = 0x21;

/// Most bytes ever sent at once: what finishes off the longest frame, and a probe behind it.
pub const MAX_TRANSMIT: usize = MAX_FRAME + READ_FRAME;
/// Length of a register read.
const READ_FRAME: usize = 7;

/// A frame ready to be sent.
#[derive(Clone, Copy)]
pub struct Frame {
    buf: [u8; MAX_TRANSMIT],
    len: u8,
}

impl Default for Frame {
    fn default() -> Self {
        Self::EMPTY
    }
}

impl core::fmt::Debug for Frame {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "{:02x?}", self.bytes())
    }
}

impl Frame {
    /// No bytes at all.
    pub const EMPTY: Self = Self {
        buf: [0; MAX_TRANSMIT],
        len: 0,
    };

    /// The bytes to send.
    pub fn bytes(&self) -> &[u8] {
        &self.buf[..self.len as usize]
    }

    /// Length in bytes.
    pub const fn len(&self) -> usize {
        self.len as usize
    }

    /// Whether there is nothing to send.
    pub const fn is_empty(&self) -> bool {
        self.len == 0
    }

    fn short(&mut self, header: u8, to: Destination, last: u8) {
        self.command(header, to, &[last]);
    }

    fn command(&mut self, header: u8, to: Destination, rest: &[u8]) {
        let (header, address) = match to {
            Destination::All => (header | ALL, 0),
            Destination::Chip(address) => (header, address),
        };
        let end = 5 + rest.len();
        self.buf[..2].copy_from_slice(&PREAMBLE);
        self.buf[2] = header;
        self.buf[3] = end as u8 - 1;
        self.buf[4] = address;
        self.buf[5..end].copy_from_slice(rest);
        self.buf[end] = crc5(&self.buf[2..end]);
        self.len = end as u8 + 1;
    }

    /// Stop every chip from passing commands on, so that each can be given an address.
    pub fn chain_inactive(&mut self) {
        self.short(INACTIVE, Destination::All, 0);
    }

    /// Give the first chip without an address this one.
    pub fn set_address(&mut self, address: u8) {
        self.short(SET_ADDRESS, Destination::Chip(address), 0);
    }

    /// Read a register.
    pub fn read_register(&mut self, from: Destination, register: u8) {
        self.short(READ, from, register);
    }

    /// Write a register.
    pub fn write_register(&mut self, to: Destination, register: u8, value: u32) {
        let v = value.to_be_bytes();
        self.command(WRITE, to, &[register, v[0], v[1], v[2], v[3]]);
    }

    /// A job as a full header, for chips that roll the version themselves.
    ///
    /// `length` is the frame's length byte: some chips take 0x56 as well as the usual 0x36.
    pub fn header_job(&mut self, wire_id: u8, length: u8, header: &Header) {
        self.job_start(wire_id, length, 1, header);
        put_words_reversed(&mut self.buf[18..50], &header.merkle_root);
        put_words_reversed(&mut self.buf[50..82], &header.prev_hash);
        self.buf[82..86].copy_from_slice(&header.version.to_le_bytes());
        self.job_end(86);
    }

    /// A job as up to four midstates, for the BM1397.
    pub fn midstate_job(&mut self, wire_id: u8, header: &Header, midstates: &Midstates) {
        let states = midstates.states();
        let end = 22 + 32 * states.len();
        self.job_start(wire_id, end as u8, states.len() as u8, header);
        self.buf[18..22].copy_from_slice(&header.merkle_root[28..]);
        for (out, state) in self.buf[22..end]
            .as_chunks_mut::<32>()
            .0
            .iter_mut()
            .zip(states)
        {
            for (out, word) in out
                .as_chunks_mut::<4>()
                .0
                .iter_mut()
                .zip(state.iter().rev())
            {
                out.copy_from_slice(&word.to_be_bytes());
            }
        }
        self.job_end(end);
    }

    /// Replace the job number of a job frame.
    pub(crate) fn set_job_id(&mut self, wire_id: u8) {
        self.buf[4] = wire_id;
        self.job_end(self.len as usize - 2);
    }

    /// Put `len` bytes in front of a short frame.
    pub(crate) fn prepend(&mut self, filler: u8, len: u8) {
        let (len, old) = (len as usize, self.len as usize);
        self.buf.copy_within(..old, len);
        self.buf[..len].fill(filler);
        self.len += len as u8;
    }

    /// Bytes that finish off this frame if only its beginning arrived, and how many are needed.
    ///
    /// A chip may be holding any number of its first bytes and takes what comes next as the rest.
    /// Five checksum bits are easily right by chance, and the chip would then obey a command nobody
    /// gave. So the filler is chosen such that no beginning of this frame gets a right checksum.
    pub(crate) fn filler(&self) -> (u8, u8) {
        let mut frame = self.bytes();
        if frame.first().is_some_and(|&first| first != PREAMBLE[0]) {
            // The last frame was such a filler already, with a read behind it.
            frame = &frame[frame.len() - READ_FRAME..];
        }
        let need = frame.len().saturating_sub(1);
        if need > 10 {
            // A job. Its checksum has 16 bits, and a wrong job does no harm.
            return (0xff, need as u8);
        }
        let harmless = |filler: u8| {
            let mut mixed = [filler; 11];
            for held in 0..need {
                mixed[held] = frame[held];
                if held >= 3 && crc5(&mixed[2..need]) == filler & 0x1f {
                    return false;
                }
            }
            true
        };
        let filler = (0..=0xff)
            .rev()
            .find(|&filler| filler != PREAMBLE[0] && harmless(filler));
        (filler.unwrap_or(0xff), need as u8)
    }

    fn job_start(&mut self, wire_id: u8, length: u8, midstates: u8, header: &Header) {
        self.buf[..2].copy_from_slice(&PREAMBLE);
        self.buf[2] = JOB;
        self.buf[3] = length;
        self.buf[4] = wire_id;
        self.buf[5] = midstates;
        // The nonce to start from.
        self.buf[6..10].fill(0);
        self.buf[10..14].copy_from_slice(&header.bits.to_le_bytes());
        self.buf[14..18].copy_from_slice(&header.time.to_le_bytes());
    }

    fn job_end(&mut self, end: usize) {
        let crc = crc16(&self.buf[2..end]);
        self.buf[end..end + 2].copy_from_slice(&crc.to_be_bytes());
        self.len = end as u8 + 2;
    }
}

/// The eight words of a hash, last word first, the bytes of each in their order.
fn put_words_reversed(out: &mut [u8], hash: &[u8; 32]) {
    for (out, word) in out
        .as_chunks_mut::<4>()
        .0
        .iter_mut()
        .zip(hash.as_chunks::<4>().0.iter().rev())
    {
        out.copy_from_slice(word);
    }
}
