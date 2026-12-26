//! Finding chips that miss nonces, with headers whose solutions are known.
//!
//! Real blocks are sent as jobs. The chip that covers a block's nonce has to report it; one that
//! does not is broken or badly set up. A chip is only tested if a nonce falls into its share, so
//! use a long pattern on a long chain.

use crate::engine::{Engine, Job, Nonce, Rolled};
use crate::protocol::Header;

/// A header and the nonce that solves it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct KnownNonce {
    /// The header.
    pub header: Header,
    /// The nonce.
    pub nonce: u32,
}

impl KnownNonce {
    /// From a header as block explorers print it: hashes as text, last byte first.
    pub const fn from_explorer(
        version: u32,
        prev_hash: &[u8; 64],
        merkle_root: &[u8; 64],
        time: u32,
        bits: u32,
        nonce: u32,
    ) -> Self {
        Self {
            header: Header {
                version,
                prev_hash: reversed_hex(prev_hash),
                merkle_root: reversed_hex(merkle_root),
                time,
                bits,
            },
            nonce,
        }
    }
}

/// The first three Bitcoin blocks.
pub const BITCOIN_BLOCKS_0_TO_2: [KnownNonce; 3] = [
    KnownNonce::from_explorer(
        1,
        &[b'0'; 64],
        b"4a5e1e4baab89f3a32518a88c31bc87f618f76673e2cc77ab2127b7afdeda33b",
        1_231_006_505,
        0x1d00_ffff,
        2_083_236_893,
    ),
    KnownNonce::from_explorer(
        1,
        b"000000000019d6689c085ae165831e934ff763ae46a2a6c172b3f1b60a8ce26f",
        b"0e3e2357e806b6cdb1f70b54c3a3a17b6714ee1f0e68bebb44a74b1efd512098",
        1_231_469_665,
        0x1d00_ffff,
        2_573_394_689,
    ),
    KnownNonce::from_explorer(
        1,
        b"00000000839a8e6886ab5951d76f411475428afc90947ee320161bbf18eb6048",
        b"9b0fc92260312ce44e74ef369f5c66bbb85848f2eddd5a7a1cde251e54ccfdd5",
        1_231_469_744,
        0x1d00_ffff,
        1_639_830_024,
    ),
];

const fn reversed_hex(text: &[u8; 64]) -> [u8; 32] {
    const fn digit(c: u8) -> u8 {
        match c {
            b'0'..=b'9' => c - b'0',
            b'a'..=b'f' => c - b'a' + 10,
            _ => panic!("not a lower-case hexadecimal digit"),
        }
    }
    let mut out = [0; 32];
    let mut i = 0;
    while i < 32 {
        out[31 - i] = digit(text[2 * i]) << 4 | digit(text[2 * i + 1]);
        i += 1;
    }
    out
}

/// Runs a pattern on a chain of up to `N` chips.
///
/// Send each job from [`next_job`](Self::next_job) and give the chips time to finish it
/// ([`Engine::job_duration_us`]) before the next one; hand every nonce to
/// [`on_nonce`](Self::on_nonce). The ticket difficulty must not be higher than that of the
/// solutions.
#[derive(Debug, Clone)]
pub struct PatternTest<'p, const N: usize> {
    pattern: &'p [KnownNonce],
    sent: usize,
    expected: [u16; N],
    found: [u16; N],
    /// The last nonce counted, so that none counts twice.
    counted: Option<u32>,
    unassigned: u16,
}

impl<'p, const N: usize> PatternTest<'p, N> {
    /// Start a test.
    pub const fn new(pattern: &'p [KnownNonce]) -> Self {
        Self {
            pattern,
            sent: 0,
            expected: [0; N],
            found: [0; N],
            counted: None,
            unassigned: 0,
        }
    }

    /// The next job, `None` at the end of the pattern. Nonces that belong to no chip or core of
    /// this chain are left out.
    pub fn next_job<const M: usize>(&mut self, engine: &Engine<M>) -> Option<Job> {
        loop {
            let known = self.pattern.get(self.sent)?;
            self.sent += 1;
            self.counted = None;
            let origin = engine.origin_of(known.nonce);
            match origin.chip {
                Some(chip) if origin.core.is_some() && (chip as usize) < N => {
                    self.expected[chip as usize] += 1;
                    return Some(Job::from(known.header));
                }
                _ => self.unassigned += 1,
            }
        }
    }

    /// Look at a nonce.
    pub fn on_nonce(&mut self, nonce: &Nonce) {
        let unrolled = matches!(nonce.rolled, Rolled::VersionBits(0) | Rolled::Midstate(0));
        let known = self.sent.checked_sub(1).map(|i| self.pattern[i].nonce);
        if unrolled
            && known == Some(nonce.nonce)
            && self.counted != known
            && let Some(chip) = nonce.chip
            && let Some(found) = self.found.get_mut(chip.0 as usize)
        {
            *found += 1;
            self.counted = known;
        }
    }

    /// Nonces each chip had to find.
    pub fn expected(&self) -> &[u16; N] {
        &self.expected
    }

    /// Nonces each chip did find.
    pub fn found(&self) -> &[u16; N] {
        &self.found
    }

    /// Nonces of the pattern that belong to no chip.
    pub fn unassigned(&self) -> u16 {
        self.unassigned
    }

    /// Chips that missed a nonce.
    pub fn failing(&self) -> impl Iterator<Item = u16> + '_ {
        let pairs = self.expected.iter().zip(&self.found);
        pairs
            .enumerate()
            .filter(|(_, (expected, found))| found < expected)
            .map(|(i, _)| i as u16)
    }
}
