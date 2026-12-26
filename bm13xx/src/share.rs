//! Checking nonces by hashing the header.
//!
//! The engine reports what the chips report, and chips do report wrong nonces. This is how to tell,
//! and how to find out which of two jobs a nonce belongs to.

use sha2::{Digest, Sha256};

use crate::engine::{JobToken, Nonce, Rolled};
use crate::protocol::{Header, rolled_version};

/// A header with the version and nonce a chip found, and its hash.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Share {
    /// The job it solves.
    pub job: JobToken,
    /// The header with the version that was hashed.
    pub header: Header,
    /// The nonce.
    pub nonce: u32,
    /// The hash, in the byte order SHA-256 gives. Block explorers print it backwards.
    pub hash: [u8; 32],
}

impl Share {
    /// Difficulty of the hash.
    pub fn difficulty(&self) -> f64 {
        difficulty(&self.hash)
    }

    /// Whether the hash meets a compact target such as [`Header::bits`]: a solved block.
    pub fn meets(&self, bits: u32) -> bool {
        meets_target(&self.hash, bits)
    }
}

/// Double SHA-256 of a header.
///
/// ```
/// # use bm13xx::share::{difficulty, hash, meets_target};
/// // The first Bitcoin block.
/// let block = &bm13xx::pattern::BITCOIN_BLOCKS_0_TO_2[0];
/// let hash = hash(&block.header, block.nonce);
/// assert_eq!(hash[31], 0);
/// assert_eq!(hash[..4], [0x6f, 0xe2, 0x8c, 0x0a]);
/// assert_eq!(difficulty(&hash) as u32, 2536);
/// assert!(meets_target(&hash, block.header.bits));
/// ```
pub fn hash(header: &Header, nonce: u32) -> [u8; 32] {
    Sha256::digest(Sha256::digest(header.to_bytes(nonce))).into()
}

/// 2 to the power of `exponent`.
fn power_of_two(exponent: i32) -> f64 {
    f64::from_bits(((1023 + exponent) as u64) << 52)
}

/// Difficulty of a hash: how much smaller it is than the target of difficulty 1.
pub fn difficulty(hash: &[u8; 32]) -> f64 {
    let Some(top) = hash.iter().rposition(|&byte| byte != 0) else {
        return f64::INFINITY;
    };
    // The top eight bytes have more digits than an f64.
    let low = top.saturating_sub(7);
    let value = hash[low..=top]
        .iter()
        .rev()
        .fold(0u64, |value, &byte| value << 8 | byte as u64);
    65_535.0 * power_of_two(208 - 8 * low as i32) / value as f64
}

/// Whether a hash is at or below a compact target.
pub fn meets_target(hash: &[u8; 32], bits: u32) -> bool {
    let size = (bits >> 24) as usize;
    let mantissa = (bits & 0x007f_ffff).to_le_bytes();
    let mut target = [0u8; 32];
    for (i, &byte) in mantissa[..3].iter().enumerate() {
        match (size + i).checked_sub(3) {
            Some(at) if at < 32 => target[at] = byte,
            _ if byte == 0 || size + i < 3 => {}
            _ => return true,
        }
    }
    hash.iter().rev().le(target.iter().rev())
}

/// Find the job a nonce solves.
///
/// Tries the present and the previous job of the slot. `headers` gives the header of a job that was
/// sent, `version_mask` is the mask it was sent with (needed for chips that take midstates only).
/// `None` if neither gives a hash of at least `min_difficulty`, normally the ticket difficulty:
/// then the chip has made an error, or the job is older still.
pub fn check(
    nonce: &Nonce,
    headers: impl Fn(JobToken) -> Option<Header>,
    version_mask: u32,
    min_difficulty: f64,
) -> Option<Share> {
    [nonce.job, nonce.previous_job]
        .into_iter()
        .flatten()
        .find_map(|job| {
            let mut header = headers(job)?;
            header.version = match nonce.rolled {
                Rolled::VersionBits(bits) => header.version | bits,
                Rolled::Midstate(index) => rolled_version(header.version, version_mask, index),
            };
            let hash = hash(&header, nonce.nonce);
            (difficulty(&hash) >= min_difficulty).then_some(Share {
                job,
                header,
                nonce: nonce.nonce,
                hash,
            })
        })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn difficulty_one() {
        let mut hash = [0; 32];
        hash[26..28].copy_from_slice(&[0xff, 0xff]);
        assert_eq!(difficulty(&hash), 1.0);
        assert!(meets_target(&hash, 0x1d00_ffff));
        hash[25] = 1;
        assert!(difficulty(&hash) < 1.0);
        assert!(!meets_target(&hash, 0x1d00_ffff));
        assert_eq!(difficulty(&[0; 32]), f64::INFINITY);
        assert!(meets_target(&[0xff; 32], 0x2300_ffff));
        assert!(!meets_target(&[0xff; 32], 0x0100_0000));
    }
}
