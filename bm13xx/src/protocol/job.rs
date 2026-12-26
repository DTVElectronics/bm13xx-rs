//! What the chips hash.

/// A block header without its nonce.
///
/// Both hashes are in the byte order of the 80-byte header, the reverse of how block explorers
/// print them.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Header {
    /// Block version. The chip rolls some of its bits.
    pub version: u32,
    /// Hash of the previous block.
    pub prev_hash: [u8; 32],
    /// Merkle root.
    pub merkle_root: [u8; 32],
    /// Time in seconds.
    pub time: u32,
    /// Compact target.
    pub bits: u32,
}

impl Header {
    /// From the 80 bytes that are hashed. The nonce in them is ignored.
    pub fn from_bytes(bytes: &[u8; 80]) -> Self {
        let word = |at: usize| {
            u32::from_le_bytes([bytes[at], bytes[at + 1], bytes[at + 2], bytes[at + 3]])
        };
        let hash = |at: usize| {
            let mut out = [0; 32];
            out.copy_from_slice(&bytes[at..at + 32]);
            out
        };
        Self {
            version: word(0),
            prev_hash: hash(4),
            merkle_root: hash(36),
            time: word(68),
            bits: word(72),
        }
    }

    /// The 80 bytes that are hashed.
    ///
    /// ```
    /// # use bm13xx::protocol::Header;
    /// let bytes = core::array::from_fn(|i| i as u8);
    /// assert_eq!(Header::from_bytes(&bytes).to_bytes(0x4f4e_4d4c), bytes);
    /// ```
    pub fn to_bytes(&self, nonce: u32) -> [u8; 80] {
        let mut out = [0; 80];
        out[..4].copy_from_slice(&self.version.to_le_bytes());
        out[4..36].copy_from_slice(&self.prev_hash);
        out[36..68].copy_from_slice(&self.merkle_root);
        out[68..72].copy_from_slice(&self.time.to_le_bytes());
        out[72..76].copy_from_slice(&self.bits.to_le_bytes());
        out[76..].copy_from_slice(&nonce.to_le_bytes());
        out
    }
}

/// SHA-256 states after the first 64 bytes of a header, one per version, as 8 words each.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Midstates {
    states: [[u32; 8]; 4],
    count: u8,
}

impl Midstates {
    /// The BM1397 takes one or four states. `None` for any other number.
    pub fn new(states: &[[u32; 8]]) -> Option<Self> {
        if !matches!(states.len(), 1 | 4) {
            return None;
        }
        let mut out = [[0; 8]; 4];
        out[..states.len()].copy_from_slice(states);
        Some(Self {
            states: out,
            count: states.len() as u8,
        })
    }

    /// The states.
    pub fn states(&self) -> &[[u32; 8]] {
        &self.states[..self.count as usize]
    }

    /// The states for four versions of `header`, see [`rolled_version`].
    #[cfg(feature = "midstate")]
    pub fn compute(header: &Header, version_mask: u32) -> Self {
        let count = if version_mask.count_ones() >= 2 { 4 } else { 1 };
        let mut states = [[0; 8]; 4];
        for (i, state) in states.iter_mut().enumerate().take(count) {
            let mut rolled = *header;
            rolled.version = rolled_version(header.version, version_mask, i as u8);
            let bytes = rolled.to_bytes(0);
            let mut block = [0; 64];
            block.copy_from_slice(&bytes[..64]);
            *state = SHA256_START;
            sha2::compress256(state, &[block.into()]);
        }
        Self {
            states,
            count: count as u8,
        }
    }
}

#[cfg(feature = "midstate")]
const SHA256_START: [u32; 8] = [
    0x6a09_e667,
    0xbb67_ae85,
    0x3c6e_f372,
    0xa54f_f53a,
    0x510e_527f,
    0x9b05_688c,
    0x1f83_d9ab,
    0x5be0_cd19,
];

/// The version that midstate `index` of a job stands for: `index` counts in the lowest set bits of
/// `mask`, on top of `version`.
///
/// ```
/// # use bm13xx::protocol::rolled_version;
/// assert_eq!(rolled_version(0x2000_0000, 0x1fff_e000, 0), 0x2000_0000);
/// assert_eq!(rolled_version(0x2000_0000, 0x1fff_e000, 3), 0x2000_6000);
/// ```
pub const fn rolled_version(version: u32, mask: u32, index: u8) -> u32 {
    let low = mask & mask.wrapping_neg();
    let rest = mask & !low;
    let second = rest & rest.wrapping_neg();
    let mut out = version;
    if index & 1 != 0 {
        out ^= low;
    }
    if index & 2 != 0 {
        out ^= second;
    }
    out
}
