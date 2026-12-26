//! The work sent to the chips.

use heapless::Vec;

/// Most versions of the block header in a job, one per midstate.
const VERSION_MAX: usize = 4;

/// The SHA-256 state before any block.
const SHA256_IV: [u32; 8] = [
    0x6a09_e667,
    0xbb67_ae85,
    0x3c6e_f372,
    0xa54f_f53a,
    0x510e_527f,
    0x9b05_688c,
    0x1f83_d9ab,
    0x5be0_cd19,
];

/// A job: a block header without its nonce, the hashes in display order.
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub(crate) struct Job {
    pub versions: Vec<u32, VERSION_MAX>,
    pub prev_block_header_hash: [u8; 32],
    pub merkle_root: [u8; 32],
    pub n_bits: u32,
    pub n_time: u32,
}

impl Job {
    /// The block header with `version` and `nonce`.
    pub fn header(&self, version: u32, nonce: u32) -> [u8; 80] {
        let mut header = [0; 80];
        header[0..4].copy_from_slice(&version.to_le_bytes());
        header[4..36].copy_from_slice(&self.prev_block_header_hash);
        header[4..36].reverse();
        header[36..68].copy_from_slice(&self.merkle_root);
        header[36..68].reverse();
        header[68..72].copy_from_slice(&self.n_time.to_le_bytes());
        header[72..76].copy_from_slice(&self.n_bits.to_le_bytes());
        header[76..80].copy_from_slice(&nonce.to_le_bytes());
        header
    }

    /// The SHA-256 state after the first 64 bytes of the block header with `version`, as the
    /// chips take it: the last word first, each big endian.
    pub fn midstate(&self, version: u32) -> [u8; 32] {
        let mut block = [0; 64];
        block.copy_from_slice(&self.header(version, 0)[..64]);
        let mut state = SHA256_IV;
        sha2::compress256(&mut state, &[block.into()]);
        let mut midstate = [0; 32];
        for (bytes, word) in midstate.chunks_exact_mut(4).zip(state.iter().rev()) {
            bytes.copy_from_slice(&word.to_be_bytes());
        }
        midstate
    }

    /// The bytes of the merkle root that the midstate leaves out.
    pub fn merkle_root_end(&self) -> u32 {
        let [a, b, c, d, ..] = self.merkle_root;
        u32::from_be_bytes([a, b, c, d])
    }
}
