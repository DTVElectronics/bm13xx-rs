//! One chip.

use std::collections::HashMap;

use sha2::{Digest, Sha256};

use crate::model::{Model, Search, Thermometer, Traits};
use crate::wire::{Decoder, crc5};

/// What a job tells the chip to hash.
#[derive(Debug, Clone)]
pub(crate) struct Work {
    pub slot: u8,
    /// First 64 bytes with version 0, for chips that roll it; the version apart.
    header: Option<([u8; 64], u32)>,
    midstates: Vec<[u32; 8]>,
    /// Bytes 64..76 of the header.
    tail: [u8; 12],
}

const SHA_START: [u32; 8] = [
    0x6a09_e667,
    0xbb67_ae85,
    0x3c6e_f372,
    0xa54f_f53a,
    0x510e_527f,
    0x9b05_688c,
    0x1f83_d9ab,
    0x5be0_cd19,
];

fn compress(state: [u32; 8], block: [u8; 64]) -> [u32; 8] {
    let mut state = state;
    sha2::compress256(&mut state, &[block.into()]);
    state
}

/// Leading zero bits of a block hash, that is, trailing zero bytes of the digest.
fn zero_bits(first_hash: &[u32; 8]) -> u32 {
    let mut bytes = [0; 32];
    for (out, word) in bytes.as_chunks_mut::<4>().0.iter_mut().zip(first_hash) {
        out.copy_from_slice(&word.to_be_bytes());
    }
    let digest = Sha256::digest(bytes);
    let mut bits = 0;
    for byte in digest.iter().rev() {
        bits += byte.leading_zeros();
        if *byte != 0 {
            break;
        }
    }
    bits
}

impl Work {
    /// From the content of a job frame. `None` if it makes no sense to this chip.
    pub fn parse(rolls: bool, content: &[u8]) -> Option<Self> {
        let count = content[1] as usize;
        let mut tail = [0; 12];
        // Compact target and time come in the other order than in the header.
        tail[4..8].copy_from_slice(&content[10..14]);
        tail[8..12].copy_from_slice(&content[6..10]);
        if rolls {
            if content.len() != 82 {
                return None;
            }
            let words_back = |bytes: &[u8]| -> Vec<u8> {
                bytes
                    .as_chunks::<4>()
                    .0
                    .iter()
                    .rev()
                    .flatten()
                    .copied()
                    .collect()
            };
            let merkle_root = words_back(&content[14..46]);
            let prev_hash = words_back(&content[46..78]);
            let version = u32::from_le_bytes(content[78..82].try_into().ok()?);
            let mut first = [0; 64];
            first[4..36].copy_from_slice(&prev_hash);
            first[36..64].copy_from_slice(&merkle_root[..28]);
            tail[..4].copy_from_slice(&merkle_root[28..]);
            return Some(Self {
                slot: content[0] >> 3,
                header: Some((first, version)),
                midstates: Vec::new(),
                tail,
            });
        }
        if content.len() != 18 + 32 * count {
            return None;
        }
        tail[..4].copy_from_slice(&content[14..18]);
        let midstates = content[18..].as_chunks::<32>().0.iter().map(|state| {
            let mut words: Vec<u32> = state
                .as_chunks::<4>()
                .0
                .iter()
                .map(|w| u32::from_be_bytes([w[0], w[1], w[2], w[3]]))
                .collect();
            words.reverse();
            <[u32; 8]>::try_from(words).expect("8 words")
        });
        Some(Self {
            slot: content[0] >> 2,
            header: None,
            midstates: midstates.collect(),
            tail,
        })
    }

    fn midstate(&self, version_bits: u32, index: usize) -> [u32; 8] {
        match &self.header {
            Some((first, version)) => {
                let mut first = *first;
                first[..4].copy_from_slice(&(version | version_bits).to_le_bytes());
                compress(SHA_START, first)
            }
            None => self.midstates[index % self.midstates.len()],
        }
    }

    /// Leading zero bits of the hash for a nonce.
    fn zero_bits(&self, midstate: [u32; 8], nonce: u32) -> u32 {
        let mut block = [0; 64];
        block[..12].copy_from_slice(&self.tail);
        block[12..16].copy_from_slice(&nonce.to_le_bytes());
        block[16] = 0x80;
        block[62] = 0x02;
        block[63] = 0x80;
        zero_bits(&compress(midstate, block))
    }
}

/// A nonce on its way out.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Found {
    pub nonce: u32,
    /// The two bytes behind the nonce.
    pub job: [u8; 2],
    pub version: u16,
}

/// Behind the I2C pins.
#[derive(Debug, Clone)]
pub(crate) struct I2cDevice {
    pub address: u8,
    pub registers: [u8; 256],
}

pub(crate) struct Chip {
    pub model: Model,
    crystal: f64,
    pub registers: [u32; 256],
    cores: [u16; 32],
    core_exceptions: HashMap<(u16, u8), u16>,
    cores_enabled: bool,
    pub address: Option<u8>,
    /// Passes commands on to the next chip even while it has no address.
    pub inactive: bool,
    pub decoder: Decoder,
    pub work: Option<Work>,
    /// Hashes done.
    pub hashes: f64,
    /// Hashes until the next nonce comes out.
    pub to_next: f64,
    updated: u64,
    adc_started: Option<u64>,
    sensor_started: Option<u64>,
    i2c_busy_until: u64,
    // Set by the test.
    pub alive: bool,
    pub miss_frames: u32,
    pub temperature: f64,
    pub supplies_mv: [f64; 4],
    pub i2c: Option<I2cDevice>,
    /// Fraction of its hashes that come out wrong.
    pub error_rate: f64,
    random: u64,
}

impl Chip {
    pub fn new(model: Model, crystal: u32, seed: u64) -> Self {
        let mut chip = Self {
            model,
            crystal: crystal as f64,
            registers: [0; 256],
            cores: [0; 32],
            core_exceptions: HashMap::new(),
            cores_enabled: false,
            address: None,
            inactive: false,
            decoder: Decoder::default(),
            work: None,
            hashes: 0.0,
            to_next: 0.0,
            updated: 0,
            adc_started: None,
            sensor_started: None,
            i2c_busy_until: 0,
            alive: true,
            miss_frames: 0,
            temperature: 45.0,
            supplies_mv: [300.0, 310.0, 800.0, 1200.0],
            i2c: None,
            error_rate: 0.0,
            random: seed.wrapping_mul(0x9e37_79b9_7f4a_7c15) | 1,
        };
        chip.decoder.short_job = if model.traits().rolls { 88 } else { 56 };
        chip.reset(0);
        chip
    }

    pub fn traits(&self) -> &'static Traits {
        self.model.traits()
    }

    /// Back to the state after a reset. What the test has set stays.
    pub fn reset(&mut self, at: u64) {
        let traits = self.traits();
        self.registers = [0; 256];
        for &(register, value) in traits.reset {
            self.registers[register as usize] = value;
        }
        self.registers[0] = (traits.id as u32) << 16;
        self.reset_cores();
        self.address = None;
        self.inactive = false;
        self.decoder.clear();
        self.work = None;
        self.hashes = 0.0;
        self.updated = at;
        self.adc_started = None;
        self.sensor_started = None;
        self.to_next = self.draw_gap();
    }

    fn reset_cores(&mut self) {
        self.cores = [0; 32];
        for &(register, value) in self.traits().core_reset {
            self.cores[register as usize] = value;
        }
        self.core_exceptions.clear();
        // The BM1397 has no core enable in its bring-up.
        self.cores_enabled = !self.traits().rolls;
    }

    pub fn random(&mut self) -> u64 {
        self.random ^= self.random << 13;
        self.random ^= self.random >> 7;
        self.random ^= self.random << 17;
        self.random.wrapping_mul(0x2545_f491_4f6c_dd1d)
    }

    fn uniform(&mut self) -> f64 {
        ((self.random() >> 11) as f64 + 0.5) / (1u64 << 53) as f64
    }

    pub fn clock(&self) -> f64 {
        self.model
            .core_clock(self.crystal, |r| self.registers[r as usize])
    }

    pub fn baud(&self) -> f64 {
        self.model
            .baud(self.crystal, |r| self.registers[r as usize])
    }

    pub fn rolling(&self) -> bool {
        self.registers[0xa4] & (1 << 31) != 0
    }

    pub fn is_hashing(&self) -> bool {
        self.alive && self.work.is_some() && self.cores_enabled && self.clock() > 0.0
    }

    /// Hashes per second.
    pub fn hashrate(&self) -> f64 {
        if self.is_hashing() {
            self.clock() * self.traits().small_total as f64
        } else {
            0.0
        }
    }

    pub fn reports_nonces(&self) -> bool {
        let gate = self.traits().nonce_gate;
        self.registers[0x18] & gate == gate
    }

    pub fn ticket_bits(&self) -> u32 {
        self.registers[0x14].count_ones()
    }

    /// Hashes until the next nonce passes the ticket mask.
    pub fn draw_gap(&mut self) -> f64 {
        let mean = 2f64.powi(32 + self.ticket_bits() as i32);
        -self.uniform().ln() * mean
    }

    /// Let time pass. Returns how much hashing was done.
    pub fn advance(&mut self, to: u64) -> f64 {
        let hashes = self.hashrate() * to.saturating_sub(self.updated) as f64 / 1e6;
        self.updated = self.updated.max(to);
        self.hashes += hashes;
        hashes
    }

    // -----------------------------------------------------------------------------------------
    // Registers
    // -----------------------------------------------------------------------------------------

    pub fn write(&mut self, at: u64, register: u8, value: u32) -> Vec<(u16, u16)> {
        self.advance(at);
        match register {
            0x00 => return Vec::new(),
            0x3c => return self.core_control(value),
            0xa8 if value & 0xffff != 0 => self.reset_cores(),
            0x1c if self.model == Model::Bm1397 => {
                self.i2c_command(at, value);
                return Vec::new();
            }
            0xb8 => self.adc_started = (value & (1 << 21) != 0).then_some(at),
            _ => {}
        }
        if let Thermometer::Sensor(control, _) = self.traits().thermometer
            && register == control
        {
            self.sensor_started = (value & (1 << 28) != 0).then_some(at);
        }
        // Not all bits of the version rolling register read back.
        let stored = if register == 0xa4 {
            value & 0x8fff_ffff
        } else {
            value
        };
        self.registers[register as usize] = stored;
        if register == 0x14 {
            self.to_next = self.draw_gap();
        }
        Vec::new()
    }

    pub fn read(&mut self, at: u64, register: u8) -> u32 {
        self.advance(at);
        let traits = self.traits();
        let stored = self.registers[register as usize];
        let count = |hashes: f64| (hashes / 2f64.powi(32)) as u64 as u32;
        if register == 0 {
            return stored | self.address.unwrap_or(0) as u32;
        }
        if register == 0x08 && stored & (1 << 30) != 0 {
            return stored | (1 << 31);
        }
        if register == 0x8c && traits.has_hash_counter {
            return count(self.hashes);
        }
        if traits.domains.contains(&register) {
            return count(self.hashes / traits.domains.len() as f64);
        }
        if register == 0x6c {
            return (1 << 16) | ((self.clock() * 256.0 / self.crystal).round() as u32 & 0xffff);
        }
        if register == 0x1c && self.model == Model::Bm1397 {
            let busy = if at < self.i2c_busy_until { 1 << 31 } else { 0 };
            return stored | busy;
        }
        if register == 0xbd {
            return self.adc_result(at);
        }
        match traits.thermometer {
            Thermometer::Sensor(_, result) if register == result => self.sensor_result(at),
            _ => stored,
        }
    }

    fn sensor_result(&self, at: u64) -> u32 {
        match self.sensor_started {
            Some(started) if at >= started + 5_000 => {
                let output = match self.traits().thermometer {
                    Thermometer::Sensor(0xb0, _) => (self.temperature + 299.5144) / 0.171_342,
                    _ => (self.temperature + 289.18) * 4096.0 / 683.254,
                };
                (1 << 31) | output.round() as u32
            }
            _ => 0,
        }
    }

    /// A conversion takes 50 ms. Before that the register shows nonsense, without the ready bit.
    fn adc_result(&self, at: u64) -> u32 {
        const HALF: f64 = 16_384.0;
        let control = self.registers[0xb8];
        if self.adc_started.is_none_or(|started| at < started + 50_000) {
            return 0x0123_4567;
        }
        let ready = 1 << 31;
        let selector = (control >> 13) & 7;
        // Halves so that both series are needed: code = a + 16384 - (a + b) / 2.
        let excess = (self.temperature + 769.25) / 0.0309 - HALF;
        match selector {
            0 if self.traits().thermometer == Thermometer::Adc => {
                ready | (HALF + excess).round() as u32
            }
            7 if self.traits().thermometer == Thermometer::Adc => {
                ready | ((HALF - excess).round() as u32) << 16
            }
            1 | 2 | 4 | 5 => {
                let channel = [0, 0, 1, 0, 2, 3][selector as usize];
                let Some(range) = self.traits().adc_range else {
                    return 0;
                };
                let gain = if channel < 2 { 1.0 } else { 2.0 };
                let code = (self.supplies_mv[channel] / gain / range + 1.0) * HALF;
                ready | code.round().clamp(0.0, 32_767.0) as u32
            }
            _ => 0,
        }
    }

    fn i2c_command(&mut self, at: u64, command: u32) {
        let ready = self.registers[0x18] & 0x4030 == 0x4030 && self.registers[0x54] == 0;
        let (address, register) = ((command >> 17) as u8 & 0x7f, (command >> 8) as u8);
        let mut result = command & 0xffff;
        if let Some(device) = self.i2c.as_mut().filter(|d| ready && d.address == address) {
            if command & (1 << 16) != 0 {
                device.registers[register as usize] = command as u8;
            } else {
                result = (register as u32) << 8 | device.registers[register as usize] as u32;
            }
        } else {
            result |= 0xff;
        }
        self.registers[0x1c] = (command & 0x7fff_0000) | result;
        self.i2c_busy_until = at + 1_500;
    }

    // -----------------------------------------------------------------------------------------
    // Core registers
    // -----------------------------------------------------------------------------------------

    /// Returns the cores that answer, with their values.
    fn core_control(&mut self, command: u32) -> Vec<(u16, u16)> {
        let register = (command >> 8) as u8 & 0x1f;
        let one = (command & (1 << 31) == 0).then_some((command >> 16) as u16 & 0x1ff);
        if command & (1 << 15) != 0 {
            let value = command as u16 & 0xff;
            match one {
                Some(core) => {
                    self.core_exceptions.insert((core, register), value);
                }
                None => {
                    self.cores[register as usize] = value;
                    self.core_exceptions.retain(|&(_, r), _| r != register);
                    if register == 2 {
                        self.cores_enabled = value == 0xaa;
                    }
                }
            }
            return Vec::new();
        }
        let gate = self.traits().core_gate;
        if self.registers[0x18] & gate != gate {
            return Vec::new();
        }
        let cores = match one {
            Some(core) => core..core + 1,
            None => 0..self.traits().cores,
        };
        cores
            .map(|core| (core, self.read_core(core, register, command as u8)))
            .collect()
    }

    /// Any value, as long as it tells chips, monitors and cores apart.
    pub fn monitor(&self, core: u16, argument: u8) -> u16 {
        let address = self.address.unwrap_or(0);
        let id = [address, argument, core as u8, (core >> 8) as u8];
        500 + core + crc5(&id, 32) as u16
    }

    /// Crystal periods the cores count for. Two chips choose with bits 28:27 of register 0x28.
    fn core_window(&self) -> f64 {
        let chosen = matches!(self.model, Model::Bm1362 | Model::Bm1366);
        match (self.registers[0x28] >> 27) & 3 {
            2 if chosen => 8.0,
            3 if chosen => 16.0,
            _ => 4.0,
        }
    }

    pub fn read_core(&self, core: u16, register: u8, argument: u8) -> u16 {
        let plain = |register: u8| {
            let exception = self.core_exceptions.get(&(core, register));
            *exception.unwrap_or(&self.cores[register as usize])
        };
        match register {
            4 if plain(3) == 1 => {
                let clocks = self.clock() * self.core_window() / self.crystal;
                (clocks.round() as u16) << 8
            }
            10 => {
                let hits = self.hashes / 2f64.powi(32) / self.traits().cores as f64;
                hits as u64 as u16
            }
            16 if plain(15) == argument as u16 && argument & 4 != 0 => self.monitor(core, argument),
            _ => plain(register),
        }
    }

    // -----------------------------------------------------------------------------------------
    // Nonces
    // -----------------------------------------------------------------------------------------

    /// Where in the nonces this chip starts, as its registers say.
    pub fn start(&self) -> u32 {
        let address = self.address.unwrap_or(0) as u32;
        match self.traits().search {
            Search::AddressAt14 => address << 14,
            Search::AddressAt17 => address << 17,
            Search::Offset => {
                let offset = self.registers[0x0c];
                if offset & (1 << 31) != 0 {
                    (offset & 0xffff) << 9
                } else {
                    address << 17
                }
            }
            Search::Anywhere => 0,
        }
    }

    /// Nonces each core tries with one version: as long as the hash counting number allows.
    pub fn swept(&self) -> u32 {
        let units = self.registers[0x10] as f64;
        let nonces = 2.0 * units * self.clock() / self.crystal;
        nonces.clamp(1.0, 2f64.powi(25)) as u32
    }

    /// A nonce this chip could try next, as it sees it, with version bits and midstate number.
    fn candidate(&mut self) -> (u32, u32, usize) {
        let core = (self.random() % self.traits().cores as u64) as u32;
        let low = self.random() as u32;
        let search = self.traits().search;
        let nonce = match search {
            Search::AddressAt14 => (core << 23) | self.start() | (low & 0x8040_3fff),
            Search::AddressAt17 | Search::Offset => {
                let within = low % self.swept();
                (core << 25) | (self.start().wrapping_add(within) & 0x01ff_ffff)
            }
            Search::Anywhere => low,
        };
        let version = self.random() as u32 & self.registers[0xa4] & 0xffff;
        (nonce, version << 13, (self.random() % 4) as usize)
    }

    /// Hash until a nonce gives at least `bits` leading zero bits.
    pub fn mine(&mut self, bits: u32) -> Option<Found> {
        let work = self.work.clone()?;
        let wrong = self.uniform() < self.error_rate;
        loop {
            let (searched, version_bits, index) = self.candidate();
            let nonce = searched.swap_bytes();
            let midstate = work.midstate(version_bits, index);
            let zeros = work.zero_bits(midstate, nonce);
            if zeros < bits && !wrong {
                continue;
            }
            return Some(self.found(&work, nonce, version_bits, index, zeros));
        }
    }

    fn found(&self, work: &Work, nonce: u32, version_bits: u32, index: usize, zeros: u32) -> Found {
        let job = if self.traits().rolls {
            let low_bits = self.traits().small_per_core.ilog2();
            let small_core =
                (version_bits >> 13) as u16 & (self.traits().small_per_core as u16 - 1);
            let extra = zeros.saturating_sub(32 + self.ticket_bits()) as u16;
            let packed = (extra << (low_bits + 5)) | ((work.slot as u16) << low_bits) | small_core;
            packed.to_be_bytes()
        } else {
            [0, (work.slot << 2) | (index % work.midstates.len()) as u8]
        };
        Found {
            nonce,
            job,
            version: (version_bits >> 13) as u16,
        }
    }

    /// Whether this chip gets as far as this nonce before the hash counting number sends it on to
    /// the next version.
    pub fn reaches(&self, searched: u32) -> bool {
        match self.traits().search {
            Search::AddressAt17 | Search::Offset => {
                (searched.wrapping_sub(self.start()) & 0x01ff_ffff) < self.swept()
            }
            Search::AddressAt14 | Search::Anywhere => true,
        }
    }

    /// Whether the present job is the one this solved header belongs to; the reply to it if so.
    pub fn solve(&self, header: &[u8; 80]) -> Option<Found> {
        let work = self.work.as_ref()?;
        if header[64..76] != work.tail {
            return None;
        }
        let version = u32::from_le_bytes(header[..4].try_into().ok()?);
        let nonce = u32::from_le_bytes(header[76..].try_into().ok()?);
        let mut first: [u8; 64] = header[..64].try_into().ok()?;
        let (version_bits, index) = match &work.header {
            Some((mine, base)) => {
                first[..4].fill(0);
                let bits = version ^ base;
                let rollable = (self.registers[0xa4] & 0xffff) << 13;
                if first != *mine || bits & !rollable != 0 {
                    return None;
                }
                (bits, 0)
            }
            None => {
                let midstate = compress(SHA_START, first);
                (0, work.midstates.iter().position(|m| *m == midstate)?)
            }
        };
        let zeros = work.zero_bits(work.midstate(version_bits, index), nonce);
        if zeros < 32 + self.ticket_bits() {
            return None;
        }
        Some(self.found(work, nonce, version_bits, index, zeros))
    }
}
