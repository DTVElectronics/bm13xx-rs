//! The chain: wires, time and faults.

use std::collections::VecDeque;

use crate::chip::{Chip, I2cDevice, Work};
use crate::model::{Model, Search};
use crate::wire::{Command, Decoder, reply};

/// A chip takes this long to answer.
const TURNAROUND: u64 = 20;
/// UARTs understand each other up to this difference.
const BAUD_TOLERANCE: f64 = 0.05;

/// Something that goes wrong with one reply.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ReplyFault {
    /// The whole reply is lost.
    Lose,
    /// This byte is lost.
    LoseByte(usize),
    /// These bits of this byte are flipped.
    Damage(usize, u8),
    /// An extra byte appears before this one.
    Insert(usize, u8),
}

/// A write that changed the core clock of a chip.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ClockChange {
    /// When, in microseconds.
    pub at: u64,
    /// The chip, 0 next to the host.
    pub chip: usize,
    /// Clock before, in hertz.
    pub from: f64,
    /// Clock after.
    pub to: f64,
}

/// A chain of simulated chips in virtual time. All times are in microseconds and never go back.
///
/// The host's side is [`set_reset`](Self::set_reset), [`set_baud`](Self::set_baud),
/// [`transmit`](Self::transmit) and [`receive`](Self::receive). Everything else is for the test.
pub struct Chain {
    chips: Vec<Chip>,
    in_reset: bool,
    host_baud: u32,
    /// When the last byte from the host is over.
    command_wire_free: u64,
    /// When the last byte to the host is over.
    reply_wire_free: u64,
    replies: VecDeque<(u64, u8)>,
    now: u64,
    /// Chips from this one on are cut off.
    cut: Option<usize>,
    patience: Option<u64>,
    lose_frames: u32,
    reply_gap: u64,
    reply_faults: VecDeque<(u32, ReplyFault)>,
    replies_sent: u32,
    nonces: Option<u32>,
    solutions: Vec<[u8; 80]>,
    // What happened.
    tap: Decoder,
    commands: Vec<(u64, Command)>,
    bytes: Vec<u8>,
    clock_changes: Vec<ClockChange>,
}

impl Chain {
    /// A chain of `count` chips with a 25 MHz crystal, held in reset.
    pub fn new(model: Model, count: usize) -> Self {
        Self::mixed(&vec![model; count])
    }

    /// A chain of different chips.
    pub fn mixed(models: &[Model]) -> Self {
        let chip = |(i, &model): (usize, &Model)| Chip::new(model, 25_000_000, i as u64 + 1);
        let short_job = |model: &Model| if model.traits().rolls { 88 } else { 56 };
        let mut tap = Decoder::default();
        tap.short_job = models.first().map_or(88, short_job);
        Self {
            chips: models.iter().enumerate().map(chip).collect(),
            in_reset: true,
            host_baud: 115_200,
            command_wire_free: 0,
            reply_wire_free: 0,
            replies: VecDeque::new(),
            now: 0,
            cut: None,
            patience: Some(5_000),
            lose_frames: 0,
            reply_gap: 0,
            reply_faults: VecDeque::new(),
            replies_sent: 0,
            nonces: None,
            solutions: Vec::new(),
            tap,
            commands: Vec::new(),
            bytes: Vec::new(),
            clock_changes: Vec::new(),
        }
    }

    // -----------------------------------------------------------------------------------------
    // The host's side
    // -----------------------------------------------------------------------------------------

    /// Drive the reset pin. `true` lets the chips run.
    pub fn set_reset(&mut self, at: u64, high: bool) {
        self.run_until(at);
        if self.in_reset && high {
            for chip in &mut self.chips {
                chip.reset(at);
            }
        }
        if !high {
            self.replies.clear();
            self.tap.clear();
            self.command_wire_free = at;
        }
        self.in_reset = !high;
    }

    /// Set the host's baud rate.
    pub fn set_baud(&mut self, baud: u32) {
        self.host_baud = baud;
    }

    /// Send bytes. They follow each other, and those sent before, without a pause.
    pub fn transmit(&mut self, at: u64, bytes: &[u8]) {
        self.run_until(at);
        self.bytes.extend(bytes);
        let byte_time = 10e6 / self.host_baud as f64;
        let start = self.command_wire_free.max(at);
        for (i, &byte) in bytes.iter().enumerate() {
            let heard = start + ((i + 1) as f64 * byte_time) as u64;
            self.byte_heard(heard, byte);
        }
        self.command_wire_free = start + (bytes.len() as f64 * byte_time).ceil() as u64;
    }

    /// Bytes that have arrived by now, at most `out.len()`.
    pub fn receive(&mut self, at: u64, out: &mut [u8]) -> usize {
        self.run_until(at);
        let mut n = 0;
        while n < out.len() && self.replies.front().is_some_and(|&(when, _)| when <= at) {
            out[n] = self.replies.pop_front().expect("not empty").1;
            n += 1;
        }
        n
    }

    /// When the next byte arrives, as far as is known now.
    pub fn next_byte_at(&self) -> Option<u64> {
        let mined = self.nonces.and_then(|_| {
            let due = self.reachable().filter(|chip| chip.reports_nonces());
            due.filter_map(|chip| {
                let rate = chip.hashrate();
                (rate > 0.0).then(|| self.now + (chip.to_next / rate * 1e6) as u64 + 1)
            })
            .min()
        });
        let sent = self.replies.front().map(|&(when, _)| when);
        match (sent, mined) {
            (Some(a), Some(b)) => Some(a.min(b)),
            (a, b) => a.or(b),
        }
    }

    // -----------------------------------------------------------------------------------------
    // Setting the scene
    // -----------------------------------------------------------------------------------------

    /// After how long a pause chips give up on a frame that is not complete; `None`: never. The
    /// real chips' behaviour is not known. The default is 5 ms.
    pub fn set_patience(&mut self, pause: Option<u64>) {
        self.patience = pause;
    }

    /// Pause between two replies on the wire, as when each chip passes on the replies of those behind
    /// it only after a while. 0 at first.
    pub fn set_reply_gap(&mut self, pause: u64) {
        self.reply_gap = pause;
    }

    /// Let hashing chips find nonces at the rate their clock and ticket mask give. Each nonce is
    /// found by hashing, but only `bits` leading zero bits are asked for, so that a test does not
    /// take days. `None` stops it.
    pub fn set_nonces(&mut self, bits: Option<u32>) {
        self.nonces = bits;
    }

    /// Make one chip find a nonce now. `false` if it has no job.
    pub fn mine(&mut self, chip: usize, bits: u32) -> bool {
        let Some(found) = self.chips[chip].mine(bits) else {
            return false;
        };
        self.send_nonce(self.now, chip, found);
        true
    }

    /// A header that has been solved. Whoever gets its job and covers its nonce reports it.
    pub fn add_solution(&mut self, header: [u8; 80]) {
        self.solutions.push(header);
    }

    /// Fraction of a chip's nonces that are wrong, 0 at first.
    pub fn set_error_rate(&mut self, chip: usize, rate: f64) {
        self.chips[chip].error_rate = rate;
    }

    /// Temperature of a die in degrees Celsius.
    pub fn set_temperature(&mut self, chip: usize, celsius: f64) {
        self.chips[chip].temperature = celsius;
    }

    /// One of the four supply voltages of a die, in millivolts.
    pub fn set_supply(&mut self, chip: usize, channel: usize, millivolts: f64) {
        self.chips[chip].supplies_mv[channel] = millivolts;
    }

    /// Put an I2C device with these registers next to a chip.
    pub fn attach_i2c(&mut self, chip: usize, address: u8, registers: [u8; 256]) {
        self.chips[chip].i2c = Some(I2cDevice { address, registers });
    }

    /// A register of the I2C device next to a chip.
    pub fn i2c_register(&self, chip: usize, register: u8) -> Option<u8> {
        self.chips[chip]
            .i2c
            .as_ref()
            .map(|d| d.registers[register as usize])
    }

    /// Cut the chain before this chip. `None` mends it.
    pub fn cut_before(&mut self, chip: Option<usize>) {
        self.cut = chip;
    }

    /// Let a chip die, or come back in the state it was in.
    pub fn set_alive(&mut self, chip: usize, alive: bool) {
        self.chips[chip].alive = alive;
    }

    /// Let a chip reset itself, as after a dip of its supply.
    pub fn reset_chip(&mut self, chip: usize) {
        let now = self.now;
        self.chips[chip].reset(now);
    }

    /// Let a chip miss the next frames.
    pub fn miss_frames(&mut self, chip: usize, frames: u32) {
        self.chips[chip].miss_frames = frames;
    }

    /// Let the next frames get lost on their way to all chips.
    pub fn lose_frames(&mut self, frames: u32) {
        self.lose_frames = frames;
    }

    /// Damage the reply after the next `skip` ones.
    pub fn fault_reply(&mut self, skip: u32, fault: ReplyFault) {
        self.reply_faults
            .push_back((self.replies_sent + skip, fault));
    }

    /// Nothing goes wrong with later replies and frames any more.
    pub fn clear_faults(&mut self) {
        self.reply_faults.clear();
        self.lose_frames = 0;
    }

    // -----------------------------------------------------------------------------------------
    // Looking inside
    // -----------------------------------------------------------------------------------------

    /// Number of chips.
    pub fn len(&self) -> usize {
        self.chips.len()
    }

    /// Whether there are no chips.
    pub fn is_empty(&self) -> bool {
        self.chips.is_empty()
    }

    /// Whether the chips are held in reset.
    pub fn in_reset(&self) -> bool {
        self.in_reset
    }

    /// The address a chip has been given.
    pub fn address(&self, chip: usize) -> Option<u8> {
        self.chips[chip].address
    }

    /// A register as it was last written, or as it is after a reset.
    pub fn register(&self, chip: usize, register: u8) -> u32 {
        self.chips[chip].registers[register as usize]
    }

    /// What process monitor `which` of a core reads while it runs.
    pub fn process_monitor(&self, chip: usize, core: u16, which: u8) -> u16 {
        self.chips[chip].monitor(core, 4 | which)
    }

    /// A core register.
    pub fn core_register(&self, chip: usize, core: u16, register: u8) -> u16 {
        self.chips[chip].read_core(core, register, 0)
    }

    /// Core clock in hertz.
    pub fn clock(&self, chip: usize) -> f64 {
        self.chips[chip].clock()
    }

    /// Baud rate the chip is set to.
    pub fn chip_baud(&self, chip: usize) -> f64 {
        self.chips[chip].baud()
    }

    /// Whether a chip has a job, enabled cores and a clock.
    pub fn is_hashing(&self, chip: usize) -> bool {
        self.chips[chip].is_hashing()
    }

    /// Hashes per second of all chips.
    pub fn hashrate(&self) -> f64 {
        self.chips.iter().map(Chip::hashrate).sum()
    }

    /// The first nonce a chip tries with core 0, and how many it tries with each version.
    pub fn nonce_range(&self, chip: usize) -> (u32, u32) {
        (self.chips[chip].start(), self.chips[chip].swept())
    }

    /// Bytes of a frame that is not complete, as a chip holds them.
    pub fn held_bytes(&self, chip: usize) -> usize {
        self.chips[chip].decoder.held()
    }

    /// Every correct command sent so far and when it was complete, whether or not a chip took it.
    pub fn commands(&self) -> &[(u64, Command)] {
        &self.commands
    }

    /// Every byte sent so far.
    pub fn bytes(&self) -> &[u8] {
        &self.bytes
    }

    /// Every change of a core clock so far.
    pub fn clock_changes(&self) -> &[ClockChange] {
        &self.clock_changes
    }

    /// Forget commands, bytes and clock changes.
    pub fn clear_history(&mut self) {
        self.commands.clear();
        self.bytes.clear();
        self.clock_changes.clear();
    }

    // -----------------------------------------------------------------------------------------
    // Inside
    // -----------------------------------------------------------------------------------------

    fn reachable(&self) -> impl Iterator<Item = &Chip> {
        let end = self.cut.unwrap_or(self.chips.len()).min(self.chips.len());
        self.chips[..end].iter().filter(|chip| chip.alive)
    }

    /// Let the chips hash until `at`.
    fn run_until(&mut self, at: u64) {
        while self.now < at {
            // Not further than one job reply at a time, so that they come in order.
            let step = match (self.nonces, self.next_mined()) {
                (Some(bits), Some((when, i))) if when <= at && !self.in_reset => {
                    self.advance_all(when);
                    let gap = self.chips[i].draw_gap();
                    self.chips[i].to_next = gap;
                    let reachable = i < self.cut.unwrap_or(usize::MAX);
                    if self.chips[i].reports_nonces()
                        && reachable
                        && let Some(found) = self.chips[i].mine(bits)
                    {
                        self.send_nonce(when, i, found);
                    }
                    when
                }
                _ => {
                    self.advance_all(at);
                    at
                }
            };
            self.now = step.max(self.now);
        }
    }

    fn advance_all(&mut self, to: u64) {
        for chip in &mut self.chips {
            let hashes = chip.advance(to);
            chip.to_next -= hashes;
        }
        self.now = self.now.max(to);
    }

    fn next_mined(&self) -> Option<(u64, usize)> {
        let due = self.chips.iter().enumerate().filter_map(|(i, chip)| {
            let rate = chip.hashrate();
            (rate > 0.0).then(|| {
                (
                    self.now + (chip.to_next.max(0.0) / rate * 1e6) as u64 + 1,
                    i,
                )
            })
        });
        due.min()
    }

    fn byte_heard(&mut self, at: u64, byte: u8) {
        let end = self.cut.unwrap_or(self.chips.len()).min(self.chips.len());
        let whole = self.tap.push(at, byte, None);
        let lost = whole.is_some() && self.lose_frames > 0;
        if let Some(command) = whole {
            self.commands.push((at, command));
        }
        if self.in_reset {
            return;
        }
        if lost {
            self.lose_frames -= 1;
            for chip in &mut self.chips {
                chip.decoder.clear();
            }
            return;
        }
        // Given to the first chip that has none, and not passed on.
        let mut address_taken = false;
        for i in 0..end {
            let chip = &mut self.chips[i];
            let ratio = chip.baud() / self.host_baud as f64;
            if !chip.alive || (ratio - 1.0).abs() > BAUD_TOLERANCE {
                continue;
            }
            let Some(command) = chip.decoder.push(at, byte, self.patience) else {
                continue;
            };
            if chip.miss_frames > 0 {
                chip.miss_frames -= 1;
                continue;
            }
            match command {
                Command::SetAddress(address) => {
                    if chip.inactive && !address_taken {
                        chip.address = Some(address & (0xff >> (8 - chip.traits().address_bits)));
                        chip.inactive = false;
                        address_taken = true;
                    }
                }
                other => self.obey(at, i, other),
            }
        }
    }

    fn obey(&mut self, at: u64, i: usize, command: Command) {
        let chip = &mut self.chips[i];
        let address = chip.address.unwrap_or(0);
        let meant = |to: Option<u8>| to.is_none_or(|to| to == address);
        match command {
            Command::ChainInactive => {
                chip.address = None;
                chip.inactive = true;
            }
            Command::Write {
                to,
                register,
                value,
            } if meant(to) => {
                let before = chip.clock();
                let answers = chip.write(at, register, value);
                let after = chip.clock();
                if before != after {
                    let change = ClockChange {
                        at,
                        chip: i,
                        from: before,
                        to: after,
                    };
                    self.clock_changes.push(change);
                }
                for (core, value) in answers {
                    self.send_register(at, i, 0x40, (core as u32) << 16 | value as u32);
                }
            }
            Command::Read { from, register } if meant(from) => {
                let value = chip.read(at, register);
                self.send_register(at, i, register, value);
            }
            Command::Job(content) => {
                if let Some(work) = Work::parse(chip.traits().rolls, &content) {
                    chip.advance(at);
                    chip.work = Some(work);
                    self.look_for_solutions(at, i);
                }
            }
            Command::Write { .. } | Command::Read { .. } | Command::SetAddress(_) => {}
        }
    }

    /// Report the solutions this chip would come across.
    fn look_for_solutions(&mut self, at: u64, i: usize) {
        for s in 0..self.solutions.len() {
            let header = self.solutions[s];
            let searched = u32::from_be_bytes([header[76], header[77], header[78], header[79]]);
            let chip = &self.chips[i];
            if self.owner(searched) != Some(i) || !chip.reaches(searched) || !chip.reports_nonces()
            {
                continue;
            }
            if let Some(found) = self.chips[i].solve(&header) {
                self.send_nonce(at + 1_000, i, found);
            }
        }
    }

    /// The chip whose part of the nonces this one is in: the one with the last start before it.
    fn owner(&self, searched: u32) -> Option<usize> {
        let traits = self.chips.first()?.traits();
        let (place, core) = match traits.search {
            Search::AddressAt14 => (searched & (0xff << 14), (searched >> 23) & 0xff),
            Search::AddressAt17 | Search::Offset => (searched & 0x01ff_ffff, searched >> 25),
            Search::Anywhere => return Some(searched as usize % self.chips.len()),
        };
        if core >= traits.cores as u32 {
            return None;
        }
        let starts = self
            .chips
            .iter()
            .enumerate()
            .map(|(i, chip)| (chip.start(), i));
        starts
            .filter(|&(start, _)| start <= place)
            .max()
            .map(|(_, i)| i)
    }

    fn send_register(&mut self, at: u64, i: usize, register: u8, value: u32) {
        let v = value.to_be_bytes();
        let address = self.chips[i].address.unwrap_or(0);
        self.send(at, i, [v[0], v[1], v[2], v[3], address, register], 0, false);
    }

    fn send_nonce(&mut self, at: u64, i: usize, found: crate::chip::Found) {
        let n = found.nonce.to_le_bytes();
        let [extra, job] = found.job;
        self.send(
            at,
            i,
            [n[0], n[1], n[2], n[3], extra, job],
            found.version,
            true,
        );
    }

    fn send(&mut self, at: u64, i: usize, payload: [u8; 6], version: u16, is_nonce: bool) {
        let chip = &self.chips[i];
        if self.in_reset || !chip.alive || self.cut.is_some_and(|cut| i >= cut) {
            return;
        }
        let baud = chip.baud();
        let mut frame = reply(payload, chip.rolling().then_some(version), is_nonce);
        let number = self.replies_sent;
        self.replies_sent += 1;
        if let Some(at) = self.reply_faults.iter().position(|&(n, _)| n == number) {
            match self.reply_faults.remove(at).expect("just found").1 {
                ReplyFault::Lose => frame.clear(),
                ReplyFault::LoseByte(n) => {
                    frame.remove(n % frame.len());
                }
                ReplyFault::Damage(n, bits) => {
                    let n = n % frame.len();
                    frame[n] ^= bits;
                }
                ReplyFault::Insert(n, byte) => frame.insert(n % (frame.len() + 1), byte),
            }
        }
        // The host makes nothing of another baud rate.
        let garbled = (baud / self.host_baud as f64 - 1.0).abs() > BAUD_TOLERANCE;
        let byte_time = 10e6 / baud;
        let start = self.reply_wire_free.max(at + TURNAROUND);
        for (n, byte) in frame.iter().enumerate() {
            let when = start + ((n + 1) as f64 * byte_time) as u64;
            let byte = if garbled {
                byte.rotate_left(3) ^ 0x5b
            } else {
                *byte
            };
            self.replies.push_back((when, byte));
        }
        let wire = (frame.len() as f64 * byte_time).ceil() as u64;
        self.reply_wire_free = start + wire + self.reply_gap;
    }
}
