//! An engine and a simulated chain, connected.
#![allow(dead_code)]

use bm13xx::registers::ticket_mask;
use bm13xx::spec::Place;
use bm13xx::*;
use bm13xx_sim::{Chain, Model};

/// A chip, its simulation, and a board like one it is built for.
#[derive(Clone, Copy)]
pub struct Kit {
    pub model: Model,
    pub chip: &'static ChipSpec,
    pub baud: u32,
    pub drive: IoDrive,
    pub relay: RelayRule,
    pub clock_delay: u8,
    pub analog_mux: u32,
    /// Chips and domains of a full board.
    pub full: (u16, u16),
}

const fn drive(normal: u32, domain_end: Option<u32>) -> IoDrive {
    IoDrive { normal, domain_end }
}

/// Antminer S19j Pro.
pub static BM1362: Kit = Kit {
    model: Model::Bm1362,
    chip: chips::BM1362,
    baud: 3_125_000,
    drive: drive(0x0001_1111, None),
    relay: RelayRule::None,
    clock_delay: 0x08,
    analog_mux: 3,
    full: (126, 42),
};
/// Antminer S19 XP.
pub static BM1366: Kit = Kit {
    model: Model::Bm1366,
    chip: chips::BM1366,
    baud: 1_000_000,
    drive: drive(0x0211_1111, Some(0x0211_f111)),
    relay: RelayRule::DomainEdges,
    clock_delay: 0x20,
    analog_mux: 3,
    full: (110, 11),
};
/// Antminer S21.
pub static BM1368: Kit = Kit {
    model: Model::Bm1368,
    chip: chips::BM1368,
    baud: 3_125_000,
    drive: drive(0x0211_1111, Some(0x0211_f111)),
    relay: RelayRule::DomainEdges,
    clock_delay: 0x18,
    analog_mux: 3,
    full: (108, 12),
};
/// Antminer S21 XP.
pub static BM1370: Kit = Kit {
    model: Model::Bm1370,
    chip: chips::BM1370,
    baud: 3_125_000,
    drive: drive(0x0001_1111, Some(0x0001_3111)),
    relay: RelayRule::DomainEdges,
    clock_delay: 0x10,
    analog_mux: 2,
    full: (91, 13),
};
pub static BM1372: Kit = Kit {
    model: Model::Bm1372,
    chip: chips::BM1372,
    baud: 3_125_000,
    drive: drive(0x0001_1111, Some(0x0001_f111)),
    relay: RelayRule::DomainEdges,
    clock_delay: 0x5a,
    analog_mux: 2,
    full: (60, 12),
};
pub static BM1373: Kit = Kit {
    model: Model::Bm1373,
    ..BM1372
};
pub static BM1397: Kit = Kit {
    model: Model::Bm1397,
    chip: chips::BM1397,
    baud: 3_125_000,
    drive: drive(0x0211_2111, None),
    relay: RelayRule::None,
    clock_delay: 0xb4,
    analog_mux: 0,
    full: (48, 16),
};

pub static ALL: [&Kit; 7] = [
    &BM1362, &BM1366, &BM1368, &BM1370, &BM1372, &BM1373, &BM1397,
];

impl Kit {
    /// Lengths to test: one chip, two, an odd number and a full board.
    pub fn lengths(&self) -> [u16; 4] {
        [1, 2, 5, self.full.0]
    }

    pub fn board(&self, chips: u16) -> Board {
        let domains = if chips == self.full.0 { self.full.1 } else { 1 };
        Board {
            chips,
            domains,
            crystal: Hertz::mhz(25),
            reset_baud: 115_200,
            baud: self.baud,
            io_drive: self.drive,
            relay: self.relay,
            clock_delay: self.clock_delay,
            analog_mux: self.analog_mux,
            frequency: (Hertz::mhz(50), Hertz::mhz(800)),
            count: CountPolicy::Exact,
            reset: ResetTiming::default(),
        }
    }

    /// Slow, so that bring-up has only a few steps.
    pub fn config(&'static self, chips: u16) -> Config {
        Config {
            chip: &self.chip,
            board: self.board(chips),
            operating: Operating {
                start: Hertz::khz(62_500),
                target: Hertz::mhz(75),
                version_mask: 0x1fff_e000,
                ticket_difficulty: 256,
            },
            accept_experimental: true,
        }
    }

    pub fn rig(&'static self, chips: u16) -> Rig {
        Rig::new(self, self.config(chips))
    }

    /// A chain that is up.
    pub fn running(&'static self, chips: u16) -> Rig {
        let mut rig = self.rig(chips);
        rig.bring_up();
        rig
    }
}

/// What goes wrong with a transmit.
#[derive(Debug, Clone, Copy)]
pub struct Fault {
    /// Which transmit, counted from now.
    pub after: usize,
    /// How many bytes still go out.
    pub sent: Sent,
    /// Whether the host reports an error. If not, it never reports anything.
    pub reported: bool,
}

#[derive(Debug, Clone, Copy)]
pub enum Sent {
    Bytes(usize),
    AllBut(usize),
}

pub struct Rig {
    pub kit: Kit,
    pub engine: Engine<256>,
    pub sim: Chain,
    pub now: u64,
    pub fault: Option<Fault>,
    /// Transmits so far.
    pub transmits: usize,
    /// Everything reported, with its time.
    pub events: Vec<(u64, Event)>,
    /// Compare the engine's knowledge with the chips after every action.
    pub check: bool,
    /// An action the test never reports.
    stuck: bool,
}

impl Rig {
    pub fn new(kit: &Kit, config: Config) -> Self {
        Self {
            kit: *kit,
            engine: Engine::new(config).expect("good configuration"),
            sim: Chain::new(kit.model, config.board.chips as usize),
            now: 1_000,
            fault: None,
            transmits: 0,
            events: Vec::new(),
            check: true,
            stuck: false,
        }
    }

    pub fn at(&self) -> Instant {
        Instant::from_micros(self.now)
    }

    fn feed(&mut self) {
        let mut buf = [0; 64];
        loop {
            // The engine has room for 256 bytes; hand over less than that at a time.
            let n = self.sim.receive(self.now, &mut buf);
            if n == 0 {
                return;
            }
            let mut rest = &buf[..n];
            while !rest.is_empty() {
                let taken = self.engine.receive(Instant::from_micros(self.now), rest);
                rest = &rest[taken..];
                if !rest.is_empty()
                    && let Output::Event(event) = self.engine.poll_output(self.at())
                {
                    self.events.push((self.now, event));
                }
            }
        }
    }

    /// Do one thing. Returns an event if there was one. Time does not pass `until`.
    pub fn step(&mut self, until: u64) -> Option<Event> {
        self.feed();
        let now = self.at();
        match self.engine.poll_output(now) {
            Output::Transmit(frame) => {
                let frame = frame.to_vec();
                self.transmits += 1;
                if let Some(fault) = &mut self.fault {
                    if fault.after == 0 {
                        let sent = match fault.sent {
                            Sent::Bytes(n) => n.min(frame.len()),
                            Sent::AllBut(n) => frame.len().saturating_sub(n),
                        };
                        self.sim.transmit(self.now, &frame[..sent]);
                        if fault.reported {
                            self.engine.action_failed(now);
                        } else {
                            self.stuck = true;
                        }
                        self.fault = None;
                        return None;
                    }
                    fault.after -= 1;
                }
                self.sim.transmit(self.now, &frame);
                // Like a UART whose flush returns early.
                self.engine.action_done(now);
                self.check_known();
            }
            Output::SetBaud(baud) => {
                self.sim.set_baud(baud);
                self.engine.action_done(now);
            }
            Output::SetReset(level) => {
                self.sim.set_reset(self.now, level == Level::High);
                self.engine.action_done(now);
            }
            Output::Event(event) => {
                self.events.push((self.now, event));
                return Some(event);
            }
            Output::WaitUntil(when) => {
                assert!(when > now, "waiting for the past");
                self.pass_time(when.as_micros().min(until));
            }
            Output::Idle => self.pass_time(until),
        }
        None
    }

    fn pass_time(&mut self, until: u64) {
        let next = self
            .sim
            .next_byte_at()
            .unwrap_or(u64::MAX)
            .max(self.now + 1);
        self.now = until.min(next).max(self.now);
    }

    /// Run until this moment.
    pub fn run_until(&mut self, until: u64) {
        while self.now < until {
            self.step(until);
        }
    }

    pub fn run_ms(&mut self, ms: u64) {
        self.run_until(self.now + ms * 1000);
    }

    /// Run until an event for which `wanted` has an answer, at most ten virtual minutes.
    pub fn until<T>(&mut self, mut wanted: impl FnMut(&Event) -> Option<T>) -> T {
        let limit = self.now + 600_000_000;
        while self.now < limit {
            if let Some(event) = self.step(limit)
                && let Some(found) = wanted(&event)
            {
                return found;
            }
        }
        let last = &self.events[self.events.len().saturating_sub(10)..];
        panic!(
            "{}: the event did not come; last ones: {last:?}",
            self.kit.chip.name
        );
    }

    pub fn bring_up(&mut self) {
        self.engine.bring_up().expect("down");
        let result = self.until(|event| match event {
            Event::Running { chips } => Some(Ok(*chips)),
            Event::BringUpFailed(error) => Some(Err(*error)),
            _ => None,
        });
        result.expect("bring-up");
    }

    pub fn apply(&mut self) -> Pending {
        self.engine.apply().expect("running");
        self.applied()
    }

    pub fn applied(&mut self) -> Pending {
        self.until(|event| match event {
            Event::Applied(pending) => Some(*pending),
            _ => None,
        })
    }

    /// Verify, return the number of wrong values.
    pub fn verify(&mut self) -> u16 {
        self.engine.verify().expect("read lane free");
        self.until(|event| match event {
            Event::VerifyDone { mismatches } => Some(*mismatches),
            _ => None,
        })
    }

    /// The count of events so far for which `test` holds.
    pub fn count(&self, test: impl Fn(&Event) -> bool) -> usize {
        self.events.iter().filter(|(_, event)| test(event)).count()
    }

    pub fn chips(&self) -> impl Iterator<Item = ChipIndex> + use<> {
        (0..self.engine.chip_count()).map(ChipIndex)
    }

    /// Everything the engine claims to know is true.
    pub fn check_known(&self) {
        if !self.check || self.engine.phase() == Phase::Down {
            return;
        }
        for chip in self.chips() {
            for setting in Setting::ALL {
                let (Known::Assumed(value) | Known::Verified(value)) =
                    self.engine.known(chip, setting)
                else {
                    continue;
                };
                self.assert_holds(chip, value);
            }
        }
    }

    /// The simulated chip holds this value.
    pub fn assert_holds(&self, chip: ChipIndex, value: SettingValue) {
        let i = chip.0 as usize;
        let register = |r| self.sim.register(i, r);
        let what = format!("{} {chip:?} at {}: {value:?}", self.kit.chip.name, self.now);
        match value {
            SettingValue::HashFrequency(f) => {
                let real = self.sim.clock(i);
                // The BM1397 comes out of reset with another divider behind the PLL.
                let divided = self.engine.phase() == Phase::BringingUp && real * 8.0 == f.0 as f64;
                assert!(
                    (real - f.0 as f64).abs() <= 1.0 || divided,
                    "{what}: {real}"
                );
            }
            SettingValue::NonceReporting(on) => {
                assert_eq!(register(0x18) & 0x8000_0000 != 0, on, "{what}");
            }
            SettingValue::ClockDelay(delay) => {
                assert_eq!(self.sim.core_register(i, 1, 0), delay as u16, "{what}");
            }
            SettingValue::IoDrive(drive) => assert_eq!(register(0x58), drive, "{what}"),
            SettingValue::TicketDifficulty(d) => {
                assert_eq!(register(0x14), ticket_mask(d), "{what}");
            }
            SettingValue::VersionMask(mask) => {
                assert_eq!((register(0xa4) & 0xffff) << 13, mask, "{what}");
            }
            SettingValue::HashCountingNumber(n) => assert_eq!(register(0x10), n, "{what}"),
            SettingValue::Raw(raw) => panic!("{what}: {raw:x}"),
        }
    }

    /// Every chip holds everything that is wanted from it.
    pub fn assert_as_wanted(&self) {
        for chip in self.chips().filter(|&chip| !self.engine.is_silent(chip)) {
            for setting in Setting::ALL {
                if setting == Setting::HashCountingNumber {
                    continue;
                }
                if let Some(value) = self.engine.wanted(chip, setting) {
                    self.assert_holds(chip, value);
                }
            }
            for rule in self.kit.chip.settings {
                let Place::Register(register) = rule.place else {
                    continue;
                };
                if let Some((value, compare)) = self.engine.wanted_register(chip, register) {
                    let holds = self.sim.register(chip.0 as usize, register);
                    assert_eq!(
                        (holds ^ value) & compare,
                        0,
                        "{} {chip:?}: register {register:02x} is {holds:08x}, wanted {value:08x}",
                        self.kit.chip.name
                    );
                }
            }
        }
        if self.kit.chip.rolling.is_some() {
            let want = self
                .engine
                .wanted(ChipIndex(0), Setting::HashCountingNumber);
            for chip in self.chips().filter(|&chip| !self.engine.is_silent(chip)) {
                self.assert_holds(chip, want.expect("has one"));
            }
        }
    }

    /// No chip changed its clock by more than one step at once, or sooner than it may.
    pub fn assert_gentle(&self) {
        let step = self.kit.chip.pll.max_step.0 as f64 + 1.0;
        let settle = self
            .kit
            .chip
            .pll
            .settle
            .down_us
            .min(self.kit.chip.pll.settle.up_us) as u64;
        let mut last = vec![None; self.sim.len()];
        for change in self.sim.clock_changes() {
            // Below the start frequency, the BM1397 is set up in one go.
            if change.to <= 62.5e6 && self.kit.chip.name == "BM1397" {
                continue;
            }
            let size = (change.to - change.from).abs();
            assert!(size <= step, "{}: {change:?}", self.kit.chip.name);
            if let Some(before) = last[change.chip].replace(change.at) {
                let gap = change.at - before;
                assert!(
                    gap >= settle,
                    "{}: {gap} us before {change:?}",
                    self.kit.chip.name
                );
            }
        }
    }
}

pub fn mhz(mhz: f64) -> SettingValue {
    SettingValue::HashFrequency(Hertz((mhz * 1e6) as u32))
}

/// A job with some header.
pub fn job(seed: u8) -> Job {
    Job::from(protocol::Header {
        version: 0x2000_0000,
        prev_hash: core::array::from_fn(|i| seed ^ i as u8),
        merkle_root: core::array::from_fn(|i| seed.wrapping_mul(7) ^ (3 * i) as u8),
        time: 0x6770_0000 + seed as u32,
        bits: 0x1702_4ce1,
    })
}
