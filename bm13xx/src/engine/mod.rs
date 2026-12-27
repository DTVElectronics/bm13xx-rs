//! The engine: decides what to send next, and keeps track of what the chips have been told.
//!
//! It does no input or output itself. The caller asks [`Engine::poll_output`] what to do, does it,
//! reports the outcome with [`Engine::action_done`] or [`Engine::action_failed`], and hands over
//! received bytes with [`Engine::receive`].

mod due;
mod event;
mod jobs;
mod link;
mod procedure;
mod ramp;
mod reads;
mod state;

pub use event::{
    BringUpError, ChipIndex, Chips, ConfigError, Error, Event, JobToken, LinkCounters, Nonce,
    Pending, Rolled, SilentReason,
};
pub use jobs::{Job, QueuedJob};
pub use reads::I2cTransfer;
pub use state::{Known, SettingValue};

use crate::board::{Board, Operating};
use crate::pll::SettleTable;
use crate::protocol::{Destination, Frame, Parsed, Reply, ReplyLength, SHORT_REPLY, parse};
use crate::registers::{CoreControl, PllCode, address, ticket_mask};
use crate::spec::{ChainCx, Chip, ChipSpec, Effect, Maturity, Place, Scope, Setting, SettingRule};
use crate::sweep::SweepInput;
use crate::units::{Hertz, Instant, MS, wire_micros};
use due::DueReplies;
use event::{Queue, register_of};
use jobs::JobLane;
use link::LinkCheck;
use procedure::{Procedure, Work};
use reads::{Belief, ReadLane};
use state::{ANSWERED, ChainValues, ChipState, REPORT_SILENT, REPORTING, SILENT, State};

/// Level of the chips' reset pin.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Level {
    /// The chips are held in reset.
    Low,
    /// The chips run.
    High,
}

/// What the caller has to do next.
#[derive(Debug, PartialEq, Eq)]
pub enum Output<'a, E = Event> {
    /// Send these bytes, all of them, then report. Copy them before calling the engine again.
    Transmit(&'a [u8]),
    /// Wait until everything has left the UART, change its baud rate, then report.
    SetBaud(u32),
    /// Drive the reset pin, then report.
    SetReset(Level),
    /// Something happened. Call again right away.
    Event(E),
    /// Nothing to do before this moment, unless bytes arrive or a new command is given.
    WaitUntil(Instant),
    /// Nothing to do until bytes arrive or a new command is given.
    Idle,
}

/// Where the chain is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Phase {
    /// Held in reset.
    Down,
    /// Between reset and hashing.
    BringingUp,
    /// Hashing, or ready to.
    Running,
}

/// Everything an engine is built from.
#[derive(Clone, Copy)]
pub struct Config {
    /// The chip.
    pub chip: &'static dyn Chip,
    /// The board.
    pub board: Board,
    /// How to run it.
    pub operating: Operating,
    /// Go ahead although the chip is [`Maturity::Experimental`].
    pub accept_experimental: bool,
}

/// An action the caller has been asked for, or an address it applies to.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Op {
    Reset(Level),
    Baud(u32),
    Write {
        to: Chips,
        register: u8,
        value: u32,
    },
    Read {
        from: Chips,
        register: u8,
    },
    ChainInactive,
    SetAddress(u16),
    /// Ask all chips for their ID, after bytes that finish off a frame that was cut short.
    Probe {
        filler: u8,
        len: u8,
    },
    Job,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Lane {
    Phase,
    Link,
    Jobs,
    Procedure,
    Reads,
}

#[derive(Debug, Clone, Copy)]
struct Outstanding {
    op: Op,
    lane: Lane,
    /// Wait after the action, in microseconds.
    settle_us: u32,
    /// When the last byte leaves the wire if the UART is as fast as it should be.
    wire_end: Instant,
    /// When to stop waiting for the caller's report.
    deadline: Instant,
}

/// What a lane wants.
enum Next {
    /// Do this, then wait.
    Do(Op, u32),
    /// Nothing before this moment.
    Wait(Instant),
    /// Something changed, ask again.
    Again,
    /// Nothing.
    Idle,
}

/// An owned [`Output`].
enum Decision {
    Transmit,
    SetBaud(u32),
    SetReset(Level),
    Event(Event),
    Wait(Instant),
    Idle,
}

/// How long an action may stay unreported beyond its time on the wire.
const REPORT_TIMEOUT: u32 = 1_000 * MS;
/// How long to wait before driving a reset pin again that could not be driven.
const RESET_RETRY: u32 = 100 * MS;
/// How long a chip may take to answer, beyond the time on the wire.
const REPLY_TIMEOUT: u32 = 30 * MS;
/// How long to wait for the first of the answers that take `wire_us` on the wire.
const fn patience(wire_us: u32) -> u32 {
    wire_us.saturating_add(REPLY_TIMEOUT)
}

/// How often to ask before giving up.
const TRIES: u8 = 3;
/// How often a chip may say something new before it counts as one that does not answer. The checksum
/// of a reply has only five bits, so what contradicts the engine is believed when it comes twice.
const DOUBTS: u8 = 5;
/// How long both reply lengths are accepted after version rolling is switched on.
const SWITCH_WINDOW: u32 = 200 * MS;

const RX_BUFFER: usize = 256;

struct Receiver {
    buf: [u8; RX_BUFFER],
    len: u16,
    last_byte: Instant,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum ReplyMode {
    Short,
    Switching(Instant),
    Long,
}

/// The chain's wanted values, where a chip has none of its own.
#[derive(Debug, Clone, Copy)]
struct Defaults {
    start_pll: u32,
    pll: u32,
    ticket_mask: u32,
    version_mask: u32,
    /// `None`: computed.
    hash_counting: Option<u32>,
    reporting: bool,
}

/// Drives a chain of up to `N` chips.
///
/// See the [crate documentation](crate) for how to use it.
pub struct Engine<const N: usize> {
    chip: &'static dyn Chip,
    spec: &'static ChipSpec,
    board: Board,
    defaults: Defaults,
    /// Waits after frequency steps.
    settle: SettleTable,
    phase: Phase,
    /// `None` if the level is not known.
    reset: Option<Level>,
    reset_retry: Instant,
    /// Chips in use.
    count: u16,
    stride: u16,
    chips: [ChipState; N],
    chain: ChainValues,
    frame: Frame,
    outstanding: Option<Outstanding>,
    wire_free: Instant,
    baud: u32,
    rx: Receiver,
    reply_mode: ReplyMode,
    due: DueReplies,
    events: Queue<4>,
    silent_reports: u16,
    counters: LinkCounters,
    link: Option<LinkCheck>,
    work: Procedure,
    reads: ReadLane,
    jobs: JobLane,
}

impl<const N: usize> Engine<N> {
    /// Check the configuration and build an engine. Nothing is sent before
    /// [`bring_up`](Self::bring_up), except that the first output asserts reset.
    pub fn new(config: Config) -> Result<Self, ConfigError> {
        let Config {
            chip,
            board,
            operating,
            accept_experimental,
        } = config;
        let spec = chip.spec();
        if spec.maturity == Maturity::Experimental && !accept_experimental {
            return Err(ConfigError::Experimental);
        }
        if board.chips as usize > N {
            return Err(ConfigError::ChipCount);
        }
        let stride = spec
            .geometry
            .stride(board.chips)
            .ok_or(ConfigError::ChipCount)?;
        if board.domains == 0 || board.chips % board.domains != 0 {
            return Err(ConfigError::Domains);
        }
        if board.reset_baud == 0
            || (board.baud != board.reset_baud
                && spec.uart.writes(board.baud, board.crystal).is_none())
        {
            return Err(ConfigError::Baud);
        }
        if operating.start > operating.target
            || operating.start.0 == 0
            || operating.target > board.frequency.1
        {
            return Err(ConfigError::Frequency);
        }
        let limits = (Hertz(1), board.frequency.1);
        let solve = |f| {
            spec.pll
                .solve(f, limits, board.crystal)
                .ok_or(ConfigError::Frequency)
        };
        let defaults = Defaults {
            start_pll: solve(operating.start)?,
            pll: solve(operating.target)?,
            ticket_mask: ticket_mask(operating.ticket_difficulty),
            version_mask: operating.version_mask,
            hash_counting: None,
            reporting: true,
        };
        if operating.target < board.frequency.0 {
            return Err(ConfigError::Frequency);
        }
        if operating.ticket_difficulty == 0 {
            return Err(ConfigError::TicketDifficulty);
        }
        if !version_mask_ok(spec, operating.version_mask) {
            return Err(ConfigError::VersionMask);
        }
        Ok(Self {
            chip,
            spec,
            board,
            defaults,
            settle: spec.pll.settle,
            phase: Phase::Down,
            reset: None,
            reset_retry: Instant::from_micros(0),
            count: board.chips,
            stride,
            chips: [ChipState::NEW; N],
            chain: ChainValues::NEW,
            frame: Frame::EMPTY,
            outstanding: None,
            wire_free: Instant::from_micros(0),
            baud: board.reset_baud,
            rx: Receiver {
                buf: [0; RX_BUFFER],
                len: 0,
                last_byte: Instant::from_micros(0),
            },
            reply_mode: ReplyMode::Short,
            due: DueReplies::NONE,
            events: Queue::EMPTY,
            silent_reports: 0,
            counters: LinkCounters::default(),
            link: None,
            work: Procedure::IDLE,
            reads: ReadLane::IDLE,
            jobs: JobLane::NEW,
        })
    }

    // ----------------------------------------------------------------------------------------
    // The caller's side
    // ----------------------------------------------------------------------------------------

    /// What to do now.
    ///
    /// After [`Output::Transmit`], [`Output::SetBaud`] or [`Output::SetReset`], no further action is
    /// given out until [`action_done`](Self::action_done) or [`action_failed`](Self::action_failed)
    /// is called. If neither comes within a second, the action counts as failed.
    pub fn poll_output(&mut self, now: Instant) -> Output<'_> {
        match self.decide(now) {
            Decision::Transmit => Output::Transmit(self.frame.bytes()),
            Decision::SetBaud(baud) => Output::SetBaud(baud),
            Decision::SetReset(level) => Output::SetReset(level),
            Decision::Event(event) => Output::Event(event),
            Decision::Wait(until) => Output::WaitUntil(until),
            Decision::Idle => Output::Idle,
        }
    }

    /// The action given out last is complete.
    pub fn action_done(&mut self, now: Instant) {
        let Some(done) = self.outstanding.take() else {
            return;
        };
        // A UART may say it is done before the last byte has left.
        let end = now.max(done.wire_end);
        match done.op {
            Op::Reset(level) => self.reset = Some(level),
            Op::Baud(baud) => self.baud = baud,
            Op::Write {
                to,
                register,
                value,
            } => self.record_write(end, to, register, value),
            Op::Read { .. }
            | Op::ChainInactive
            | Op::SetAddress(_)
            | Op::Probe { .. }
            | Op::Job => {}
        }
        match done.lane {
            Lane::Phase => {}
            Lane::Link => self.link_sent(end),
            Lane::Jobs => self.job_sent(end),
            Lane::Procedure => self.procedure_done(end, done.op, done.settle_us),
            Lane::Reads => self.read_sent(end, done.op, done.settle_us),
        }
    }

    /// The action given out last failed. For a transmit, it does not matter how much was sent.
    pub fn action_failed(&mut self, now: Instant) {
        let Some(failed) = self.outstanding.take() else {
            return;
        };
        let transmit = !matches!(failed.op, Op::Reset(_) | Op::Baud(_));
        if transmit {
            self.counters.failed_transmits = self.counters.failed_transmits.saturating_add(1);
        }
        if failed.op == Op::Job {
            self.job_failed();
        }
        // A step of a ramp may have arrived all the same, and then its wait begins now.
        self.work.round_base = self.work.round_base.max(failed.wire_end);
        match self.phase {
            Phase::Down => {
                self.reset_retry = now.after(RESET_RETRY);
                self.events.push(Event::ResetFailed);
            }
            Phase::BringingUp => self.fail_bring_up(if transmit {
                BringUpError::Transmit
            } else {
                BringUpError::Host
            }),
            Phase::Running => self.start_link_check(now.max(failed.wire_end)),
        }
    }

    /// Hand over received bytes. Returns how many were taken; offer the rest again after
    /// [`poll_output`](Self::poll_output).
    pub fn receive(&mut self, now: Instant, bytes: &[u8]) -> usize {
        if self.phase == Phase::Down {
            return bytes.len();
        }
        let len = self.rx.len as usize;
        let taken = bytes.len().min(RX_BUFFER - len);
        self.rx.buf[len..len + taken].copy_from_slice(&bytes[..taken]);
        self.rx.len += taken as u16;
        if taken > 0 {
            self.rx.last_byte = now;
        }
        taken
    }

    // ----------------------------------------------------------------------------------------
    // Commands
    // ----------------------------------------------------------------------------------------

    /// Reset the chain and bring it to its wanted settings. Ends with [`Event::Running`] or
    /// [`Event::BringUpFailed`].
    pub fn bring_up(&mut self) -> Result<(), Error> {
        if self.phase != Phase::Down {
            return Err(Error::WrongPhase);
        }
        self.phase = Phase::BringingUp;
        self.count = self.board.chips;
        self.forget_chips();
        self.work = Procedure::BRING_UP;
        Ok(())
    }

    /// Hold the chips in reset. The next output asserts it; whatever was given out before no
    /// longer needs a report, and must not get one.
    pub fn shutdown(&mut self) {
        self.go_down();
    }

    /// Change what is wanted from every chip that has no value of its own. Sends nothing, see
    /// [`apply`](Self::apply).
    ///
    /// The computed hash counting number is not always the best one. On a board of 8 BM1370 it is
    /// about 79,000 at 525 MHz; 6724 gave the same hash rate and half the errors in chips near
    /// their voltage limit (register 0x4c: 110 instead of 208 a minute, all chips together).
    ///
    /// Setting [`SettingValue::HashCountingNumber`] replaces the computed number until
    /// [`compute_hash_counting_number`](Self::compute_hash_counting_number). On a long chain or at a
    /// high clock the chips get less than that, so that none repeats the work of the next one.
    pub fn set_default(&mut self, value: SettingValue) -> Result<(), Error> {
        match value {
            SettingValue::HashFrequency(f) => self.defaults.pll = self.solve_within_limits(f)?,
            SettingValue::NonceReporting(on) => {
                self.need(Setting::NonceReporting)?;
                self.defaults.reporting = on;
            }
            SettingValue::ClockDelay(delay) => {
                self.need(Setting::ClockDelay)?;
                self.board.clock_delay = delay;
            }
            SettingValue::IoDrive(drive) => {
                self.need(Setting::IoDrive)?;
                self.board.io_drive.normal = drive;
            }
            SettingValue::TicketDifficulty(difficulty) => {
                self.need(Setting::TicketMask)?;
                if difficulty == 0 {
                    return Err(Error::OutOfRange);
                }
                self.defaults.ticket_mask = ticket_mask(difficulty);
            }
            SettingValue::VersionMask(mask) => {
                self.need(Setting::VersionMask)?;
                if !version_mask_ok(self.spec, mask) {
                    return Err(Error::OutOfRange);
                }
                self.defaults.version_mask = mask;
            }
            SettingValue::HashCountingNumber(number) => {
                self.need(Setting::HashCountingNumber)?;
                if number == 0 {
                    return Err(Error::OutOfRange);
                }
                self.defaults.hash_counting = Some(number);
            }
            SettingValue::Raw(_) => return Err(Error::Unsupported),
        }
        Ok(())
    }

    /// Go back to computing the hash counting number from frequency and chain length.
    pub fn compute_hash_counting_number(&mut self) {
        self.defaults.hash_counting = None;
    }

    /// Wait this long after frequency steps, instead of what the chip's table says. For boards whose
    /// voltage regulators need more time, or less. Applies to the steps that follow.
    pub fn set_settle(&mut self, settle: SettleTable) {
        self.settle = settle;
    }

    /// Give one chip a value of its own. It keeps it when the default changes. Sends nothing.
    pub fn set_override(&mut self, chip: ChipIndex, value: SettingValue) -> Result<(), Error> {
        let i = self.index(chip)?;
        let (setting, pll) = match value {
            SettingValue::HashFrequency(f) => {
                (Setting::HashFrequency, self.solve_within_limits(f)?)
            }
            SettingValue::NonceReporting(_) => (Setting::NonceReporting, 0),
            SettingValue::ClockDelay(_) => (Setting::ClockDelay, 0),
            SettingValue::IoDrive(0) => return Err(Error::OutOfRange),
            SettingValue::IoDrive(_) => (Setting::IoDrive, 0),
            SettingValue::TicketDifficulty(_)
            | SettingValue::VersionMask(_)
            | SettingValue::HashCountingNumber(_)
            | SettingValue::Raw(_) => return Err(Error::Unsupported),
        };
        if self.need(setting)?.scope != Scope::Chip {
            return Err(Error::Unsupported);
        }
        let state = &mut self.chips[i];
        match value {
            SettingValue::NonceReporting(on) => state.set_want_reporting(Some(on)),
            SettingValue::ClockDelay(delay) => state.set_want_clock_delay(Some(delay)),
            SettingValue::IoDrive(drive) => state.want_io_drive = drive,
            _ => state.want_pll = pll,
        }
        Ok(())
    }

    /// Let one chip follow the chain's default again. Sends nothing.
    pub fn clear_override(&mut self, chip: ChipIndex, setting: Setting) -> Result<(), Error> {
        let i = self.index(chip)?;
        let state = &mut self.chips[i];
        match setting {
            Setting::HashFrequency => state.want_pll = 0,
            Setting::NonceReporting => state.set_want_reporting(None),
            Setting::ClockDelay => state.set_want_clock_delay(None),
            Setting::IoDrive => state.want_io_drive = 0,
            Setting::TicketMask | Setting::VersionMask | Setting::HashCountingNumber => {
                return Err(Error::Unsupported);
            }
        }
        Ok(())
    }

    /// Start moving the chain to what is wanted. Ends with [`Event::Applied`]. Changes made in the
    /// meantime are picked up; after a failed write it goes on by itself.
    pub fn apply(&mut self) -> Result<(), Error> {
        self.need_running()?;
        match self.work.work {
            Work::Idle => {
                self.work.start(Work::Apply);
                Ok(())
            }
            Work::Apply => Ok(()),
            Work::BringUp(_) | Work::Restart { .. } => Err(Error::Busy),
        }
    }

    /// Stop moving. A ramp stays where it is; [`apply`](Self::apply) continues it.
    pub fn pause(&mut self) -> Result<(), Error> {
        self.need_running()?;
        if self.work.work == Work::Apply {
            self.work.work = Work::Idle;
        }
        Ok(())
    }

    /// Restart the cores of one chip or of all: bring them down to the start frequency, run the
    /// chip's restart steps on each, which give it its wanted clock delay, and bring them back. The
    /// other chips go on. Ends with [`Event::CoresRestarted`].
    pub fn restart_cores(&mut self, chips: Chips) -> Result<(), Error> {
        self.need_running()?;
        if let Chips::One(chip) = chips {
            self.active(chip)?;
        }
        if self.spec.core_restart.is_empty() {
            return Err(Error::Unsupported);
        }
        if self.work.work != Work::Idle {
            return Err(Error::Busy);
        }
        self.work.start_restart(chips);
        Ok(())
    }

    // ----------------------------------------------------------------------------------------
    // Questions
    // ----------------------------------------------------------------------------------------

    /// Where the chain is.
    pub fn phase(&self) -> Phase {
        self.phase
    }

    /// The chip this engine drives.
    pub fn spec(&self) -> &'static ChipSpec {
        self.spec
    }

    /// The board, with changes made through [`set_default`](Self::set_default).
    pub fn board(&self) -> &Board {
        &self.board
    }

    /// Chips on the chain. After a bring-up, those that answered.
    pub fn chip_count(&self) -> u16 {
        self.count
    }

    /// Whether the chip still answers.
    pub fn is_silent(&self, chip: ChipIndex) -> bool {
        self.index(chip).is_ok_and(|i| self.chips[i].is(SILENT))
    }

    /// What is known about a setting of a chip.
    pub fn known(&self, chip: ChipIndex, setting: Setting) -> Known {
        let Ok(i) = self.index(chip) else {
            return Known::Unknown;
        };
        let value = || {
            self.spec
                .value_of(setting, self.known_raw(i, setting), self.board.crystal)
        };
        match self.chips[i].state(setting) {
            State::Unknown => Known::Unknown,
            State::Assumed => Known::Assumed(value()),
            State::Verified => Known::Verified(value()),
        }
    }

    /// What is wanted from a chip: its own value, or the chain's. `None` if the chip does not have
    /// this setting.
    pub fn wanted(&self, chip: ChipIndex, setting: Setting) -> Option<SettingValue> {
        let i = self.index(chip).ok()?;
        let raw = match setting {
            Setting::HashCountingNumber => self.wanted_hash_counting()?,
            _ => self.wanted_raw(i, setting)?,
        };
        Some(self.spec.value_of(setting, raw, self.board.crystal))
    }

    /// What a register of a chip should read, if it holds a setting: the value wanted and the bits
    /// of it that read back as written. While a ramp or an [`apply`](Self::apply) is under way the
    /// chip may still hold the value before.
    pub fn wanted_register(&self, chip: ChipIndex, register: u8) -> Option<(u32, u32)> {
        let i = self.index(chip).ok()?;
        let rule = (self.spec.settings.iter()).find(|r| r.place == Place::Register(register))?;
        let value = match rule.setting {
            Setting::HashCountingNumber => self.wanted_hash_counting()?,
            setting => self.wanted_raw(i, setting)?,
        };
        Some((value, rule.compare))
    }

    /// The core clock of a chip, if it is known.
    pub fn frequency(&self, chip: ChipIndex) -> Option<Hertz> {
        match self.known(chip, Setting::HashFrequency) {
            Known::Assumed(SettingValue::HashFrequency(f))
            | Known::Verified(SettingValue::HashFrequency(f)) => Some(f),
            _ => None,
        }
    }

    /// Hashes per second if every small core finds work at every clock.
    pub fn nominal_hashrate(&self) -> f32 {
        let clocks: f32 = (0..self.count)
            .filter_map(|i| self.frequency(ChipIndex(i)))
            .map(|f| f.0 as f32)
            .sum();
        clocks * self.spec.geometry.small_cores() as f32
    }

    /// Nonces a chip should find each second at its present clock and ticket mask. 0 if either is
    /// not known, or if the chip does not report nonces.
    pub fn expected_nonce_rate(&self, chip: ChipIndex) -> f32 {
        let quiet = matches!(
            self.known(chip, Setting::NonceReporting),
            Known::Assumed(SettingValue::NonceReporting(false))
                | Known::Verified(SettingValue::NonceReporting(false))
        );
        let (Known::Assumed(SettingValue::TicketDifficulty(difficulty))
        | Known::Verified(SettingValue::TicketDifficulty(difficulty))) =
            self.known(chip, Setting::TicketMask)
        else {
            return 0.0;
        };
        let clock = self.frequency(chip).filter(|_| !quiet).unwrap_or_default();
        let hashes = clock.0 as f32 * self.spec.geometry.small_cores() as f32;
        hashes / (4_294_967_296.0 * difficulty as f32)
    }

    /// Leading zero bits the hash of a nonce has at least, going by what the chip says about it and
    /// by the ticket mask. Its difficulty is about `2^(bits - 32)`; hash the header to know better.
    pub fn reported_zero_bits(&self, nonce: &Nonce) -> u32 {
        32 + self.chain.ticket_mask.count_ones() + nonce.extra_zero_bits as u32
    }

    /// Which chip and core would find this nonce (as it is put in the header).
    pub fn origin_of(&self, nonce: u32) -> crate::spec::NonceOrigin {
        self.chip.decode_nonce(nonce.swap_bytes(), &self.chain_cx())
    }

    /// Which chip tries this nonce (as it is put in the header), at the present settings. `None` if
    /// it cannot be told, and for the nonces that are left out: the hash counting number makes the
    /// chips stop a little before their part of the nonces ends, and a chip that is slower than the
    /// fastest does not get as far.
    pub fn searched_by(&self, nonce: u32) -> Option<ChipIndex> {
        let origin = self.origin_of(nonce);
        let chip = ChipIndex(origin.chip?);
        origin.core?;
        if let Some(offset) = origin.offset {
            let clocks = 2 * self.chain.hash_counting as u64 * self.frequency(chip)?.0 as u64;
            if offset as u64 >= clocks / self.board.crystal.0.max(1) as u64 {
                return None;
            }
        }
        Some(chip)
    }

    /// How long the chips can work on one job, in microseconds, at their present settings.
    pub fn job_duration_us(&self) -> Option<u64> {
        let versions = match self.spec.rolling {
            Some(_) => {
                let mask = crate::spec::RollingRules::decode(self.chain.version_rolling);
                (1u32 << mask.count_ones().min(31)) / self.spec.geometry.small_cores_per_core as u32
            }
            None => 1,
        };
        let number = Some(self.chain.hash_counting).filter(|&number| number > 0);
        self.spec
            .sweep
            .job_micros(self.sweep_input(self.fastest()?), number, versions.max(1))
    }

    /// What went wrong on the line since the engine was built.
    pub fn counters(&self) -> LinkCounters {
        self.counters
    }

    // ----------------------------------------------------------------------------------------
    // Deciding
    // ----------------------------------------------------------------------------------------

    fn decide(&mut self, now: Instant) -> Decision {
        loop {
            if let Some(waiting) = self.outstanding {
                if now >= waiting.deadline {
                    self.action_failed(now);
                    continue;
                }
                if let Some(event) = self.next_event(now) {
                    return Decision::Event(event);
                }
                return Decision::Wait(waiting.deadline);
            }
            if self.phase == Phase::Down && self.reset != Some(Level::Low) {
                if now >= self.reset_retry {
                    return self.issue(now, Lane::Phase, Op::Reset(Level::Low), 0);
                }
                return match self.events.pop() {
                    Some(event) => Decision::Event(event),
                    None => Decision::Wait(self.reset_retry),
                };
            }
            if let Some(event) = self.next_event(now) {
                return Decision::Event(event);
            }
            if self.phase == Phase::Down {
                return Decision::Idle;
            }
            let mut wake = self.rx_wake(now);
            let lanes: &[Lane] = if self.link.is_some() {
                &[Lane::Link]
            } else if self.phase == Phase::Running {
                &[Lane::Jobs, Lane::Procedure, Lane::Reads]
            } else if self.bring_up_ramps() {
                &[Lane::Procedure, Lane::Reads]
            } else {
                &[Lane::Procedure]
            };
            let mut again = false;
            for &lane in lanes {
                let next = match lane {
                    Lane::Link => self.link_next(now),
                    Lane::Jobs => self.job_next(now),
                    Lane::Procedure => self.procedure_next(now),
                    Lane::Reads => self.read_next(now),
                    Lane::Phase => Next::Idle,
                };
                match next {
                    Next::Do(op, settle_us) => {
                        let blocked = match op {
                            Op::Read { register, .. } => self.due.blocked(now, register),
                            _ => None,
                        };
                        match blocked {
                            Some(until) => wake = wake.min(until),
                            None => return self.issue(now, lane, op, settle_us),
                        }
                    }
                    Next::Wait(until) => wake = wake.min(until),
                    Next::Again => {
                        again = true;
                        break;
                    }
                    Next::Idle => {}
                }
            }
            if again || !self.events.is_empty() {
                continue;
            }
            debug_assert!(wake > now, "waiting for the past");
            return if wake == Instant::MAX {
                Decision::Idle
            } else {
                Decision::Wait(wake.max(now.after(1)))
            };
        }
    }

    /// The next event, after looking at received bytes until there is one.
    fn next_event(&mut self, now: Instant) -> Option<Event> {
        loop {
            if let Some(event) = self.events.pop() {
                return Some(event);
            }
            if self.silent_reports > 0 {
                self.silent_reports -= 1;
                let silent = self.chips.iter().position(|chip| chip.is(REPORT_SILENT));
                if let Some(i) = silent {
                    self.chips[i].set(REPORT_SILENT, false);
                    return Some(Event::ChipSilent {
                        chip: ChipIndex(i as u16),
                        reason: SilentReason::NoAnswer,
                    });
                }
            }
            if !self.parse_one(now) {
                return None;
            }
        }
    }

    /// Hand out an action.
    fn issue(&mut self, now: Instant, lane: Lane, op: Op, settle_us: u32) -> Decision {
        let decision = match op {
            Op::Reset(level) => {
                self.reset = None;
                Decision::SetReset(level)
            }
            Op::Baud(baud) => Decision::SetBaud(baud),
            Op::Write {
                to,
                register,
                value,
            } => {
                self.forget_written(to, register, value);
                let to = self.destination(to);
                self.frame.write_register(to, register, value);
                Decision::Transmit
            }
            Op::Read { from, register } => {
                let from = self.destination(from);
                self.frame.read_register(from, register);
                Decision::Transmit
            }
            Op::ChainInactive => {
                self.frame.chain_inactive();
                Decision::Transmit
            }
            Op::SetAddress(chip) => {
                self.frame.set_address((chip * self.stride) as u8);
                Decision::Transmit
            }
            Op::Probe { filler, len } => {
                self.frame.read_register(Destination::All, address::CHIP_ID);
                self.frame.prepend(filler, len);
                Decision::Transmit
            }
            Op::Job => {
                self.load_job();
                Decision::Transmit
            }
        };
        let len = if matches!(decision, Decision::Transmit) {
            self.frame.len()
        } else {
            0
        };
        let wire_end = now.max(self.wire_free).after(wire_micros(len, self.baud));
        self.wire_free = wire_end;
        self.outstanding = Some(Outstanding {
            op,
            lane,
            settle_us,
            wire_end,
            deadline: wire_end.after(REPORT_TIMEOUT),
        });
        if let Op::Read { from, register } = op {
            let replies = self.range(from).len();
            let until = wire_end.after(patience(wire_micros(11 * replies, self.baud)));
            self.due.asked(now, register, replies as u16, until);
        }
        decision
    }

    fn destination(&self, chips: Chips) -> Destination {
        match chips {
            Chips::All => Destination::All,
            Chips::One(chip) => Destination::Chip((chip.0 * self.stride) as u8),
        }
    }

    // ----------------------------------------------------------------------------------------
    // Receiving
    // ----------------------------------------------------------------------------------------

    fn reply_length(&mut self, now: Instant) -> ReplyLength {
        if let ReplyMode::Switching(until) = self.reply_mode
            && now >= until
        {
            self.reply_mode = ReplyMode::Long;
        }
        match self.reply_mode {
            ReplyMode::Short => ReplyLength::Short,
            ReplyMode::Long => ReplyLength::Long,
            ReplyMode::Switching(_) => ReplyLength::Either {
                settled: now >= self.rx_settled(),
            },
        }
    }

    /// When a reply of 9 bytes can no longer be the start of one of 11.
    fn rx_settled(&self) -> Instant {
        let gap = wire_micros(4, self.baud);
        self.rx.last_byte.after(gap.saturating_add(2 * MS))
    }

    /// When received bytes must be looked at again although no more arrive.
    fn rx_wake(&self, now: Instant) -> Instant {
        match self.reply_mode {
            ReplyMode::Switching(until) if self.rx.len as usize >= SHORT_REPLY => {
                let settled = self.rx_settled();
                if settled > now {
                    settled
                } else {
                    until.max(now.after(1))
                }
            }
            _ => Instant::MAX,
        }
    }

    /// Look at one frame. `false` if there is no whole frame.
    fn parse_one(&mut self, now: Instant) -> bool {
        let length = self.reply_length(now);
        let (used, reply) = match parse(&self.rx.buf[..self.rx.len as usize], length) {
            Parsed::Incomplete => return false,
            Parsed::Frame { len, reply } => (len, Some(reply)),
            Parsed::Garbage { len, bad_checksum } => {
                let counters = &mut self.counters;
                counters.dropped_bytes = counters.dropped_bytes.saturating_add(len as u32);
                counters.bad_checksums = counters.bad_checksums.saturating_add(bad_checksum as u32);
                (len, None)
            }
        };
        self.rx.buf.copy_within(used..self.rx.len as usize, 0);
        self.rx.len -= used as u16;
        match reply {
            Some(Reply::Nonce(raw)) if self.phase == Phase::Running => {
                let nonce = self.nonce_event(raw);
                self.events.push(Event::Nonce(nonce));
            }
            Some(reply) => {
                let used = register_of(reply).is_some_and(|(chip, register, value)| {
                    self.on_register(now, chip, register, value)
                });
                if !used {
                    self.counters.unexpected_replies =
                        self.counters.unexpected_replies.saturating_add(1);
                }
            }
            None => {}
        }
        true
    }

    /// Give a register reply to whoever asked. `false` if nobody did.
    fn on_register(&mut self, now: Instant, chip: u8, register: u8, value: u32) -> bool {
        // Answers of a long chain may take longer than their bytes do. More of them are on their way
        // as long as they keep coming.
        let more = now.after(REPLY_TIMEOUT);
        self.due.received(register, more);
        if self.count_reply(now, register, value) {
            return true;
        }
        let index = (chip as u16 / self.stride) as usize;
        let known_chip = (chip as u16).is_multiple_of(self.stride) && index < self.count as usize;
        let i = known_chip.then_some(index);
        let mut used = false;
        if register == address::CHIP_ID
            && let Some(check) = &mut self.link
            && let Some(i) = i
        {
            check.heard(more);
            self.chips[i].set(ANSWERED, true);
            used = true;
        }
        if register == address::CHIP_ID
            && let Some(i) = i
            && self.work.present(more)
        {
            self.chips[i].set(ANSWERED, true);
            used = true;
        }
        let for_work = self.work.expects(i, register);
        let for_reads = self.reads.expects(i, register);
        let mut belief = Belief::Once;
        if for_reads
            && let Some(i) = i
            && let Some(compare) = self.surprises(i, register, value)
        {
            belief = self.reads.believes(value & compare);
        }
        let mut mismatch = false;
        if let Some(i) = i
            && (for_work || (for_reads && belief != Belief::AskAgain))
        {
            mismatch = self.learn(i, register, value, belief == Belief::Twice);
        }
        if for_work && let Some(i) = i {
            self.work_value(now, i);
            used = true;
        }
        if for_reads && belief == Belief::AskAgain {
            used = true;
        } else if for_reads {
            self.read_value(now, i, register, value, mismatch);
            used = true;
        }
        used
    }

    // ----------------------------------------------------------------------------------------
    // Known and wanted
    // ----------------------------------------------------------------------------------------

    fn range(&self, chips: Chips) -> core::ops::Range<usize> {
        match chips {
            Chips::All => 0..self.count as usize,
            Chips::One(chip) => chip.0 as usize..chip.0 as usize + 1,
        }
    }

    /// A write is about to be handed out: until it is known to have arrived, the setting could be
    /// anything. Every write passes here.
    fn forget_written(&mut self, to: Chips, register: u8, value: u32) {
        self.due.written(register);
        self.work.written(to, register);
        self.reads.written(to, register);
        if let Some((rule, _)) = self.spec.touched(register, value) {
            for i in self.range(to) {
                self.chips[i].set_state(rule.setting, State::Unknown);
            }
        }
        if self.spec.soft_reset == Some(register) {
            for rule in self
                .spec
                .settings
                .iter()
                .filter(|r| matches!(r.place, Place::Core(_)))
            {
                for i in self.range(to) {
                    self.chips[i].set_state(rule.setting, State::Unknown);
                }
            }
        }
    }

    /// A write has been sent. Every write passes here.
    fn record_write(&mut self, now: Instant, to: Chips, register: u8, value: u32) {
        let Some((rule, Some(value))) = self.spec.touched(register, value) else {
            return;
        };
        let setting = rule.setting;
        if let Some(rolling) = self.spec.rolling
            && register == rolling.register
            && self.reply_mode == ReplyMode::Short
        {
            self.reply_mode = ReplyMode::Switching(now.after(SWITCH_WINDOW));
        }
        if to == Chips::All {
            self.chain.set_all(setting, value);
        }
        for i in self.range(to) {
            if !self.chips[i].is(SILENT) && self.store(i, setting, value) {
                self.chips[i].set_state(setting, State::Assumed);
            }
        }
    }

    /// Whether this is another value than the last one written or reported. Returns the bits that
    /// belong to the setting.
    fn surprises(&self, i: usize, register: u8, value: u32) -> Option<u32> {
        let place = Place::Register(register);
        let rule = self.spec.settings.iter().find(|r| r.place == place)?;
        let same = (self.known_raw(i, rule.setting) ^ value) & rule.compare == 0;
        (!same).then_some(rule.compare)
    }

    /// A chip said what a register holds; `twice` if it did so before. Returns whether that
    /// contradicts what was known.
    ///
    /// The value of before is confirmed by one answer. Another one that came only once leaves the
    /// setting unknown: damage can go unseen by the checksum, and a ramp that begins at the wrong
    /// clock makes a chip jump. A clock is kept, and believed when it comes again.
    fn learn(&mut self, i: usize, register: u8, value: u32, twice: bool) -> bool {
        let Some(rule) = self
            .spec
            .settings
            .iter()
            .find(|r| r.place == Place::Register(register))
        else {
            return false;
        };
        let setting = rule.setting;
        let before = self.chips[i].state(setting);
        let expected = self.known_raw(i, setting);
        let same = (expected ^ value) & rule.compare == 0;
        if before != State::Unknown && same {
            // Keep the value as written: the bits that differ are not part of the setting.
            self.chips[i].set_state(setting, State::Verified);
            return false;
        }
        let believed = twice || same;
        let stored =
            (believed || setting == Setting::HashFrequency) && self.store(i, setting, value);
        let state = if believed && stored {
            State::Verified
        } else {
            State::Unknown
        };
        self.chips[i].set_state(setting, state);
        let mismatch = before != State::Unknown;
        if mismatch {
            warning!("chip {} holds another value than it was given", i);
            self.events.push(Event::Mismatch {
                chip: ChipIndex(i as u16),
                setting,
                expected,
                reported: value,
            });
        }
        mismatch
    }

    /// Whether the value could be stored exactly.
    fn store(&mut self, i: usize, setting: Setting, value: u32) -> bool {
        let chip = &mut self.chips[i];
        match setting {
            Setting::HashFrequency => chip.pll = value,
            Setting::IoDrive => chip.io_drive = value,
            Setting::ClockDelay => chip.clock_delay = value as u8,
            Setting::NonceReporting => {
                return match self.spec.value_of(setting, value, self.board.crystal) {
                    SettingValue::NonceReporting(on) => {
                        chip.set(REPORTING, on);
                        true
                    }
                    _ => false,
                };
            }
            Setting::TicketMask | Setting::VersionMask | Setting::HashCountingNumber => {
                return self.chain.set_one(i, setting, value);
            }
        }
        true
    }

    fn known_raw(&self, i: usize, setting: Setting) -> u32 {
        let chip = &self.chips[i];
        match setting {
            Setting::HashFrequency => chip.pll,
            Setting::IoDrive => chip.io_drive,
            Setting::ClockDelay => chip.clock_delay as u32,
            Setting::NonceReporting => self.gate_value(chip.is(REPORTING)),
            Setting::TicketMask | Setting::VersionMask | Setting::HashCountingNumber => {
                self.chain.get(i, setting)
            }
        }
    }

    fn gate_value(&self, on: bool) -> u32 {
        let gate = self.spec.report_gate;
        gate.map_or(0, |gate| if on { gate.open } else { gate.closed })
    }

    /// The register value wanted from a chip. The hash counting number is not among them, because
    /// it depends on how far a ramp is.
    fn wanted_raw(&self, i: usize, setting: Setting) -> Option<u32> {
        self.spec.rule(setting)?;
        let chip = &self.chips[i];
        Some(match setting {
            Setting::HashFrequency if chip.want_pll != 0 => chip.want_pll,
            Setting::HashFrequency => self.defaults.pll,
            Setting::NonceReporting => {
                self.gate_value(chip.want_reporting().unwrap_or(self.defaults.reporting))
            }
            Setting::ClockDelay => chip.want_clock_delay().unwrap_or(self.board.clock_delay) as u32,
            Setting::IoDrive if chip.want_io_drive != 0 => chip.want_io_drive,
            Setting::IoDrive => {
                let per_domain = (self.board.chips / self.board.domains) as usize;
                let end = (i + 1).is_multiple_of(per_domain);
                let drive = self.board.io_drive;
                drive.domain_end.filter(|_| end).unwrap_or(drive.normal)
            }
            Setting::TicketMask => self.defaults.ticket_mask,
            Setting::VersionMask => self.spec.rolling?.encode(self.defaults.version_mask),
            Setting::HashCountingNumber => return None,
        })
    }

    /// The hash counting number for the wanted frequencies of the chips in use.
    fn wanted_hash_counting(&self) -> Option<u32> {
        let fastest = (0..self.count as usize)
            .filter(|&i| !self.chips[i].is(SILENT))
            .filter_map(|i| self.wanted_raw(i, Setting::HashFrequency))
            .filter_map(|code| self.spec.pll.frequency(code, self.board.crystal))
            .max()?;
        self.hash_counting_for(fastest)
    }

    fn hash_counting_for(&self, fastest: Hertz) -> Option<u32> {
        self.spec
            .sweep
            .hash_counting_number(self.sweep_input(fastest), self.defaults.hash_counting)
    }

    fn sweep_input(&self, fastest: Hertz) -> SweepInput {
        SweepInput {
            fastest,
            crystal: self.board.crystal,
            chips: self.count,
            stride: self.stride,
        }
    }

    /// The fastest clock among the chips whose clock is known.
    fn fastest(&self) -> Option<Hertz> {
        (0..self.count)
            .filter_map(|i| self.frequency(ChipIndex(i)))
            .max()
    }

    fn is_up_to_date(&self, i: usize, rule: &SettingRule, want: u32) -> bool {
        self.chips[i].state(rule.setting) != State::Unknown
            && (self.known_raw(i, rule.setting) ^ want) & rule.compare == 0
    }

    /// The next write that brings chips closer to what is wanted. One for all chips only if that
    /// changes no chip that should stay as it is.
    fn bring_to(&self, rule: &SettingRule, want: impl Fn(usize) -> Option<u32>) -> Option<Op> {
        let common = want(0)?;
        let mut uniform = true;
        let mut stale = 0;
        let mut first = 0;
        for i in 0..self.count as usize {
            let value = want(i)?;
            uniform &= value == common;
            if !self.chips[i].is(SILENT) && !self.is_up_to_date(i, rule, value) {
                if stale == 0 {
                    first = i;
                }
                stale += 1;
            }
        }
        if stale == 0 {
            return None;
        }
        // What belongs to the chain always goes to all: a chip with another value is an exception that
        // there may be no room to remember.
        let to = if uniform && (stale > 1 || rule.scope == Scope::Chain) {
            Chips::All
        } else {
            Chips::One(ChipIndex(first as u16))
        };
        let value = want(first)?;
        Some(match rule.place {
            Place::Register(register) => Op::Write {
                to,
                register,
                value,
            },
            Place::Core(register) => Op::Write {
                to,
                register: address::CORE_CONTROL,
                value: CoreControl::write_all(register, value as u8).into_bits(),
            },
        })
    }

    /// How many chips want something that cannot be applied now.
    fn pending(&self) -> Pending {
        let mut pending = Pending::default();
        for i in 0..self.count as usize {
            if self.chips[i].is(SILENT) {
                continue;
            }
            let lacks = |effect| {
                self.spec
                    .settings
                    .iter()
                    .filter(|rule| rule.effect == effect)
                    .any(|rule| {
                        self.wanted_raw(i, rule.setting)
                            .is_some_and(|want| !self.is_up_to_date(i, rule, want))
                    })
            };
            pending.need_restart += lacks(Effect::CoreRestart) as u16;
            pending.need_bring_up += lacks(Effect::BringUp) as u16;
        }
        pending
    }

    // ----------------------------------------------------------------------------------------
    // Helpers
    // ----------------------------------------------------------------------------------------

    fn need(&self, setting: Setting) -> Result<&'static SettingRule, Error> {
        self.spec.rule(setting).ok_or(Error::Unsupported)
    }

    fn need_running(&self) -> Result<(), Error> {
        if self.phase == Phase::Running {
            Ok(())
        } else {
            Err(Error::WrongPhase)
        }
    }

    fn index(&self, chip: ChipIndex) -> Result<usize, Error> {
        if chip.0 < self.count {
            Ok(chip.0 as usize)
        } else {
            Err(Error::NoSuchChip)
        }
    }

    fn active(&self, chip: ChipIndex) -> Result<usize, Error> {
        let i = self.index(chip)?;
        if self.chips[i].is(SILENT) {
            Err(Error::ChipSilent)
        } else {
            Ok(i)
        }
    }

    fn solve_within_limits(&self, frequency: Hertz) -> Result<u32, Error> {
        let limits = self.board.frequency;
        if frequency < limits.0 || frequency > limits.1 {
            return Err(Error::OutOfRange);
        }
        self.spec
            .pll
            .solve(frequency, (Hertz(1), limits.1), self.board.crystal)
            .ok_or(Error::OutOfRange)
    }

    /// A frequency the board can run at, however slow.
    fn is_safe_code(&self, code: u32) -> bool {
        self.spec
            .pll
            .frequency(PllCode::from_bits(code).into_bits(), self.board.crystal)
            .is_some_and(|f| f <= self.board.frequency.1)
    }

    fn forget_chips(&mut self) {
        for chip in &mut self.chips {
            chip.forget();
        }
        self.chain = ChainValues::NEW;
        self.silent_reports = 0;
    }

    /// Leave a chip out. Loses the link if it was the last one.
    fn silence(&mut self, i: usize, reason: SilentReason) {
        self.chips[i].forget();
        self.chips[i].set(SILENT, true);
        warning!("chip {} is left out", i);
        self.events.push(Event::ChipSilent {
            chip: ChipIndex(i as u16),
            reason,
        });
        if self.chips[..self.count as usize]
            .iter()
            .all(|chip| chip.is(SILENT))
        {
            self.lose_link();
        }
    }

    fn lose_link(&mut self) {
        self.go_down();
        self.events.push(Event::LinkLost);
    }

    fn fail_bring_up(&mut self, error: BringUpError) {
        warning!("bring-up failed: {:?}", error);
        self.go_down();
        self.events.push(Event::BringUpFailed(error));
    }

    fn go_down(&mut self) {
        self.phase = Phase::Down;
        self.reset = None;
        self.reset_retry = Instant::from_micros(0);
        self.outstanding = None;
        self.link = None;
        self.due = DueReplies::NONE;
        self.work = Procedure::IDLE;
        self.rx.len = 0;
        self.reply_mode = ReplyMode::Short;
        self.forget_chips();
        self.jobs.clear();
        if self.reads.stop() {
            self.events.push(Event::ReadFailed);
        }
    }

    fn chain_cx(&self) -> ChainCx {
        ChainCx {
            chips: self.count,
            stride: self.stride,
        }
    }
}

/// Whether a chip can roll exactly these version bits. Chips that roll nothing take any mask.
fn version_mask_ok(spec: &ChipSpec, mask: u32) -> bool {
    spec.rolling.is_none_or(|rolling| {
        mask & !rolling.mask == 0
            && mask.count_ones() >= spec.geometry.small_cores_per_core.trailing_zeros()
    })
}
