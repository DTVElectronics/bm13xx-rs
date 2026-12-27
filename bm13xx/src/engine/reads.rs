//! The read lane: single registers, verification, telemetry, cores, I2C.
//!
//! It has a cursor and waits of its own, so a slow measurement holds up neither jobs nor a ramp.

use super::procedure::{matches_chip, overlap};
use super::*;
use crate::registers::{ClockMonitor, CoreValueV2, core_register};
use crate::telemetry::{
    CoreAccess, CoreProbe, I2cMaster, Measurement, Program, ProgramStep, Reading, Samples,
};

/// How long the first core may take to answer, and the pause allowed between two answers.
const CORE_FIRST: u32 = 50 * MS;
const CORE_GAP: u32 = 30 * MS;
/// How long cores measure.
const CORE_MEASURE: u32 = 10 * MS;
/// Wait before a register that is not ready is read again.
const NOT_READY: u32 = 5 * MS;

/// An I2C transfer of one byte.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct I2cTransfer {
    /// 7-bit address of the device.
    pub device: u8,
    /// Register in the device.
    pub register: u8,
    /// The byte to write, `None` to read.
    pub write: Option<u8>,
}

#[derive(Clone, Copy)]
enum Task {
    Idle,
    Register {
        from: Chips,
        register: u8,
    },
    Verify {
        chip: u16,
        rule: u8,
        mismatches: u16,
    },
    /// One register whose value is the reading.
    Single {
        chip: ChipIndex,
        measurement: Measurement,
        domain: u8,
    },
    Program {
        chip: ChipIndex,
        program: &'static Program,
        at: ProgramCursor,
        samples: Samples,
    },
    Cores {
        chip: ChipIndex,
        probe: CoreProbe,
        core: Option<u16>,
        access: CoreAccess,
        stage: CoreStage,
    },
    I2c {
        chip: ChipIndex,
        master: I2cMaster,
        transfer: I2cTransfer,
        stage: I2cStage,
    },
    #[cfg(feature = "raw")]
    Write {
        to: Chips,
        register: u8,
        value: u32,
    },
}

/// Where a [`Program`] is.
#[derive(Clone, Copy, Default)]
struct ProgramCursor {
    step: u8,
    round: u8,
    inner: u8,
}

impl ProgramCursor {
    /// The present step, none at the end.
    fn step(&self, program: &Program) -> Option<ProgramStep> {
        match program.steps.get(self.step as usize)? {
            ProgramStep::Repeat { steps, .. } => steps.get(self.inner as usize).copied(),
            step => Some(*step),
        }
    }

    fn advance(&mut self, program: &Program) {
        if let Some(ProgramStep::Repeat { times, steps }) = program.steps.get(self.step as usize) {
            self.inner += 1;
            if (self.inner as usize) < steps.len() {
                return;
            }
            self.inner = 0;
            self.round += 1;
            if self.round < *times {
                return;
            }
        }
        *self = Self {
            step: self.step + 1,
            ..Self::default()
        };
    }
}

/// Stages in their order. `Ask` lasts until no more cores answer.
#[derive(Clone, Copy, PartialEq, Eq)]
enum CoreStage {
    ReadGate,
    OpenGate,
    Arm,
    Ask,
    Disarm,
    CloseGate,
    End,
}

impl CoreStage {
    const fn next(self) -> Self {
        match self {
            Self::ReadGate => Self::OpenGate,
            Self::OpenGate => Self::Arm,
            Self::Arm => Self::Ask,
            Self::Ask => Self::Disarm,
            Self::Disarm => Self::CloseGate,
            Self::CloseGate | Self::End => Self::End,
        }
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum I2cStage {
    ReadPins,
    SetPins,
    SelectMux,
    Command,
    Result,
    End,
}

impl I2cStage {
    const fn next(self) -> Self {
        match self {
            Self::ReadPins => Self::SetPins,
            Self::SetPins => Self::SelectMux,
            Self::SelectMux => Self::Command,
            Self::Command => Self::Result,
            Self::Result | Self::End => Self::End,
        }
    }
}

#[derive(Clone, Copy)]
struct Expect {
    from: Chips,
    register: u8,
    until: Instant,
    /// The register was written after it was asked for.
    stale: bool,
}

pub(super) struct ReadLane {
    task: Task,
    hold_until: Instant,
    expect: Option<Expect>,
    tries: u8,
    answers: u16,
    /// A register value to be put back or built upon.
    kept: u32,
    /// The last value nobody expected, which is asked for a second time.
    doubt: u32,
    /// How many of them came in a row, see [`DOUBTS`].
    doubts: u8,
}

/// What to make of a value nobody expected.
#[derive(Clone, Copy, PartialEq, Eq)]
pub(super) enum Belief {
    /// The question is asked again.
    AskAgain,
    /// It is passed on, but came only once.
    Once,
    /// It came twice.
    Twice,
}

/// What a task needs next.
enum Need {
    Write {
        to: Chips,
        register: u8,
        value: u32,
        settle_us: u32,
    },
    Read {
        from: Chips,
        register: u8,
    },
    /// Go on, something changed.
    Again,
    Finished,
}

impl ReadLane {
    pub const IDLE: Self = Self {
        task: Task::Idle,
        hold_until: Instant::from_micros(0),
        expect: None,
        tries: 0,
        answers: 0,
        kept: 0,
        doubt: 0,
        doubts: 0,
    };

    pub fn expects(&self, chip: Option<usize>, register: u8) -> bool {
        self.expect.is_some_and(|expect| {
            !expect.stale && expect.register == register && matches_chip(expect.from, chip)
        })
    }

    pub fn written(&mut self, to: Chips, register: u8) {
        if let Some(expect) = &mut self.expect
            && expect.register == register
            && overlap(expect.from, to)
        {
            expect.stale = true;
        }
    }

    pub fn ask_again(&mut self) {
        self.expect = None;
    }

    /// Whether to believe a value that contradicts what is known. The checksum of a reply has only
    /// five bits, so one chip has to say it twice. Otherwise the question is asked again.
    pub fn believes(&mut self, value: u32) -> Belief {
        let to_all = matches!(
            self.task,
            Task::Register {
                from: Chips::All,
                ..
            }
        );
        if to_all {
            return Belief::Once;
        }
        if self.doubts > 0 && self.doubt == value {
            self.doubts = 0;
            return Belief::Twice;
        }
        self.doubt = value;
        self.doubts += 1;
        if self.doubts >= DOUBTS {
            self.doubts = 0;
            self.tries = TRIES;
        }
        self.expect = None;
        Belief::AskAgain
    }

    /// Drop everything. Returns whether something was going on.
    pub fn stop(&mut self) -> bool {
        let busy = !matches!(self.task, Task::Idle);
        *self = Self::IDLE;
        busy
    }
}

impl<const N: usize> Engine<N> {
    // ----------------------------------------------------------------------------------------
    // Commands
    // ----------------------------------------------------------------------------------------

    fn start_read(&mut self, task: Task) -> Result<(), Error> {
        if self.phase != Phase::Running && !self.bring_up_ramps() {
            return Err(Error::WrongPhase);
        }
        if !matches!(self.reads.task, Task::Idle) {
            return Err(Error::Busy);
        }
        self.reads = ReadLane {
            task,
            ..ReadLane::IDLE
        };
        Ok(())
    }

    /// Whether [`read_register`](Self::read_register) and its like can be called.
    pub fn read_lane_free(&self) -> bool {
        matches!(self.reads.task, Task::Idle)
            && (self.phase == Phase::Running || self.bring_up_ramps())
    }

    /// Read a register. One [`Event::Register`] for each answer, then [`Event::ReadDone`] or
    /// [`Event::ReadFailed`].
    pub fn read_register(&mut self, from: Chips, register: u8) -> Result<(), Error> {
        if let Chips::One(chip) = from {
            self.active(chip)?;
        }
        self.start_read(Task::Register { from, register })
    }

    /// Read back every setting that can be read and compare it with what is known. Changes
    /// nothing; differences come as [`Event::Mismatch`], and the next [`apply`](Self::apply) puts
    /// them right. A chip that does not answer is left out from then on. Ends with
    /// [`Event::VerifyDone`].
    pub fn verify(&mut self) -> Result<(), Error> {
        self.start_read(Task::Verify {
            chip: 0,
            rule: 0,
            mismatches: 0,
        })
    }

    /// Measure something on one chip. Answers with [`Event::Reading`], then [`Event::ReadDone`] or
    /// [`Event::ReadFailed`]. Some measurements take seconds; jobs and ramps go on meanwhile.
    pub fn read_telemetry(
        &mut self,
        chip: ChipIndex,
        measurement: Measurement,
    ) -> Result<(), Error> {
        self.active(chip)?;
        let telemetry = &self.spec.telemetry;
        let single = match measurement {
            Measurement::PllLock => true,
            Measurement::HashCounter => telemetry.hash_counter.is_some(),
            Measurement::DomainCounters => !telemetry.domain_counters.is_empty(),
            Measurement::HashClock => telemetry.clock_monitor.is_some(),
            Measurement::DieTemperature | Measurement::SupplyVoltage(_) => false,
        };
        let task = if single {
            Task::Single {
                chip,
                measurement,
                domain: 0,
            }
        } else {
            let program = telemetry.program(measurement).ok_or(Error::Unsupported)?;
            Task::Program {
                chip,
                program,
                at: ProgramCursor::default(),
                samples: Samples::default(),
            }
        };
        self.start_read(task)
    }

    /// Ask the cores of a chip, or one of them. One [`Event::Core`] for each answer, then
    /// [`Event::ReadDone`] or [`Event::ReadFailed`].
    ///
    /// With `None` all cores answer at once, and not every answer gets out of the chip: of the 128
    /// cores of a hashing BM1370 between 71 and 82 were heard, other ones each time. A single core
    /// was always heard.
    pub fn read_cores(
        &mut self,
        chip: ChipIndex,
        core: Option<u16>,
        probe: CoreProbe,
    ) -> Result<(), Error> {
        self.active(chip)?;
        let access = self.spec.telemetry.cores.ok_or(Error::Unsupported)?;
        if core.is_some_and(|core| core >= self.spec.geometry.cores)
            || matches!(
                probe,
                CoreProbe::ProcessMonitor(4..) | CoreProbe::Register(32..)
            )
        {
            return Err(Error::OutOfRange);
        }
        let stage = CoreStage::ReadGate;
        self.start_read(Task::Cores {
            chip,
            probe,
            core,
            access,
            stage,
        })
    }

    /// Crystal periods during which the cores count their clock and their process monitors, at the
    /// board's baud rate. `None` if the cores of this chip cannot be read.
    pub fn core_count_periods(&self) -> Option<u8> {
        let window = self.spec.telemetry.cores?.window;
        // At the baud rate after a reset the register is left as it is, with these bits 0.
        let board = &self.board;
        let writes = Some(board).filter(|board| board.baud != board.reset_baud);
        let writes = writes.and_then(|board| self.spec.uart.writes(board.baud, board.crystal));
        let fast_uart = writes.and_then(|writes| {
            let mut all = writes.as_slice().iter();
            all.rfind(|&&(register, ..)| register == address::FAST_UART)
                .map(|&(_, value, _)| value)
        });
        Some(window.periods(fast_uart.unwrap_or(0)))
    }

    /// The clock of a core, from the value that [`CoreProbe::HashClock`] gave.
    pub fn core_clock(&self, value: u16) -> Option<Hertz> {
        let periods = self.core_count_periods()?.max(1) as u64;
        let clock = self.board.crystal.0 as u64 * (value >> 8) as u64 / periods;
        Some(Hertz::from_u64(clock))
    }

    /// Transfer a byte over the chip's I2C master. Answers with [`Event::I2c`], then
    /// [`Event::ReadDone`] or [`Event::ReadFailed`].
    pub fn i2c_transfer(&mut self, chip: ChipIndex, transfer: I2cTransfer) -> Result<(), Error> {
        self.active(chip)?;
        let master = self.spec.telemetry.i2c.ok_or(Error::Unsupported)?;
        if transfer.device > 0x7f {
            return Err(Error::OutOfRange);
        }
        self.start_read(Task::I2c {
            chip,
            master,
            transfer,
            stage: I2cStage::ReadPins,
        })
    }

    /// Write a register behind the engine's back. If it holds a setting, that setting is unknown
    /// afterwards, and the next [`apply`](Self::apply) writes it again.
    #[cfg(feature = "raw")]
    pub fn write_register(&mut self, to: Chips, register: u8, value: u32) -> Result<(), Error> {
        if let Chips::One(chip) = to {
            self.active(chip)?;
        }
        self.start_read(Task::Write {
            to,
            register,
            value,
        })
    }

    /// Write a register of one core, or of all cores, behind the engine's back.
    #[cfg(feature = "raw")]
    pub fn write_core_register(
        &mut self,
        to: Chips,
        core: Option<u16>,
        register: u8,
        value: u8,
    ) -> Result<(), Error> {
        if core.is_some_and(|core| core >= self.spec.geometry.cores) || register >= 32 {
            return Err(Error::OutOfRange);
        }
        let control = CoreControl::write_all(register, value)
            .with_all_cores(core.is_none())
            .with_core(core.unwrap_or(0));
        self.write_register(to, address::CORE_CONTROL, control.into_bits())
    }

    // ----------------------------------------------------------------------------------------
    // Running a task
    // ----------------------------------------------------------------------------------------

    pub(super) fn read_next(&mut self, now: Instant) -> Next {
        if matches!(self.reads.task, Task::Idle) {
            return Next::Idle;
        }
        if let Some(expect) = self.reads.expect {
            if now < expect.until {
                return Next::Wait(expect.until);
            }
            self.reads.expect = None;
            self.no_more_answers(expect);
            return Next::Again;
        }
        if now < self.reads.hold_until {
            return Next::Wait(self.reads.hold_until);
        }
        // A chip may fall silent while a task on it waits.
        if self
            .task_chip()
            .is_some_and(|chip| self.chips[chip.0 as usize].is(SILENT))
        {
            return self.finish_read(false);
        }
        match self.need_next() {
            Need::Write {
                to,
                register,
                value,
                settle_us,
            } => Next::Do(
                Op::Write {
                    to,
                    register,
                    value,
                },
                settle_us,
            ),
            Need::Read { from, register } => Next::Do(Op::Read { from, register }, 0),
            Need::Again => Next::Again,
            Need::Finished => self.finish_read(true),
        }
    }

    fn task_chip(&self) -> Option<ChipIndex> {
        match self.reads.task {
            Task::Idle | Task::Verify { .. } => None,
            Task::Register { from: chips, .. } => match chips {
                Chips::One(chip) => Some(chip),
                Chips::All => None,
            },
            #[cfg(feature = "raw")]
            Task::Write { .. } => None,
            Task::Single { chip, .. }
            | Task::Program { chip, .. }
            | Task::Cores { chip, .. }
            | Task::I2c { chip, .. } => Some(chip),
        }
    }

    fn finish_read(&mut self, good: bool) -> Next {
        let answers = self.reads.answers;
        let event = match self.reads.task {
            Task::Verify { mismatches, .. } => Event::VerifyDone { mismatches },
            #[cfg(feature = "raw")]
            Task::Write { .. } => Event::ReadDone { answers },
            _ if good && answers > 0 && self.reads.tries < TRIES => Event::ReadDone { answers },
            _ => Event::ReadFailed,
        };
        self.reads = ReadLane::IDLE;
        self.events.push(event);
        Next::Again
    }

    /// The next access the task needs. Changes nothing but which chip a verification is at.
    fn need_next(&mut self) -> Need {
        match self.reads.task {
            Task::Idle => Need::Finished,
            Task::Register { from, register } => {
                if self.reads.answers > 0 || self.reads.tries >= TRIES {
                    Need::Finished
                } else {
                    Need::Read { from, register }
                }
            }
            Task::Verify {
                chip,
                rule,
                mismatches,
            } => self.verify_next(chip, rule, mismatches),
            Task::Single {
                chip,
                measurement,
                domain,
            } => match self.single_register(measurement, domain) {
                Some(register) if self.reads.tries < TRIES => Need::Read {
                    from: Chips::One(chip),
                    register,
                },
                _ => Need::Finished,
            },
            Task::Program {
                chip,
                program,
                at,
                samples,
            } => self.program_next(chip, program, at, samples),
            Task::Cores {
                chip,
                probe,
                core,
                access,
                stage,
            } => self.cores_next(chip, probe, core, access, stage),
            Task::I2c {
                chip,
                master,
                transfer,
                stage,
            } => self.i2c_next(chip, master, transfer, stage),
            #[cfg(feature = "raw")]
            Task::Write {
                to,
                register,
                value,
            } => {
                if self.reads.answers > 0 {
                    Need::Finished
                } else {
                    Need::Write {
                        to,
                        register,
                        value,
                        settle_us: 0,
                    }
                }
            }
        }
    }

    /// An access of this lane has been sent.
    pub(super) fn read_sent(&mut self, end: Instant, op: Op, settle_us: u32) {
        match op {
            Op::Read { from, register } => {
                let answers = self.range(from).len();
                let patience = patience(wire_micros(11 * answers, self.baud));
                self.reads.expect = Some(Expect {
                    from,
                    register,
                    until: end.after(patience),
                    stale: false,
                });
            }
            Op::Write { .. } => {
                self.reads.hold_until = end.after(settle_us);
                self.write_done(end);
            }
            _ => {}
        }
    }

    fn write_done(&mut self, end: Instant) {
        let reads = &mut self.reads;
        match &mut reads.task {
            Task::Program { program, at, .. } => at.advance(program),
            Task::Cores {
                chip,
                stage: CoreStage::Ask,
                ..
            } => {
                reads.expect = Some(Expect {
                    from: Chips::One(*chip),
                    register: address::CORE_VALUE,
                    until: end.after(CORE_FIRST),
                    stale: false,
                });
            }
            Task::Cores { stage, .. } => *stage = stage.next(),
            Task::I2c { stage, .. } => *stage = stage.next(),
            #[cfg(feature = "raw")]
            Task::Write {
                to,
                register,
                value,
            } => {
                let (to, register, value) = (*to, *register, *value);
                reads.answers = 1;
                // Not a value the engine chose.
                self.forget_written(to, register, value);
            }
            Task::Idle | Task::Register { .. } | Task::Verify { .. } | Task::Single { .. } => {}
        }
    }

    /// The time for answers is over.
    fn no_more_answers(&mut self, expect: Expect) {
        match &mut self.reads.task {
            Task::Cores {
                stage: stage @ CoreStage::Ask,
                ..
            } => *stage = stage.next(),
            Task::Register {
                from: Chips::All, ..
            } if self.reads.answers > 0 => {}
            _ if expect.stale => {}
            _ => self.reads.tries += 1,
        }
    }

    /// An answer to what this lane asked. `i` is `None` if the address belongs to no chip.
    pub(super) fn read_value(
        &mut self,
        now: Instant,
        i: Option<usize>,
        register: u8,
        value: u32,
        mismatch: bool,
    ) {
        let reads = &mut self.reads;
        let cores_answer = matches!(
            reads.task,
            Task::Cores {
                stage: CoreStage::Ask,
                ..
            }
        );
        let all = matches!(
            reads.task,
            Task::Register {
                from: Chips::All,
                ..
            }
        );
        if !cores_answer && !all {
            reads.expect = None;
        }
        if all && let Some(expect) = &mut reads.expect {
            expect.until = expect.until.max(now.after(REPLY_TIMEOUT));
        }
        match &mut reads.task {
            Task::Idle => {}
            #[cfg(feature = "raw")]
            Task::Write { .. } => {}
            Task::Register { .. } => {
                reads.answers += 1;
                if reads.answers >= self.count {
                    reads.expect = None;
                }
                let chip = i.map(|i| ChipIndex(i as u16));
                self.events.push(Event::Register {
                    chip,
                    register,
                    value,
                });
            }
            Task::Verify {
                chip, mismatches, ..
            } => {
                *mismatches += mismatch as u16;
                *chip += 1;
                reads.tries = 0;
            }
            Task::Single {
                chip,
                measurement,
                domain,
            } => {
                let reading = match measurement {
                    Measurement::PllLock => Reading::PllLock(PllCode::from_bits(value).locked()),
                    Measurement::HashCounter => Reading::HashCounter(value),
                    Measurement::HashClock => {
                        let monitor = ClockMonitor::from_bits(value);
                        if !monitor.ready() {
                            reads.tries += 1;
                            reads.hold_until = now.after(NOT_READY);
                            return;
                        }
                        let hz = self.board.crystal.0 as u64 * monitor.count() as u64 / 256;
                        Reading::HashClock(Hertz::from_u64(hz))
                    }
                    _ => Reading::DomainCounter {
                        domain: *domain,
                        count: value,
                    },
                };
                let chip = *chip;
                *domain += 1;
                reads.answers += 1;
                reads.tries = 0;
                self.events.push(Event::Reading { chip, reading });
            }
            Task::Program {
                program,
                at,
                samples,
                ..
            } => {
                let Some(ProgramStep::Sample {
                    shift,
                    bits,
                    ready,
                    group,
                    skip_first,
                    ..
                }) = at.step(program)
                else {
                    return;
                };
                if value & ready != ready {
                    reads.tries += 1;
                    reads.hold_until = now.after(NOT_READY);
                    return;
                }
                if !(skip_first && at.round == 0) {
                    samples.add(group, (value >> shift) & (u32::MAX >> (32 - bits as u32)));
                }
                reads.tries = 0;
                at.advance(program);
            }
            Task::Cores { chip, stage, .. } => {
                if *stage == CoreStage::Ask {
                    if let Some(expect) = &mut reads.expect {
                        expect.until = now.after(CORE_GAP);
                    }
                    reads.answers += 1;
                    let answer = CoreValueV2::from_bits(value);
                    self.events.push(Event::Core {
                        chip: *chip,
                        core: answer.core(),
                        value: answer.value(),
                    });
                } else {
                    reads.kept = value;
                    *stage = stage.next();
                }
            }
            Task::I2c { chip, stage, .. } => {
                if *stage == I2cStage::Result {
                    const BUSY: u32 = 1 << 31;
                    if value & BUSY != 0 {
                        reads.tries += 1;
                        reads.hold_until = now.after(NOT_READY);
                        return;
                    }
                    reads.answers += 1;
                    self.events.push(Event::I2c {
                        chip: *chip,
                        value: value as u8,
                    });
                } else {
                    reads.kept = value;
                }
                reads.tries = 0;
                *stage = stage.next();
            }
        }
    }

    fn verify_next(&mut self, chip: u16, rule: u8, mismatches: u16) -> Need {
        let Some(setting) = self.spec.settings.get(rule as usize) else {
            return Need::Finished;
        };
        let Place::Register(register) = setting.place else {
            self.reads.task = Task::Verify {
                chip: 0,
                rule: rule + 1,
                mismatches,
            };
            return Need::Again;
        };
        if chip >= self.count {
            self.reads.task = Task::Verify {
                chip: 0,
                rule: rule + 1,
                mismatches,
            };
            return Need::Again;
        }
        if self.chips[chip as usize].is(SILENT) {
            self.reads.task = Task::Verify {
                chip: chip + 1,
                rule,
                mismatches,
            };
            return Need::Again;
        }
        if self.reads.tries >= TRIES {
            self.reads.tries = 0;
            self.silence(chip as usize, SilentReason::NoAnswer);
            return Need::Again;
        }
        Need::Read {
            from: Chips::One(ChipIndex(chip)),
            register,
        }
    }

    /// The register that answers a measurement with one read.
    fn single_register(&self, measurement: Measurement, domain: u8) -> Option<u8> {
        let telemetry = &self.spec.telemetry;
        let only = |register: Option<u8>| register.filter(|_| domain == 0);
        match measurement {
            Measurement::PllLock => only(Some(self.spec.pll.register)),
            Measurement::HashCounter => only(telemetry.hash_counter),
            Measurement::HashClock => only(telemetry.clock_monitor),
            Measurement::DomainCounters => telemetry.domain_counters.get(domain as usize).copied(),
            Measurement::DieTemperature | Measurement::SupplyVoltage(_) => None,
        }
    }

    fn program_next(
        &mut self,
        chip: ChipIndex,
        program: &'static Program,
        at: ProgramCursor,
        samples: Samples,
    ) -> Need {
        if self.reads.tries >= TRIES {
            return Need::Finished;
        }
        match at.step(program) {
            Some(ProgramStep::Write {
                register,
                value,
                settle_us,
            }) => Need::Write {
                to: Chips::One(chip),
                register,
                value,
                settle_us,
            },
            Some(ProgramStep::Sample { register, .. }) => Need::Read {
                from: Chips::One(chip),
                register,
            },
            // Not allowed inside another one; skipped.
            Some(ProgramStep::Repeat { .. }) => {
                let mut at = at;
                at.advance(program);
                self.reads.task = Task::Program {
                    chip,
                    program,
                    at,
                    samples,
                };
                Need::Again
            }
            None => {
                if let Some(reading) = (program.convert)(&samples) {
                    self.reads.answers = 1;
                    self.events.push(Event::Reading { chip, reading });
                }
                Need::Finished
            }
        }
    }

    fn cores_next(
        &mut self,
        chip: ChipIndex,
        probe: CoreProbe,
        core: Option<u16>,
        access: CoreAccess,
        stage: CoreStage,
    ) -> Need {
        let to = Chips::One(chip);
        let write_core = |register, value, settle_us| Need::Write {
            to,
            register: address::CORE_CONTROL,
            value: CoreControl::write_all(register, value).into_bits(),
            settle_us,
        };
        // Control register, value that starts the measurement, register and argument to read.
        let (arm, read, argument) = match probe {
            CoreProbe::HashClock => (
                Some((core_register::HASH_CLOCK_CONTROL, 1)),
                core_register::HASH_CLOCK_COUNTER,
                0,
            ),
            CoreProbe::ProcessMonitor(which) => {
                let start = 0x04 | which;
                (
                    Some((core_register::PROCESS_MONITOR_CONTROL, start)),
                    core_register::PROCESS_MONITOR_DATA,
                    start,
                )
            }
            CoreProbe::GoldTickets => (None, core_register::GOLD_TICKETS, 0),
            CoreProbe::Register(register) => (None, register, 0),
        };
        match (stage, arm) {
            (CoreStage::ReadGate, _) if access.gate != 0 => {
                if self.reads.tries >= TRIES {
                    return Need::Finished;
                }
                return Need::Read {
                    from: to,
                    register: address::MISC_CONTROL,
                };
            }
            (CoreStage::OpenGate, _) if access.gate != 0 => {
                let value = self.gate_register(chip) | access.gate;
                let register = address::MISC_CONTROL;
                return Need::Write {
                    to,
                    register,
                    value,
                    settle_us: 10 * MS,
                };
            }
            (CoreStage::Arm, Some((control, start))) => {
                return write_core(control, start, CORE_MEASURE);
            }
            (CoreStage::Ask, _) => {
                let ask = CoreControl::new()
                    .with_all_cores(core.is_none())
                    .with_core(core.unwrap_or(0))
                    .with_register(read)
                    .with_value(argument);
                let (register, value) = (address::CORE_CONTROL, ask.into_bits());
                return Need::Write {
                    to,
                    register,
                    value,
                    settle_us: 0,
                };
            }
            (CoreStage::Disarm, Some((control, _))) => return write_core(control, 0, 0),
            (CoreStage::CloseGate, _) if access.gate != 0 => {
                let value = self.gate_register(chip) & !access.gate;
                let register = address::MISC_CONTROL;
                return Need::Write {
                    to,
                    register,
                    value,
                    settle_us: 0,
                };
            }
            (CoreStage::End, _) => return Need::Finished,
            _ => {}
        }
        // Nothing to do in this stage.
        self.reads.task = Task::Cores {
            chip,
            probe,
            core,
            access,
            stage: stage.next(),
        };
        Need::Again
    }

    /// Register 0x18 as it was read, with nonce reporting as it is now: that may have been changed
    /// since.
    fn gate_register(&self, chip: ChipIndex) -> u32 {
        let state = &self.chips[chip.0 as usize];
        match self.spec.rule(Setting::NonceReporting) {
            Some(rule) if state.state(rule.setting) != State::Unknown => {
                let known = self.gate_value(state.is(REPORTING));
                (self.reads.kept & !rule.compare) | (known & rule.compare)
            }
            _ => self.reads.kept,
        }
    }

    fn i2c_next(
        &mut self,
        chip: ChipIndex,
        master: I2cMaster,
        transfer: I2cTransfer,
        stage: I2cStage,
    ) -> Need {
        let to = Chips::One(chip);
        if self.reads.tries >= TRIES {
            return Need::Finished;
        }
        match stage {
            I2cStage::ReadPins => Need::Read {
                from: to,
                register: address::MISC_CONTROL,
            },
            I2cStage::SetPins => Need::Write {
                to,
                register: address::MISC_CONTROL,
                value: self.reads.kept | master.pins,
                settle_us: 10 * MS,
            },
            I2cStage::SelectMux => Need::Write {
                to,
                register: address::ANALOG_MUX,
                value: 0,
                settle_us: 10 * MS,
            },
            I2cStage::Command => {
                let value = (1 << 24)
                    | (transfer.device as u32) << 17
                    | (transfer.write.is_some() as u32) << 16
                    | (transfer.register as u32) << 8
                    | transfer.write.unwrap_or(0) as u32;
                Need::Write {
                    to,
                    register: master.register,
                    value,
                    settle_us: MS,
                }
            }
            I2cStage::Result => Need::Read {
                from: to,
                register: master.register,
            },
            I2cStage::End => Need::Finished,
        }
    }
}
