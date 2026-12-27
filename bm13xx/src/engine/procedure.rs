//! The procedure lane: bring-up, applying settings, restarting cores.

use super::*;
use crate::registers::UartRelay;
use crate::spec::{CoreInput, Step, StepCx, Target, Value};

/// How long the line must be quiet before the chips that answered are counted.
const COUNT_QUIET: u32 = 100 * MS;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum BringUpStage {
    AssertReset,
    ResetBaud,
    ReleaseReset,
    Steps,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum RestartStage {
    Slow,
    Steps,
    Back,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum Work {
    Idle,
    BringUp(BringUpStage),
    Apply,
    /// `at`: the chip whose steps are being run.
    Restart {
        chips: Chips,
        at: u16,
        stage: RestartStage,
    },
}

/// Where a list of steps is. It only moves on when an action has been reported done.
#[derive(Debug, Clone, Copy, Default)]
struct Cursor {
    step: u8,
    /// Chip of a [`Step::PerChip`].
    chip: u16,
    /// Step inside it.
    inner: u8,
    /// Which of the step's writes.
    item: u16,
}

#[derive(Debug, Clone, Copy)]
enum Expect {
    Nothing,
    /// Chips that answer the first ID read.
    Count {
        found: u16,
        /// One of them was of another kind.
        foreign: bool,
        until: Instant,
    },
    /// Chips that answer at their addresses.
    Addresses {
        until: Instant,
    },
    /// PLL codes.
    Pll {
        register: u8,
        from: Chips,
        until: Instant,
        stale: bool,
    },
}

pub(super) struct Procedure {
    pub work: Work,
    cursor: Cursor,
    pub hold_until: Instant,
    expect: Expect,
    /// Questions to a chip, or ID reads, in a row that did not get what they asked for.
    pub tries: u8,
    /// Answers in a row that said something new, see [`DOUBTS`].
    pub doubts: u8,
    /// How often all chips have been asked for their clocks.
    pub rounds: u8,
    /// Clocks still to be reported.
    left: u16,
    /// Most chips that answered one ID read.
    counted: u16,
    /// The last ID that is not this chip's, 0 if there was none.
    foreign: u16,
    /// Chips are moving; the wait of this round has not begun.
    pub round_open: bool,
    pub round_settle: u32,
    pub round_base: Instant,
}

/// One of the actions of a step.
enum Item {
    Do(Op, u32),
    /// Only wait.
    Wait(u32),
    /// Nothing to do for this one.
    Skip,
    /// There are no more.
    End,
}

impl Procedure {
    pub const IDLE: Self = Self {
        work: Work::Idle,
        cursor: Cursor {
            step: 0,
            chip: 0,
            inner: 0,
            item: 0,
        },
        hold_until: Instant::from_micros(0),
        expect: Expect::Nothing,
        tries: 0,
        doubts: 0,
        rounds: 0,
        left: 0,
        counted: 0,
        foreign: 0,
        round_open: false,
        round_settle: 0,
        round_base: Instant::from_micros(0),
    };

    pub const BRING_UP: Self = Self {
        work: Work::BringUp(BringUpStage::AssertReset),
        ..Self::IDLE
    };

    /// Take up new work. The wait of a ramp that was paused still counts.
    pub fn start(&mut self, work: Work) {
        self.work = work;
        self.cursor = Cursor::default();
        self.forget_tries();
    }

    pub fn forget_tries(&mut self) {
        self.tries = 0;
        self.doubts = 0;
        self.rounds = 0;
    }

    pub fn start_restart(&mut self, chips: Chips) {
        self.start(Work::Restart {
            chips,
            at: 0,
            stage: RestartStage::Slow,
        });
    }

    pub fn expects(&self, chip: Option<usize>, register: u8) -> bool {
        match self.expect {
            Expect::Pll {
                register: asked,
                from,
                stale: false,
                ..
            } => register == asked && matches_chip(from, chip),
            _ => false,
        }
    }

    /// A register is being written: an answer already on its way is out of date.
    pub fn written(&mut self, to: Chips, register: u8) {
        if let Expect::Pll {
            register: asked,
            from,
            stale,
            ..
        } = &mut self.expect
            && register == *asked
            && overlap(*from, to)
        {
            *stale = true;
        }
    }

    /// A clock was reported. More answers may follow if all chips were asked. Returns whether they
    /// were.
    pub fn answered(&mut self, now: Instant) -> bool {
        let Expect::Pll { from, until, .. } = &mut self.expect else {
            return false;
        };
        let all = *from == Chips::All;
        *until = now.after(REPLY_TIMEOUT).max(*until);
        self.left = self.left.saturating_sub(1);
        if self.left == 0 {
            self.expect = Expect::Nothing;
        }
        all
    }

    /// A chip answered at its address. Others may take until `later`. `false` if nobody asked.
    pub fn present(&mut self, later: Instant) -> bool {
        let Expect::Addresses { until } = &mut self.expect else {
            return false;
        };
        *until = later.max(*until);
        true
    }

    /// Forget a question whose answer may have been lost.
    pub fn ask_again(&mut self) {
        self.expect = Expect::Nothing;
        self.forget_tries();
    }
}

pub(super) fn matches_chip(asked: Chips, chip: Option<usize>) -> bool {
    match (asked, chip) {
        (Chips::All, _) => true,
        (Chips::One(asked), Some(chip)) => asked.0 as usize == chip,
        (Chips::One(_), None) => false,
    }
}

pub(super) fn overlap(a: Chips, b: Chips) -> bool {
    match (a, b) {
        (Chips::One(a), Chips::One(b)) => a == b,
        _ => true,
    }
}

impl<const N: usize> Engine<N> {
    pub(super) fn procedure_next(&mut self, now: Instant) -> Next {
        if self.work.work == Work::Idle {
            return Next::Idle;
        }
        match self.work.expect {
            Expect::Nothing => {}
            Expect::Addresses { until } => {
                let used = &self.chips[..self.count as usize];
                let missing = used.iter().position(|chip| !chip.is(ANSWERED));
                if missing.is_some() && now < until {
                    return Next::Wait(until);
                }
                self.work.expect = Expect::Nothing;
                self.work.tries += 1;
                match missing {
                    None => {
                        self.work.tries = 0;
                        self.next_step();
                    }
                    Some(i) if self.work.tries >= TRIES => {
                        self.fail_bring_up(BringUpError::NoAnswer(ChipIndex(i as u16)));
                    }
                    Some(_) => {}
                }
                return Next::Again;
            }
            Expect::Count { until, .. } | Expect::Pll { until, .. } if now < until => {
                return Next::Wait(until);
            }
            Expect::Count { found, foreign, .. } => {
                self.work.expect = Expect::Nothing;
                self.chips_counted(found, foreign);
                return Next::Again;
            }
            Expect::Pll { from, .. } => {
                self.work.expect = Expect::Nothing;
                self.work.tries += (from != Chips::All) as u8;
            }
        }
        if now < self.work.hold_until {
            return Next::Wait(self.work.hold_until);
        }
        match self.work.work {
            Work::Idle => Next::Idle,
            Work::BringUp(BringUpStage::AssertReset) => {
                Next::Do(Op::Reset(Level::Low), self.board.reset.low_us)
            }
            Work::BringUp(BringUpStage::ResetBaud) => Next::Do(Op::Baud(self.board.reset_baud), 0),
            Work::BringUp(BringUpStage::ReleaseReset) => {
                self.rx.len = 0;
                Next::Do(Op::Reset(Level::High), self.board.reset.high_us)
            }
            Work::BringUp(BringUpStage::Steps) => self.steps_next(now, self.spec.bring_up, None),
            Work::Apply => self.apply_next(now),
            Work::Restart { chips, at, stage } => self.restart_next(now, chips, at, stage),
        }
    }

    /// An action of this lane is complete. Only here does a list of steps move on.
    pub(super) fn procedure_done(&mut self, end: Instant, op: Op, settle_us: u32) {
        if let Op::Read { from, register } = op {
            if register == self.spec.pll.register {
                let answers = self.range(from).len();
                let speaks = |&i: &usize| !self.chips[i].is(SILENT);
                self.work.left = self.range(from).filter(speaks).count() as u16;
                let patience = REPLY_TIMEOUT + wire_micros(11 * answers, self.baud);
                self.work.rounds += (from == Chips::All) as u8;
                let until = end.after(patience);
                self.work.expect = Expect::Pll {
                    register,
                    from,
                    until,
                    stale: false,
                };
            } else if self.bring_up_step() == Some(&Step::CheckAddresses) {
                if self.work.tries == 0 {
                    for chip in &mut self.chips {
                        chip.set(ANSWERED, false);
                    }
                }
                let answers = wire_micros(11 * self.count as usize, self.baud);
                let until = end.after(REPLY_TIMEOUT + answers);
                self.work.expect = Expect::Addresses { until };
            } else {
                self.work.expect = Expect::Count {
                    found: 0,
                    foreign: false,
                    until: end.after(COUNT_QUIET),
                };
            }
            return;
        }
        if self.work.round_open {
            // A step of a ramp. The wait begins when the last chip of the round has moved.
            self.work.round_base = end;
            return;
        }
        let in_steps = match &mut self.work.work {
            Work::BringUp(stage) => match stage {
                BringUpStage::AssertReset => {
                    *stage = BringUpStage::ResetBaud;
                    false
                }
                BringUpStage::ResetBaud => {
                    // The reset pulse is still running.
                    *stage = BringUpStage::ReleaseReset;
                    return;
                }
                BringUpStage::ReleaseReset => {
                    *stage = BringUpStage::Steps;
                    false
                }
                BringUpStage::Steps => true,
            },
            Work::Restart { stage, .. } => *stage == RestartStage::Steps,
            Work::Idle | Work::Apply => false,
        };
        if in_steps {
            self.work.cursor.item += 1;
        }
        self.work.hold_until = end.after(settle_us);
    }

    /// Whether a bring-up has come to its ramp, so that chips can be read meanwhile.
    pub(super) fn bring_up_ramps(&self) -> bool {
        self.bring_up_step() == Some(&Step::Ramp)
    }

    fn bring_up_step(&self) -> Option<&'static Step> {
        let steps = self.work.work == Work::BringUp(BringUpStage::Steps);
        let step = self.spec.bring_up.get(self.work.cursor.step as usize);
        step.filter(|_| steps)
    }

    /// Count an answer to the first ID read.
    pub(super) fn count_reply(&mut self, now: Instant, register: u8, value: u32) -> bool {
        let Expect::Count {
            found,
            foreign,
            until,
        } = &mut self.work.expect
        else {
            return false;
        };
        if register != address::CHIP_ID {
            return false;
        }
        *until = now.after(COUNT_QUIET);
        let id = (value >> 16) as u16;
        if self.spec.ids.contains(&id) {
            *found = found.saturating_add(1);
        } else {
            // Damage can go unseen by the checksum. A chip of another kind says it again.
            *foreign = true;
            if core::mem::replace(&mut self.work.foreign, id) == id {
                self.fail_bring_up(BringUpError::WrongChip(id));
            }
        }
        true
    }

    fn chips_counted(&mut self, found: u16, foreign: bool) {
        let expected = self.board.chips;
        let clean = found == expected && !foreign;
        if !clean && self.work.tries + 1 < TRIES {
            // Answers may have been lost or damaged. Ask again, and believe the best count.
            self.work.tries += 1;
            if found <= expected {
                self.work.counted = found.max(self.work.counted);
            }
            return;
        }
        if foreign {
            self.fail_bring_up(BringUpError::WrongChip(self.work.foreign));
            return;
        }
        let found = found.max(self.work.counted);
        self.work.tries = 0;
        let fewer = self.board.count == crate::board::CountPolicy::AcceptFewer;
        if found == expected || (fewer && found > 0 && found < expected) {
            debug!("{} chips", found);
            self.count = found;
            self.work.cursor.item += 1;
        } else {
            self.fail_bring_up(BringUpError::ChipCount { expected, found });
        }
    }

    fn apply_next(&mut self, now: Instant) -> Next {
        for rule in self.spec.settings {
            let special = matches!(
                rule.setting,
                Setting::HashFrequency | Setting::HashCountingNumber
            );
            if rule.effect == Effect::Running
                && !special
                && let Some(op) = self.bring_to(rule, |i| self.wanted_raw(i, rule.setting))
            {
                return Next::Do(op, 0);
            }
        }
        if let Some(next) = self.ramp_next(now, |e, i| e.wanted_raw(i, Setting::HashFrequency)) {
            return next;
        }
        if let Some(op) = self.settle_hash_counting() {
            return Next::Do(op, 0);
        }
        self.work.work = Work::Idle;
        self.events.push(Event::Applied(self.pending()));
        Next::Again
    }

    fn restart_next(&mut self, now: Instant, chips: Chips, at: u16, stage: RestartStage) -> Next {
        if let Chips::One(chip) = chips
            && self.chips[chip.0 as usize].is(SILENT)
        {
            self.work.work = Work::Idle;
            self.events.push(Event::CoreRestartFailed(chip));
            return Next::Again;
        }
        let chosen = move |i: usize| matches_chip(chips, Some(i));
        let next = match stage {
            RestartStage::Slow => {
                self.ramp_next(now, move |e, i| e.slow_code(i).filter(|_| chosen(i)))
            }
            RestartStage::Steps => {
                if at >= self.count {
                    None
                } else if !chosen(at as usize)
                    || self.chips[at as usize].is(SILENT)
                    || self.work.cursor.step as usize >= self.spec.core_restart.len()
                {
                    self.work.cursor = Cursor::default();
                    self.work.work = Work::Restart {
                        chips,
                        at: at + 1,
                        stage,
                    };
                    Some(Next::Again)
                } else {
                    Some(self.steps_next(now, self.spec.core_restart, Some(at)))
                }
            }
            RestartStage::Back => self.ramp_next(now, move |e, i| {
                e.wanted_raw(i, Setting::HashFrequency)
                    .filter(|_| chosen(i))
            }),
        };
        if let Some(next) = next {
            return next;
        }
        self.work.work = match stage {
            RestartStage::Slow => Work::Restart {
                chips,
                at: 0,
                stage: RestartStage::Steps,
            },
            RestartStage::Steps => Work::Restart {
                chips,
                at: 0,
                stage: RestartStage::Back,
            },
            RestartStage::Back => {
                self.events.push(Event::CoresRestarted(chips));
                Work::Idle
            }
        };
        Next::Again
    }

    /// The code at which the cores of a chip can be restarted: the start frequency, or what the
    /// chip is meant to run at if that is slower.
    fn slow_code(&self, i: usize) -> Option<u32> {
        let want = self.wanted_raw(i, Setting::HashFrequency)?;
        let hz = |code| self.spec.pll.frequency(code, self.board.crystal);
        let start = self.defaults.start_pll;
        Some(if hz(want) < hz(start) { want } else { start })
    }

    // ----------------------------------------------------------------------------------------
    // Lists of steps
    // ----------------------------------------------------------------------------------------

    fn steps_next(&mut self, now: Instant, steps: &'static [Step], this: Option<u16>) -> Next {
        let cursor = self.work.cursor;
        let Some(step) = steps.get(cursor.step as usize) else {
            if self.phase == Phase::BringingUp {
                self.phase = Phase::Running;
                self.work.work = Work::Idle;
                self.jobs.start();
                self.events.push(Event::Running { chips: self.count });
            }
            return Next::Again;
        };
        if *step == Step::Ramp {
            let goal = |e: &Self, i| e.wanted_raw(i, Setting::HashFrequency);
            if let Some(next) = self.ramp_next(now, goal) {
                return next;
            }
            self.next_step();
            return Next::Again;
        }
        if let Step::PerChip(inner) = step {
            if cursor.chip >= self.count {
                self.next_step();
                return Next::Again;
            }
            let Some(step) = inner.get(cursor.inner as usize) else {
                self.work.cursor.chip += 1;
                self.work.cursor.inner = 0;
                return Next::Again;
            };
            return match self.item(step, cursor.item, Some(cursor.chip)) {
                Item::Do(op, settle_us) => Next::Do(op, settle_us),
                Item::Wait(us) => {
                    self.work.hold_until = now.after(us);
                    self.work.cursor.item += 1;
                    Next::Again
                }
                Item::Skip => {
                    self.work.cursor.item += 1;
                    Next::Again
                }
                Item::End => {
                    self.work.cursor.inner += 1;
                    self.work.cursor.item = 0;
                    Next::Again
                }
            };
        }
        match self.item(step, cursor.item, this) {
            Item::Do(op, settle_us) => Next::Do(op, settle_us),
            Item::Wait(us) => {
                self.work.hold_until = now.after(us);
                self.work.cursor.item += 1;
                Next::Again
            }
            Item::Skip => {
                self.work.cursor.item += 1;
                Next::Again
            }
            Item::End => {
                self.next_step();
                Next::Again
            }
        }
    }

    fn next_step(&mut self) {
        self.work.cursor = Cursor {
            step: self.work.cursor.step + 1,
            ..Cursor::default()
        };
    }

    /// Action number `item` of a step.
    fn item(&self, step: &Step, item: u16, this: Option<u16>) -> Item {
        let once = |op, settle_us| {
            if item == 0 {
                Item::Do(op, settle_us)
            } else {
                Item::End
            }
        };
        match *step {
            Step::CountChips => once(
                Op::Read {
                    from: Chips::All,
                    register: address::CHIP_ID,
                },
                0,
            ),
            // Moves on by itself when all have answered.
            Step::CheckAddresses => Item::Do(
                Op::Read {
                    from: Chips::All,
                    register: address::CHIP_ID,
                },
                0,
            ),
            Step::ChainInactive { settle_us } => once(Op::ChainInactive, settle_us),
            Step::AssignAddresses { settle_us } if item < self.count => {
                Item::Do(Op::SetAddress(item), settle_us)
            }
            Step::AssignAddresses { .. } => Item::End,
            Step::Write {
                to,
                register,
                value,
                settle_us,
            } => self.write_item(
                to,
                item,
                this,
                |chip, domain| Some((register, self.step_value(value, chip, domain)?)),
                settle_us,
            ),
            Step::WriteCore {
                to,
                register,
                value,
                settle_us,
            } => self.write_item(
                to,
                item,
                this,
                |chip, _| {
                    let value = match value {
                        CoreInput::Const(value) => value,
                        CoreInput::ClockDelay => match chip {
                            Some(chip) => {
                                self.wanted_raw(chip as usize, Setting::ClockDelay)? as u8
                            }
                            None => self.board.clock_delay,
                        },
                    };
                    let write = CoreControl::write_all(register, value).into_bits();
                    Some((address::CORE_CONTROL, write))
                },
                settle_us,
            ),
            Step::Custom { to, id, settle_us } => self.write_item(
                to,
                item,
                this,
                |chip, _| {
                    let cx = StepCx {
                        chips: self.count,
                        stride: self.stride,
                        chip,
                        crystal: self.board.crystal,
                        baud: self.board.baud,
                    };
                    let write = self.chip.custom_step(id, &cx)?;
                    Some((write.register, write.value))
                },
                settle_us,
            ),
            Step::ChangeBaud { settle_us } => self.baud_item(item, settle_us),
            Step::PresetFrequency => {
                let code = self.defaults.start_pll;
                let hz = self
                    .spec
                    .pll
                    .frequency(code, self.board.crystal)
                    .unwrap_or_default();
                let settle_us = self.settle.after(Hertz(0), hz);
                let register = self.spec.pll.register;
                once(
                    Op::Write {
                        to: Chips::All,
                        register,
                        value: code,
                    },
                    settle_us,
                )
            }
            // Handled by the caller; nothing to send.
            Step::Ramp | Step::PerChip(_) => Item::End,
            Step::Wait { settle_us } if item == 0 => Item::Wait(settle_us),
            Step::Wait { .. } => Item::End,
        }
    }

    /// Write number `item` of a step that writes to `to`.
    fn write_item(
        &self,
        to: Target,
        item: u16,
        this: Option<u16>,
        write: impl Fn(Option<u16>, u16) -> Option<(u8, u32)>,
        settle_us: u32,
    ) -> Item {
        let per_domain = self.board.chips / self.board.domains;
        let domains = self.board.domains;
        let (chip, domain) = match to {
            Target::All | Target::First | Target::This if item > 0 => return Item::End,
            Target::All => (None, 0),
            Target::First => (Some(0), 0),
            Target::This => (this, this.unwrap_or(0) / per_domain),
            Target::Each if item < self.count => (Some(item), item / per_domain),
            Target::Exceptions if item < self.count => {
                let chip = self.count - 1 - item;
                let domain = chip / per_domain;
                if write(Some(chip), domain) == write(None, 0) {
                    return Item::Skip;
                }
                (Some(chip), domain)
            }
            Target::DomainEdges if item < 2 * domains => {
                let domain = domains - 1 - item / 2;
                if item % 2 == 0 {
                    (Some(domain * per_domain), domain)
                } else if per_domain > 1 {
                    (Some((domain + 1) * per_domain - 1), domain)
                } else {
                    return Item::Skip;
                }
            }
            Target::Each | Target::Exceptions | Target::DomainEdges => return Item::End,
        };
        if chip.is_some_and(|chip| chip >= self.count) {
            return Item::Skip;
        }
        let Some((register, value)) = write(chip, domain) else {
            return Item::Skip;
        };
        let to = chip.map_or(Chips::All, |chip| Chips::One(ChipIndex(chip)));
        Item::Do(
            Op::Write {
                to,
                register,
                value,
            },
            settle_us,
        )
    }

    fn step_value(&self, value: Value, chip: Option<u16>, domain: u16) -> Option<u32> {
        let board = &self.board;
        let own = |setting| self.wanted_raw(chip.unwrap_or(0) as usize, setting);
        Some(match value {
            Value::Const(value) => value,
            Value::AnalogMux => board.analog_mux,
            Value::IoDrive if chip.is_none() => board.io_drive.normal,
            Value::IoDrive => own(Setting::IoDrive)?,
            Value::UartRelay => match board.relay {
                crate::board::RelayRule::None => return None,
                crate::board::RelayRule::DomainEdges => {
                    let per_domain = board.chips / board.domains;
                    let gap = per_domain * (board.domains - domain) + 14;
                    UartRelay::new()
                        .with_commands(true)
                        .with_replies(true)
                        .with_gap(gap)
                        .into_bits()
                }
            },
            Value::TicketMask => self.defaults.ticket_mask,
            Value::NonceReporting => match chip {
                Some(_) => own(Setting::NonceReporting)?,
                None => self.gate_value(self.defaults.reporting),
            },
            Value::HashCountingNumber => self.hash_counting_for(self.fastest()?)?,
            Value::VersionRolling => self.spec.rolling?.encode(self.defaults.version_mask),
            Value::NonceOffset => {
                let start = ((chip? as u32) << 16).div_ceil(self.count as u32);
                0x8000_0000 | start
            }
        })
    }

    fn baud_item(&self, item: u16, settle_us: u32) -> Item {
        let board = &self.board;
        if board.baud == board.reset_baud {
            return Item::End;
        }
        let Some(writes) = self.spec.uart.writes(board.baud, board.crystal) else {
            return Item::End;
        };
        let writes = writes.as_slice();
        let item = item as usize;
        match writes.get(item) {
            Some(&(register, value, settle)) => {
                let last = item + 1 == writes.len();
                let settle = if last { settle_us } else { settle };
                Item::Do(
                    Op::Write {
                        to: Chips::All,
                        register,
                        value,
                    },
                    settle,
                )
            }
            None if item == writes.len() => Item::Do(Op::Baud(board.baud), settle_us),
            None => Item::End,
        }
    }
}
