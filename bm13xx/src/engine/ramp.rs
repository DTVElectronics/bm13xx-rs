//! Moving core clocks in small steps.
//!
//! There is no stored plan. A round is: every chip that is not where it should be moves one step,
//! then all wait. What is left to do always follows from what is known and what is wanted.

use super::*;
use state::MOVED;

impl<const N: usize> Engine<N> {
    /// The next action towards `goal`, a PLL code for each chip, `None` for chips to leave alone.
    /// `None` once every chip is there.
    pub(super) fn ramp_next(
        &mut self,
        now: Instant,
        goal: impl Fn(&Self, usize) -> Option<u32>,
    ) -> Option<Next> {
        let crystal = self.board.crystal;
        let spec = self.spec;
        let rules = &spec.pll;
        let same = |a: u32, b: u32| {
            const LOCKED: u32 = PllCode::new().with_locked(true).into_bits();
            (a ^ b) & !LOCKED == 0
        };
        let (mut unknown, mut first_unknown) = (0u16, 0);
        let mut mover: Option<(usize, u32, u32)> = None;
        // Whether one command to all chips moves each of them by the same step.
        let mut together = self.count > 1;
        let mut fastest = Hertz(0);
        let mut last_step: Option<(u32, u32, Option<u32>)> = None;
        for i in 0..self.count as usize {
            let chip = &self.chips[i];
            let target = goal(self, i).filter(|_| !chip.is(SILENT));
            if chip.state(Setting::HashFrequency) == State::Unknown {
                together = false;
                if target.is_some() {
                    if unknown == 0 {
                        first_unknown = i;
                    }
                    unknown += 1;
                }
                continue;
            }
            fastest = fastest.max(rules.frequency(chip.pll, crystal).unwrap_or_default());
            let Some(target) = target.filter(|&t| !same(chip.pll, t) && !chip.is(MOVED)) else {
                together = false;
                continue;
            };
            let step = match last_step {
                Some((from, to, step)) if (from, to) == (chip.pll, target) => step,
                _ => rules.next_code(chip.pll, target, crystal),
            };
            last_step = Some((chip.pll, target, step));
            let Some(step) = step else {
                self.silence(i, SilentReason::Frequency);
                return Some(Next::Again);
            };
            fastest = fastest.max(rules.frequency(step, crystal).unwrap_or_default());
            match mover {
                None => mover = Some((i, chip.pll, step)),
                Some((_, from, to)) => together &= same(from, chip.pll) && to == step,
            }
        }

        if unknown > 0 {
            // Twice, because a clock is believed when it has been said twice.
            let from = if unknown > 1 && self.work.rounds < 2 {
                Chips::All
            } else {
                Chips::One(ChipIndex(first_unknown as u16))
            };
            if self.work.tries >= TRIES || self.work.doubts >= DOUBTS {
                self.work.forget_tries();
                if self.phase == Phase::BringingUp {
                    self.fail_bring_up(BringUpError::NoAnswer(ChipIndex(first_unknown as u16)));
                } else {
                    self.silence(first_unknown, SilentReason::NoAnswer);
                }
                return Some(Next::Again);
            }
            return Some(Next::Do(
                Op::Read {
                    from,
                    register: rules.register,
                },
                0,
            ));
        }
        self.work.forget_tries();

        if let Some((i, from, step)) = mover {
            if !self.work.round_open
                && self.phase == Phase::Running
                && let Some(op) = self.lower_hash_counting(fastest)
            {
                return Some(Next::Do(op, 0));
            }
            let hz = |code| rules.frequency(code, crystal).unwrap_or_default();
            let settle = self.settle.after(hz(from), hz(step));
            self.work.round_settle = self.work.round_settle.max(settle);
            self.work.round_open = true;
            self.work.round_base = now;
            let to = if together {
                Chips::All
            } else {
                Chips::One(ChipIndex(i as u16))
            };
            // Before it is sent: whatever becomes of the write, the chip may have moved.
            for i in self.range(to) {
                self.chips[i].set(MOVED, true);
            }
            let op = Op::Write {
                to,
                register: rules.register,
                value: step,
            };
            return Some(Next::Do(op, 0));
        }

        if self.work.round_open {
            self.work.hold_until = self.work.round_base.after(self.work.round_settle);
            self.work.round_open = false;
            self.work.round_settle = 0;
            for chip in &mut self.chips {
                chip.set(MOVED, false);
            }
            return Some(Next::Again);
        }
        None
    }

    /// Before the fastest chip gets faster, the hash counting number must go down: too large a
    /// number would make chips repeat each other's work.
    fn lower_hash_counting(&self, fastest: Hertz) -> Option<Op> {
        let rule = self.spec.rule(Setting::HashCountingNumber)?;
        let need = self.hash_counting_for(fastest)?;
        let too_large = |i: usize| {
            !self.chips[i].is(SILENT)
                && (self.chips[i].state(rule.setting) == State::Unknown
                    || self.known_raw(i, rule.setting) > need)
        };
        if (0..self.count as usize).any(too_large) {
            self.bring_to(rule, |_| Some(need))
        } else {
            None
        }
    }

    /// The hash counting number for the clocks the chips now have.
    pub(super) fn settle_hash_counting(&self) -> Option<Op> {
        let rule = self.spec.rule(Setting::HashCountingNumber)?;
        let need = self.hash_counting_for(self.fastest()?)?;
        self.bring_to(rule, |_| Some(need))
    }

    /// The procedure asked chip `i` for its clock and got an answer.
    pub(super) fn work_value(&mut self, now: Instant, i: usize) {
        let all = self.work.answered(now);
        if self.chips[i].state(Setting::HashFrequency) == State::Unknown {
            if !all {
                self.work.tries = 0;
                self.work.doubts += 1;
            }
            return;
        }
        self.work.tries = 0;
        self.work.doubts = 0;
        if !self.is_safe_code(self.chips[i].pll) {
            if self.phase == Phase::BringingUp {
                self.fail_bring_up(BringUpError::Frequency(ChipIndex(i as u16)));
            } else {
                self.silence(i, SilentReason::Frequency);
            }
        }
    }
}
