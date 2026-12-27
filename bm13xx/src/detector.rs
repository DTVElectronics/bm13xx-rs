//! Finding out which chip is on the chain.

use crate::board::ResetTiming;
use crate::engine::{Level, Output};
use crate::protocol::{Destination, Frame, Parsed, Reply, ReplyLength, parse};
use crate::registers::address;
use crate::spec::Chip;
use crate::units::{Instant, MS, wire_micros};

/// The line is quiet for this long when every chip has answered.
const QUIET: u32 = 100 * MS;
const REPORT_TIMEOUT: u32 = 1_000 * MS;

/// What a [`Detector`] found.
#[derive(Clone, Copy)]
pub enum Detected {
    /// This many chips, all of the same kind.
    Chain {
        /// The chip.
        chip: &'static dyn Chip,
        /// The ID the chips reported; a chip can have several.
        id: u16,
        /// How many answered.
        count: u16,
    },
    /// Nobody answered.
    Nothing,
    /// This ID is not in the list.
    Unknown(
        /// The ID.
        u16,
    ),
    /// Two different IDs.
    Mixed(
        /// The first.
        u16,
        /// Another one.
        u16,
    ),
    /// An action failed. Start again.
    Failed,
}

impl core::fmt::Debug for Detected {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::Chain { chip, id, count } => {
                write!(f, "Chain({} x {}, ID {id:04x})", count, chip.spec().name)
            }
            Self::Nothing => f.write_str("Nothing"),
            Self::Unknown(id) => write!(f, "Unknown({id:04x})"),
            Self::Mixed(a, b) => write!(f, "Mixed({a:04x}, {b:04x})"),
            Self::Failed => f.write_str("Failed"),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Stage {
    Assert,
    Baud,
    Release,
    Ask,
    Listen,
    Assert2,
    Finished,
}

/// The answers to one question.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
struct Heard {
    /// The first ID, and how often it came.
    id: Option<(u16, u16)>,
    /// Another one.
    other: Option<u16>,
}

/// Resets the chain, asks every chip for its ID and looks it up in a list. It asks until it has heard
/// the same twice, at most three times, because a reply can be lost, or damaged unseen by its
/// checksum.
///
/// Follows the same rules as [`Engine`](crate::Engine): poll, act, report. It reports one
/// [`Detected`] and leaves the chain in reset; build an engine from the result.
pub struct Detector {
    chips: &'static [&'static dyn Chip],
    timing: ResetTiming,
    baud: u32,
    stage: Stage,
    not_before: Instant,
    outstanding: Option<Instant>,
    frame: Frame,
    rx: [u8; 64],
    rx_len: usize,
    heard: Heard,
    /// What was heard before that.
    before: [Option<Heard>; 2],
    result: Option<Detected>,
}

impl Detector {
    /// Look for one of `chips`, for instance [`chips::ALL`](crate::chips::ALL). `reset_baud` is the
    /// rate chips have after a reset, 115,200 with a 25 MHz crystal.
    pub fn new(chips: &'static [&'static dyn Chip], reset_baud: u32, timing: ResetTiming) -> Self {
        Self {
            chips,
            timing,
            baud: reset_baud,
            stage: Stage::Assert,
            not_before: Instant::from_micros(0),
            outstanding: None,
            frame: Frame::EMPTY,
            rx: [0; 64],
            rx_len: 0,
            heard: Heard::default(),
            before: [None; 2],
            result: None,
        }
    }

    /// Stop. The next output asserts reset.
    pub fn shutdown(&mut self) {
        self.outstanding = None;
        self.not_before = Instant::from_micros(0);
        self.stage = Stage::Assert2;
    }

    /// See [`Engine::poll_output`](crate::Engine::poll_output).
    pub fn poll_output(&mut self, now: Instant) -> Output<'_, Detected> {
        if let Some(deadline) = self.outstanding {
            if now < deadline {
                return Output::WaitUntil(deadline);
            }
            self.action_failed(now);
        }
        self.parse();
        if self.stage == Stage::Finished {
            return match self.result.take() {
                Some(result) => Output::Event(result),
                None => Output::Idle,
            };
        }
        if now < self.not_before {
            return Output::WaitUntil(self.not_before);
        }
        if self.stage == Stage::Listen {
            let heard = core::mem::take(&mut self.heard);
            if self.before.contains(&Some(heard)) {
                self.finish(heard);
            } else if let [Some(first), Some(second)] = self.before {
                // No two are the same. Believe the one in which most chips agreed.
                let agreed = |h: &Heard| (h.other.is_none(), h.id.map_or(0, |(_, count)| count));
                let all = [first, second, heard];
                self.finish(all.into_iter().max_by_key(agreed).unwrap_or(heard));
            } else {
                self.before = [Some(heard), self.before[0]];
                self.rx_len = 0;
                self.stage = Stage::Ask;
            }
        }
        self.outstanding = Some(now.after(REPORT_TIMEOUT));
        match self.stage {
            Stage::Assert | Stage::Assert2 => Output::SetReset(Level::Low),
            Stage::Baud => Output::SetBaud(self.baud),
            Stage::Release => {
                self.rx_len = 0;
                Output::SetReset(Level::High)
            }
            Stage::Ask | Stage::Listen | Stage::Finished => {
                self.frame.read_register(Destination::All, address::CHIP_ID);
                Output::Transmit(self.frame.bytes())
            }
        }
    }

    /// See [`Engine::action_done`](crate::Engine::action_done).
    pub fn action_done(&mut self, now: Instant) {
        if self.outstanding.take().is_none() {
            return;
        }
        (self.stage, self.not_before) = match self.stage {
            Stage::Assert => (Stage::Baud, now.after(self.timing.low_us)),
            // Release only after the pulse, which has been running since the pin was driven.
            Stage::Baud => (Stage::Release, now),
            Stage::Release => (Stage::Ask, now.after(self.timing.high_us)),
            Stage::Ask | Stage::Listen => (
                Stage::Listen,
                now.after(wire_micros(7, self.baud).saturating_add(QUIET)),
            ),
            Stage::Assert2 | Stage::Finished => (Stage::Finished, now),
        };
    }

    /// See [`Engine::action_failed`](crate::Engine::action_failed).
    pub fn action_failed(&mut self, now: Instant) {
        if self.outstanding.take().is_none() {
            return;
        }
        self.result = Some(Detected::Failed);
        self.not_before = now;
        self.stage = if self.stage == Stage::Assert2 {
            Stage::Finished
        } else {
            Stage::Assert2
        };
    }

    /// See [`Engine::receive`](crate::Engine::receive).
    pub fn receive(&mut self, now: Instant, bytes: &[u8]) -> usize {
        if !matches!(self.stage, Stage::Ask | Stage::Listen) {
            return bytes.len();
        }
        self.parse();
        let taken = bytes.len().min(self.rx.len() - self.rx_len);
        self.rx[self.rx_len..self.rx_len + taken].copy_from_slice(&bytes[..taken]);
        self.rx_len += taken;
        if self.stage == Stage::Listen {
            self.not_before = now.after(QUIET);
        }
        taken
    }

    fn parse(&mut self) {
        loop {
            let used = match parse(&self.rx[..self.rx_len], ReplyLength::Short) {
                Parsed::Incomplete => return,
                Parsed::Garbage { len, .. } => len,
                Parsed::Frame { len, reply } => {
                    if let Reply::Register {
                        register: address::CHIP_ID,
                        value,
                        ..
                    } = reply
                    {
                        let id = (value >> 16) as u16;
                        match &mut self.heard.id {
                            None => self.heard.id = Some((id, 1)),
                            Some((first, count)) if *first == id => {
                                *count = count.saturating_add(1);
                            }
                            Some(_) => self.heard.other = Some(id),
                        }
                    }
                    len
                }
            };
            self.rx.copy_within(used..self.rx_len, 0);
            self.rx_len -= used;
        }
    }

    fn finish(&mut self, heard: Heard) {
        self.result = Some(self.judge(heard));
        self.stage = Stage::Assert2;
    }

    fn judge(&self, heard: Heard) -> Detected {
        let Some((id, count)) = heard.id else {
            return Detected::Nothing;
        };
        if let Some(other) = heard.other {
            return Detected::Mixed(id, other);
        }
        match self.chips.iter().find(|chip| chip.spec().ids.contains(&id)) {
            Some(chip) => Detected::Chain {
                chip: *chip,
                id,
                count,
            },
            None => Detected::Unknown(id),
        }
    }
}
