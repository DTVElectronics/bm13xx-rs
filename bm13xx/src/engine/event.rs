//! What the engine reports, and why it refuses.

use crate::protocol::Reply;
use crate::spec::Setting;
use crate::telemetry::Reading;

/// Place of a chip in the chain, 0 next to the host.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct ChipIndex(pub u16);

/// Names a job given to [`Engine::send_job`](super::Engine::send_job).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct JobToken(pub u32);

/// Which chips a register read asks.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Chips {
    /// Every chip.
    All,
    /// One chip.
    One(ChipIndex),
}

/// How the chip changed the header it hashed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Rolled {
    /// These version bits, to be combined with the job's version by OR.
    VersionBits(u32),
    /// It hashed the midstate with this number.
    Midstate(u8),
}

/// A nonce.
///
/// Nothing in it is checked: chips do report wrong nonces, and a reply names its job only by a slot
/// that is used again. Hash the header to be sure.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Nonce {
    /// The job now in the slot the chip named. `None` if no job was sent in it.
    pub job: Option<JobToken>,
    /// The job that was in the slot before. A late nonce belongs to this one.
    pub previous_job: Option<JobToken>,
    /// The nonce to put in the header.
    pub nonce: u32,
    /// The version the chip used.
    pub rolled: Rolled,
    /// Leading zero bits of the hash beyond those the ticket mask asks for, as the chip counts
    /// them. Only from chips that roll the version themselves.
    pub extra_zero_bits: u8,
    /// Small core, where the reply names it.
    pub small_core: Option<u8>,
    /// Core, where the nonce layout is known.
    pub core: Option<u16>,
    /// Chip, where the nonce layout is known.
    pub chip: Option<ChipIndex>,
}

/// Why a bring-up failed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum BringUpError {
    /// Something could not be sent.
    Transmit,
    /// The reset line or the host's baud rate could not be set.
    Host,
    /// Not the number of chips the board has.
    ChipCount {
        /// How many the board has.
        expected: u16,
        /// How many answered.
        found: u16,
    },
    /// A chip of another kind answered.
    WrongChip(
        /// Its ID.
        u16,
    ),
    /// A chip stopped answering.
    NoAnswer(ChipIndex),
    /// A chip runs at a frequency the board does not allow, or its PLL is off.
    Frequency(ChipIndex),
}

/// Why a chip is left out.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum SilentReason {
    /// It does not answer.
    NoAnswer,
    /// It reports a frequency the board does not allow, or a PLL that is off, or there is no frequency
    /// within a step on the way to the one wanted. The last can happen far above what any known
    /// board runs at: from 833 MHz on with the BM1397, from 979 MHz on with the others.
    Frequency,
}

/// Settings that are wanted but cannot be applied to a hashing chip.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Pending {
    /// Chips that need [`Engine::restart_cores`](super::Engine::restart_cores).
    pub need_restart: u16,
    /// Chips that need a new bring-up.
    pub need_bring_up: u16,
}

/// Something that happened.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Event {
    /// Bring-up is done, the chips hash as soon as they have a job.
    Running {
        /// How many chips.
        chips: u16,
    },
    /// Bring-up failed. The chips are held in reset.
    BringUpFailed(BringUpError),
    /// Nobody answers any more. The chips are held in reset.
    LinkLost,
    /// The reset line could not be driven. The engine keeps trying.
    ResetFailed,
    /// A chip is left out from now on, see [`SilentReason`]. The others go on.
    ChipSilent {
        /// The chip.
        chip: ChipIndex,
        /// Why.
        reason: SilentReason,
    },
    /// Everything that can be applied while running has been.
    Applied(Pending),
    /// The cores of this chip have been restarted and it is back at its frequency.
    CoresRestarted(Chips),
    /// The core restart ended early: the chip fell silent.
    CoreRestartFailed(ChipIndex),
    /// A chip reported a value that is not the one it was given.
    Mismatch {
        /// The chip.
        chip: ChipIndex,
        /// The setting.
        setting: Setting,
        /// What the register was believed to hold.
        expected: u32,
        /// What it holds.
        reported: u32,
    },
    /// Every setting that can be read back has been.
    VerifyDone {
        /// How many values were wrong.
        mismatches: u16,
    },
    /// A nonce.
    Nonce(Nonce),
    /// The chips are about to run out of work.
    WorkWanted,
    /// This job never reached the chips whole: another job replaced it, or it could not be sent.
    JobDropped(JobToken),
    /// The answer to [`Engine::read_register`](super::Engine::read_register).
    Register {
        /// The chip. `None` if the address belongs to no chip.
        chip: Option<ChipIndex>,
        /// The register.
        register: u8,
        /// Its value.
        value: u32,
    },
    /// The answer to [`Engine::read_telemetry`](super::Engine::read_telemetry).
    Reading {
        /// The chip.
        chip: ChipIndex,
        /// The value.
        reading: Reading,
    },
    /// One of the answers to [`Engine::read_cores`](super::Engine::read_cores).
    Core {
        /// The chip.
        chip: ChipIndex,
        /// The core.
        core: u16,
        /// The value.
        value: u16,
    },
    /// The answer to an I2C transfer: the byte read, or the byte written.
    I2c {
        /// The chip whose I2C master was used.
        chip: ChipIndex,
        /// The byte.
        value: u8,
    },
    /// What was asked for last on the read lane is complete; the lane is free.
    ReadDone {
        /// How many answers came.
        answers: u16,
    },
    /// What was asked for last on the read lane got no usable answer; the lane is free.
    ReadFailed,
}

/// Why a call is refused. Nothing has been sent or changed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error {
    /// The lane this needs is occupied.
    Busy,
    /// Not possible in the present phase.
    WrongPhase,
    /// This chip cannot do that, or cannot do it for one chip alone.
    Unsupported,
    /// Outside what the chip or the board allows.
    OutOfRange,
    /// No such chip on the chain.
    NoSuchChip,
    /// The chip has fallen silent.
    ChipSilent,
    /// The chip takes midstates and the job has none.
    MidstatesMissing,
}

impl core::fmt::Display for Error {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(match self {
            Self::Busy => "the lane this needs is occupied",
            Self::WrongPhase => "not possible in the present phase",
            Self::Unsupported => "the chip does not support this",
            Self::OutOfRange => "outside what the chip or the board allows",
            Self::NoSuchChip => "no such chip on the chain",
            Self::ChipSilent => "the chip has fallen silent",
            Self::MidstatesMissing => "the chip takes midstates and the job has none",
        })
    }
}

impl core::error::Error for Error {}

/// Why an engine cannot be built.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum ConfigError {
    /// The chip is [`Maturity::Experimental`](crate::Maturity::Experimental) and that was not
    /// accepted.
    Experimental,
    /// No chips, more than the engine has room for, or more than there are addresses.
    ChipCount,
    /// The chips cannot be divided evenly over the voltage domains.
    Domains,
    /// The chip cannot run its UART at this rate from this crystal.
    Baud,
    /// The start or target frequency is out of range, or in the wrong order.
    Frequency,
    /// The version mask is empty or has bits the chip cannot roll.
    VersionMask,
    /// The ticket difficulty is 0.
    TicketDifficulty,
}

impl core::fmt::Display for ConfigError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(match self {
            Self::Experimental => "support for this chip is experimental and was not accepted",
            Self::ChipCount => "unusable number of chips",
            Self::Domains => "chips cannot be divided evenly over the voltage domains",
            Self::Baud => "the chip cannot run its UART at this rate",
            Self::Frequency => "start or target frequency out of range",
            Self::VersionMask => "unusable version mask",
            Self::TicketDifficulty => "ticket difficulty is 0",
        })
    }
}

impl core::error::Error for ConfigError {}

/// Counts of what went wrong on the line.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct LinkCounters {
    /// Replies with a wrong checksum.
    pub bad_checksums: u32,
    /// Received bytes that belong to no intact reply.
    pub dropped_bytes: u32,
    /// Intact replies nobody asked for.
    pub unexpected_replies: u32,
    /// Frames that could not be sent.
    pub failed_transmits: u32,
}

/// A small first-in, first-out queue.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Queue<const N: usize> {
    items: [Option<Event>; N],
}

impl<const N: usize> Queue<N> {
    pub const EMPTY: Self = Self { items: [None; N] };

    pub fn push(&mut self, event: Event) {
        match self.items.iter_mut().find(|slot| slot.is_none()) {
            Some(slot) => *slot = Some(event),
            None => debug_assert!(false, "event queue overflow: {event:?}"),
        }
    }

    pub fn pop(&mut self) -> Option<Event> {
        let first = self.items[0].take();
        self.items.rotate_left(1);
        first
    }

    pub fn is_empty(&self) -> bool {
        self.items[0].is_none()
    }
}

/// Take `reply` apart if it is a register.
pub(crate) const fn register_of(reply: Reply) -> Option<(u8, u8, u32)> {
    match reply {
        Reply::Register {
            chip,
            register,
            value,
        } => Some((chip, register, value)),
        Reply::Nonce(_) => None,
    }
}
