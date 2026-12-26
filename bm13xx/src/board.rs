//! What the caller knows about the board, and how it wants the chain to run.

use crate::units::{Hertz, MS};

/// What to do if fewer chips answer than the board has.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum CountPolicy {
    /// Fail the bring-up.
    Exact,
    /// Run those that answer, if there is at least one. Addresses stay as for the full chain.
    AcceptFewer,
}

/// Values for register 0x58.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct IoDrive {
    /// For all chips.
    pub normal: u32,
    /// For the last chip of each voltage domain, if it differs.
    pub domain_end: Option<u32>,
}

/// UART relays at the edges of the voltage domains.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum RelayRule {
    /// Not used.
    None,
    /// First and last chip of each domain, with a gap of
    /// `chips per domain * (domains - domain) + 14` bit times, domain 0 next to the host.
    DomainEdges,
}

/// How long reset is held, and how long the chips need after it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct ResetTiming {
    /// Microseconds with reset asserted.
    pub low_us: u32,
    /// Microseconds from release to the first command.
    pub high_us: u32,
}

impl Default for ResetTiming {
    /// A quarter of a second each, long for every board seen so far.
    fn default() -> Self {
        Self {
            low_us: 250 * MS,
            high_us: 250 * MS,
        }
    }
}

/// The board. There are no defaults for what only its designer can know.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Board {
    /// Chips on the chain.
    pub chips: u16,
    /// Voltage domains, each with the same number of chips.
    pub domains: u16,
    /// Crystal.
    pub crystal: Hertz,
    /// Baud rate the chips have after a reset, 115,200 with a 25 MHz crystal.
    pub reset_baud: u32,
    /// Baud rate to work at.
    pub baud: u32,
    /// Drive strength.
    pub io_drive: IoDrive,
    /// UART relays.
    pub relay: RelayRule,
    /// Clock delay of the cores.
    pub clock_delay: u8,
    /// Value of the analog multiplexer register 0x54, which selects what the chip puts on its
    /// analog pin.
    pub analog_mux: u32,
    /// Lowest and highest core clock this board can power and cool.
    pub frequency: (Hertz, Hertz),
    /// If chips are missing.
    pub count: CountPolicy,
    /// Reset pulse.
    pub reset: ResetTiming,
}

/// How to run the chain. Everything in it but the start frequency can be changed later.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Operating {
    /// Low frequency at which cores can be restarted. Bring-up ramps through it.
    pub start: Hertz,
    /// Frequency bring-up ends at.
    pub target: Hertz,
    /// Version bits to roll. Ignored by chips that cannot.
    pub version_mask: u32,
    /// Difficulty from which on a nonce is reported.
    pub ticket_difficulty: u32,
}
