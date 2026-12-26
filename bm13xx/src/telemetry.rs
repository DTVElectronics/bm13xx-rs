//! What a chip can measure, described as data.

use crate::units::Hertz;

/// A measurement to ask one chip for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Measurement {
    /// Temperature of the die.
    DieTemperature,
    /// One of the supply voltages of the die, numbered from 0.
    SupplyVoltage(u8),
    /// Hashes done by the chip.
    HashCounter,
    /// Hashes done by each hash domain of the chip; one reading per domain.
    DomainCounters,
    /// Frequency of the hash clock, counted against the crystal.
    HashClock,
    /// Whether the core PLL has locked.
    PllLock,
}

/// A measured value.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Reading {
    /// In thousandths of a degree Celsius.
    DieTemperature(i32),
    /// Supply voltage.
    SupplyVoltage {
        /// Which supply.
        channel: u8,
        /// In microvolts.
        microvolts: i32,
    },
    /// In units of 2^32 hashes. Wraps around.
    HashCounter(u32),
    /// In units of 2^32 hashes. Wraps around.
    DomainCounter {
        /// Which hash domain.
        domain: u8,
        /// The count.
        count: u32,
    },
    /// Measured hash clock.
    HashClock(Hertz),
    /// Whether the core PLL has locked.
    PllLock(bool),
}

/// Sums of what a [`Program`] sampled, in two groups.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Samples {
    /// Sum of each group.
    pub sum: [u32; 2],
    /// Samples in each group.
    pub count: [u8; 2],
}

impl Samples {
    /// Mean of a group, `None` if it is empty.
    pub fn mean(&self, group: usize) -> Option<u32> {
        self.sum[group].checked_div(self.count[group] as u32)
    }

    pub(crate) fn add(&mut self, group: u8, value: u32) {
        let group = (group & 1) as usize;
        self.sum[group] = self.sum[group].saturating_add(value);
        self.count[group] = self.count[group].saturating_add(1);
    }
}

/// One step of a [`Program`]. Waits are in microseconds.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum ProgramStep {
    /// Write a register of the chip.
    Write {
        /// The register.
        register: u8,
        /// The value.
        value: u32,
        /// Wait after it.
        settle_us: u32,
    },
    /// Read a register and add bits of it to a group.
    Sample {
        /// The register.
        register: u8,
        /// Lowest of the bits that count.
        shift: u8,
        /// How many bits count.
        bits: u8,
        /// Bits that must all be set for the sample to be valid.
        ready: u32,
        /// 0 or 1.
        group: u8,
        /// Do not use the first sample when repeated.
        skip_first: bool,
    },
    /// Run steps several times. Does not nest.
    Repeat {
        /// How often.
        times: u8,
        /// The steps.
        #[cfg_attr(feature = "defmt", defmt(Debug2Format))]
        steps: &'static [ProgramStep],
    },
}

/// A measurement that takes several register accesses.
#[derive(Debug, Clone, Copy)]
pub struct Program {
    /// What it measures.
    pub measurement: Measurement,
    /// The steps.
    pub steps: &'static [ProgramStep],
    /// Turn the samples into a reading.
    pub convert: fn(&Samples) -> Option<Reading>,
}

/// Something to read from every core of a chip.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum CoreProbe {
    /// Clock of each core, counted against the crystal; see
    /// [`Engine::core_clock`](crate::Engine::core_clock).
    HashClock,
    /// One of the four process monitors: delay chains of low, standard and high threshold
    /// transistors, and of a critical path.
    ProcessMonitor(u8),
    /// Hits at difficulty 1 since the reset, whether or not the ticket mask let them through.
    GoldTickets,
    /// Any core register.
    Register(u8),
}

/// For how many periods of the crystal a core counts its clock and its process monitors.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum CountWindow {
    /// Always this many.
    Fixed(u8),
    /// Bits 28:27 of register 0x28 say how many: 4, 4, 8 or 16. The baud rate is in the same
    /// register.
    FastUart,
}

impl CountWindow {
    /// The number of periods while register 0x28 holds `fast_uart`.
    pub const fn periods(self, fast_uart: u32) -> u8 {
        match self {
            Self::Fixed(periods) => periods,
            Self::FastUart => match (fast_uart >> 27) & 3 {
                2 => 8,
                3 => 16,
                _ => 4,
            },
        }
    }
}

/// Reading the registers inside the cores.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct CoreAccess {
    /// Bits of register 0x18 that let the cores answer, 0 if they always do.
    pub gate: u32,
    /// How long a core counts.
    pub window: CountWindow,
}

/// An I2C master inside the chip, for a temperature sensor next to it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct I2cMaster {
    /// Its register.
    pub register: u8,
    /// Bits to set in register 0x18 so that the pins carry I2C.
    pub pins: u32,
}

/// What a chip can measure.
#[derive(Debug, Clone, Copy)]
pub struct Telemetry {
    /// Counter of hashes of the whole chip.
    pub hash_counter: Option<u8>,
    /// Counters of the hash domains.
    pub domain_counters: &'static [u8],
    /// Register that counts the hash clock during 256 crystal periods.
    pub clock_monitor: Option<u8>,
    /// Measurements that need more than one read.
    pub programs: &'static [Program],
    /// Core registers, if the cores can answer.
    pub cores: Option<CoreAccess>,
    /// I2C master.
    pub i2c: Option<I2cMaster>,
}

impl Telemetry {
    /// Nothing.
    pub const NONE: Self = Self {
        hash_counter: None,
        domain_counters: &[],
        clock_monitor: None,
        programs: &[],
        cores: None,
        i2c: None,
    };

    pub(crate) fn program(&self, measurement: Measurement) -> Option<&'static Program> {
        self.programs.iter().find(|p| p.measurement == measurement)
    }
}
