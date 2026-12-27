//! Register addresses and the layouts the engine and the chip tables share.
//!
//! Layouts that changed between chip generations are named by block version, not by chip.

use bitfield_struct::bitfield;

/// Register addresses. The meaning of some of them depends on the chip.
pub mod address {
    #![allow(missing_docs)]
    pub const CHIP_ID: u8 = 0x00;
    /// On the BM1370 the seconds since the reset, the same on all chips.
    pub const HASH_RATE: u8 = 0x04;
    pub const PLL0: u8 = 0x08;
    pub const NONCE_OFFSET: u8 = 0x0c;
    pub const HASH_COUNTING_NUMBER: u8 = 0x10;
    pub const TICKET_MASK: u8 = 0x14;
    pub const MISC_CONTROL: u8 = 0x18;
    pub const MISC_CONTROL_EXT: u8 = 0x19;
    pub const I2C_CONTROL: u8 = 0x1c;
    pub const ORDERED_CLOCK_ENABLE: u8 = 0x20;
    pub const FAST_UART: u8 = 0x28;
    pub const UART_RELAY: u8 = 0x2c;
    pub const CORE_CONTROL: u8 = 0x3c;
    /// The BM1370 does not put core registers here: the cores send them, see
    /// [`Engine::read_cores`](crate::Engine::read_cores).
    pub const CORE_VALUE: u8 = 0x40;
    pub const EXTERNAL_TEMPERATURE: u8 = 0x44;
    pub const ANALOG_MUX: u8 = 0x54;
    pub const IO_DRIVE: u8 = 0x58;
    pub const PLL1: u8 = 0x60;
    pub const PLL3: u8 = 0x68;
    pub const CLOCK_MONITOR: u8 = 0x6c;
    pub const PLL0_DIVIDER: u8 = 0x70;
    pub const ORDERED_CLOCK_CONTROL_0: u8 = 0x80;
    pub const ORDERED_CLOCK_CONTROL_1: u8 = 0x84;
    pub const DOMAIN_COUNTER_0: u8 = 0x88;
    pub const DOMAIN_COUNTER_4: u8 = 0xac;
    pub const HASH_COUNTER: u8 = 0x8c;
    /// Nonces the chip has sent since the reset. Seen on the BM1370: the sum over a chain is the
    /// number that arrived.
    pub const NONCES_SENT: u8 = 0x94;
    pub const VERSION_ROLLING: u8 = 0xa4;
    pub const SOFT_RESET: u8 = 0xa8;
    pub const TEMPERATURE_CONTROL_V1: u8 = 0xb0;
    pub const TEMPERATURE_RESULT_V1: u8 = 0xb4;
    pub const TEMPERATURE_CONTROL_V2: u8 = 0xb2;
    pub const TEMPERATURE_RESULT_V2: u8 = 0xb3;
    pub const ADC_CONTROL_0: u8 = 0xb8;
    pub const ADC_CONTROL_1: u8 = 0xb9;
    pub const ADC_CONTROL_2: u8 = 0xba;
    pub const ADC_CONTROL_3: u8 = 0xbb;
    pub const ADC_RESULT: u8 = 0xbd;
    pub const AUTO_WORK: u8 = 0xc4;
}

/// Core register numbers of the BM1362 and later.
pub mod core_register {
    #![allow(missing_docs)]
    pub const CLOCK_DELAY: u8 = 0;
    pub const CORE_ENABLE: u8 = 2;
    pub const HASH_CLOCK_CONTROL: u8 = 3;
    pub const HASH_CLOCK_COUNTER: u8 = 4;
    pub const TIMING_BORROW_CONTROL: u8 = 5;
    pub const GOLD_TICKETS: u8 = 10;
    pub const CLOCK_SELECT: u8 = 11;
    pub const VERSION_CONTROL: u8 = 13;
    pub const PROCESS_MONITOR_CONTROL: u8 = 15;
    pub const PROCESS_MONITOR_DATA: u8 = 16;
}

/// PLL parameters, the same word on every chip; what the post-divider fields mean is not.
#[bitfield(u32, defmt = cfg(feature = "defmt"))]
#[derive(PartialEq, Eq)]
pub struct PllCode {
    /// Second post divider.
    #[bits(3)]
    pub post2: u8,
    __: bool,
    /// First post divider, not smaller than the second.
    #[bits(3)]
    pub post1: u8,
    __: bool,
    /// Reference divider.
    #[bits(6)]
    pub reference: u8,
    #[bits(2)]
    __: u8,
    /// Feedback divider.
    #[bits(12)]
    pub feedback: u16,
    /// The oscillator runs at 2.4 GHz or more.
    pub vco_high: bool,
    __: bool,
    /// The PLL is on.
    pub enabled: bool,
    /// Read only: the PLL has locked.
    pub locked: bool,
}

/// Access to the registers inside the cores, through [`address::CORE_CONTROL`].
#[bitfield(u32, defmt = cfg(feature = "defmt"))]
#[derive(PartialEq, Eq)]
pub struct CoreControl {
    /// The value to write, or the argument of a read.
    pub value: u8,
    /// The core register.
    #[bits(5)]
    pub register: u8,
    #[bits(2)]
    __: u8,
    /// Write instead of read.
    pub write: bool,
    /// The core, unless `all_cores` is set.
    #[bits(9)]
    pub core: u16,
    #[bits(6)]
    __: u8,
    /// Every core of the chip.
    pub all_cores: bool,
}

impl CoreControl {
    /// Write `value` to `register` of every core.
    ///
    /// ```
    /// # use bm13xx::registers::CoreControl;
    /// assert_eq!(CoreControl::write_all(0x0b, 0).into_bits(), 0x8000_8b00);
    /// ```
    pub const fn write_all(register: u8, value: u8) -> Self {
        Self::new()
            .with_all_cores(true)
            .with_write(true)
            .with_register(register)
            .with_value(value)
    }
}

/// Reply to a core register read on the BM1362 and later.
#[bitfield(u32, defmt = cfg(feature = "defmt"))]
#[derive(PartialEq, Eq)]
pub struct CoreValueV2 {
    /// The value.
    pub value: u16,
    /// The core that answers.
    pub core: u16,
}

/// The relay a chip at the edge of a voltage domain needs at high baud rates.
#[bitfield(u32, defmt = cfg(feature = "defmt"))]
#[derive(PartialEq, Eq)]
pub struct UartRelay {
    /// Relay commands.
    pub commands: bool,
    /// Relay replies.
    pub replies: bool,
    #[bits(14)]
    __: u16,
    /// Gap in bit times.
    pub gap: u16,
}

/// Ordered clock monitor.
#[bitfield(u32, defmt = cfg(feature = "defmt"))]
#[derive(PartialEq, Eq)]
pub struct ClockMonitor {
    /// Periods of the hash clock during 256 periods of the crystal.
    pub count: u16,
    /// The count is complete.
    pub ready: bool,
    #[bits(15)]
    __: u16,
}

/// The ticket mask that lets through hashes of at least `difficulty`, rounded down to a power of
/// two. Each byte has its bits in reverse order.
///
/// ```
/// # use bm13xx::registers::ticket_mask;
/// assert_eq!(ticket_mask(64), 0x0000_00fc);
/// assert_eq!(ticket_mask(256), 0x0000_00ff);
/// assert_eq!(ticket_mask(2048), 0x0000_e0ff);
/// ```
pub const fn ticket_mask(difficulty: u32) -> u32 {
    if difficulty == 0 {
        return 0;
    }
    let mask = (1u32 << difficulty.ilog2()) - 1;
    mask.reverse_bits().swap_bytes()
}

/// The difficulty a ticket mask stands for, `None` if it is not a mask of the lowest bits.
///
/// ```
/// # use bm13xx::registers::ticket_difficulty;
/// assert_eq!(ticket_difficulty(0x0000_e0ff), Some(2048));
/// assert_eq!(ticket_difficulty(0x0000_0001), None);
/// ```
pub const fn ticket_difficulty(mask: u32) -> Option<u32> {
    let low = mask.swap_bytes().reverse_bits();
    match low.checked_add(1) {
        Some(difficulty) if difficulty.is_power_of_two() => Some(difficulty),
        _ => None,
    }
}
