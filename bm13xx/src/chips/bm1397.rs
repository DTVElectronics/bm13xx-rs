//! BM1397.
//!
//! The odd one out: it takes midstates instead of rolling the version, its baud rate divider sits in
//! register 0x18, and its core clock has another divider behind the PLL. Sequences follow `bm1397` at
//! commit 69e5eb8.
use super::blocks;
use crate::pll::{PllRules, PostDivider, SettleTable};
use crate::registers::{address, core_register};
use crate::spec::*;
use crate::sweep::SweepRules;
use crate::telemetry::{I2cMaster, Telemetry};
use crate::uart::UartClock;
use crate::units::{Hertz, MS};

const fn write(to: Target, register: u8, value: Value, settle_us: u32) -> Step {
    Step::Write {
        to,
        register,
        value,
        settle_us,
    }
}

const fn core(to: Target, register: u8, value: CoreInput) -> Step {
    Step::WriteCore {
        to,
        register,
        value,
        settle_us: 10 * MS,
    }
}

const BRING_UP: &[Step] = &[
    Step::CountChips,
    Step::Wait {
        settle_us: 150 * MS,
    },
    Step::ChainInactive { settle_us: 2 * MS },
    Step::ChainInactive { settle_us: 2 * MS },
    Step::ChainInactive { settle_us: 30 * MS },
    Step::AssignAddresses { settle_us: 10 * MS },
    Step::Wait {
        settle_us: 100 * MS,
    },
    write(
        Target::All,
        address::ORDERED_CLOCK_CONTROL_0,
        Value::Const(0),
        0,
    ),
    write(
        Target::All,
        address::ORDERED_CLOCK_CONTROL_1,
        Value::Const(0),
        100 * MS,
    ),
    write(
        Target::All,
        address::ORDERED_CLOCK_ENABLE,
        Value::Const(0),
        100 * MS,
    ),
    write(
        Target::All,
        address::ORDERED_CLOCK_ENABLE,
        Value::Const(0xff),
        10 * MS,
    ),
    core(
        Target::All,
        core_register::CLOCK_DELAY,
        CoreInput::ClockDelay,
    ),
    core(
        Target::Exceptions,
        core_register::CLOCK_DELAY,
        CoreInput::ClockDelay,
    ),
    write(
        Target::All,
        address::TICKET_MASK,
        Value::TicketMask,
        10 * MS,
    ),
    Step::ChangeBaud {
        settle_us: 200 * MS,
    },
    // Not in the captures. The ramp asks nobody, because the frequency before it is set.
    Step::CheckAddresses,
    // The captures write these two the other way round. After a reset the PLL runs at 400 MHz with a
    // divider of 8 behind it, so that would take the cores from 50 to 400 MHz for a moment.
    Step::PresetFrequency,
    write(
        Target::All,
        address::PLL0_DIVIDER,
        Value::Const(0x0f0f_0f00),
        10 * MS,
    ),
    Step::Ramp,
];

pub static SPEC: ChipSpec = ChipSpec {
    name: "BM1397",
    ids: &[0x1397],
    maturity: Maturity::Experimental,
    geometry: Geometry {
        cores: 168,
        small_cores_per_core: 4,
        short_cores: &[],
        address_bits: 8,
        max_stride: 255,
        even_addresses: false,
    },
    pll: PllRules {
        register: address::PLL0,
        feedback: (60, 200),
        vco: (Hertz::mhz(2000), Hertz::mhz(3200)),
        post: PostDivider::Plain,
        max_step: Hertz::khz(6250),
        settle: SettleTable::constant(100 * MS),
    },
    uart: UartClock::MiscWithPll3 { misc: 0x2001 },
    rolling: None,
    jobs: JobRules {
        format: JobFormat::Midstates,
        slots: 32,
        shift: 2,
        low_bits: 2,
    },
    // Two readings of the captures exist; this one agrees with the only driver that has corrected
    // itself on this point. Not proven.
    nonce: NonceLayout::AddressLow,
    sweep: SweepRules::AddressSpan { bits: 16 },
    soft_reset: None,
    report_gate: None,
    settings: &[
        blocks::HASH_FREQUENCY,
        blocks::clock_delay(Effect::BringUp),
        blocks::TICKET_MASK,
    ],
    bring_up: BRING_UP,
    core_restart: &[],
    telemetry: Telemetry {
        i2c: Some(I2cMaster {
            register: address::I2C_CONTROL,
            pins: 0x4030,
        }),
        ..Telemetry::NONE
    },
}
.checked();
