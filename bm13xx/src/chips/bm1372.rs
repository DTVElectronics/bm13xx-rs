//! BM1372 and BM1373.
//!
//! Sequences follow `bm1372` at commit 69e5eb8. How a nonce names its core and chip is not known.

use super::blocks;
use crate::pll::{PllRules, PostDivider, SettleTable};
use crate::registers::{address, core_register};
use crate::spec::*;
use crate::sweep::{Slice, SweepRules};
use crate::telemetry::Telemetry;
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

/// Resets the cores of one chip and sets them up again.
const CORE_RESTART: &[Step] = &[
    write(
        Target::This,
        address::SOFT_RESET,
        Value::Const(0xf007_01f0),
        20 * MS,
    ),
    write(
        Target::This,
        address::MISC_CONTROL,
        Value::NonceReporting,
        10 * MS,
    ),
    write(
        Target::This,
        address::MISC_CONTROL_EXT,
        Value::Const(0),
        10 * MS,
    ),
    core(
        Target::This,
        core_register::CLOCK_SELECT,
        CoreInput::Const(0x00),
    ),
    core(
        Target::This,
        core_register::CLOCK_DELAY,
        CoreInput::ClockDelay,
    ),
    core(
        Target::This,
        core_register::CORE_ENABLE,
        CoreInput::Const(0xaa),
    ),
];

const BRING_UP: &[Step] = &[
    Step::CountChips,
    Step::Wait {
        settle_us: 150 * MS,
    },
    Step::ChainInactive { settle_us: 30 * MS },
    Step::AssignAddresses { settle_us: 10 * MS },
    Step::Wait {
        settle_us: 100 * MS,
    },
    core(
        Target::All,
        core_register::VERSION_CONTROL,
        CoreInput::Const(0x04),
    ),
    write(
        Target::All,
        address::TICKET_MASK,
        Value::TicketMask,
        10 * MS,
    ),
    write(Target::All, address::ANALOG_MUX, Value::AnalogMux, 0),
    write(Target::All, address::IO_DRIVE, Value::IoDrive, 0),
    write(Target::Exceptions, address::IO_DRIVE, Value::IoDrive, 0),
    write(Target::All, address::PLL3, Value::Const(0x5aa5_5aa5), 0),
    write(
        Target::DomainEdges,
        address::UART_RELAY,
        Value::UartRelay,
        0,
    ),
    Step::Wait {
        settle_us: 200 * MS,
    },
    write(Target::All, address::AUTO_WORK, Value::Const(0), 0),
    Step::ChangeBaud {
        settle_us: 200 * MS,
    },
    Step::PerChip(CORE_RESTART),
    Step::Ramp,
    write(Target::Each, address::NONCE_OFFSET, Value::NonceOffset, 0),
    write(
        Target::All,
        address::HASH_COUNTING_NUMBER,
        Value::HashCountingNumber,
        MS,
    ),
    write(
        Target::All,
        address::VERSION_ROLLING,
        Value::VersionRolling,
        100 * MS,
    ),
];

pub static SPEC: ChipSpec = ChipSpec {
    name: "BM1372",
    ids: &[0x1372, 0x1373],
    maturity: Maturity::Experimental,
    geometry: Geometry {
        cores: 432,
        small_cores_per_core: 16,
        short_cores: &[(26, 12), (431, 12)],
        address_bits: 7,
        max_stride: 16,
        even_addresses: false,
    },
    pll: PllRules {
        register: address::PLL0,
        feedback: (160, 239),
        vco: (Hertz::mhz(2000), Hertz::mhz(3200)),
        post: PostDivider::MinusOne,
        max_step: Hertz::khz(6250),
        settle: SettleTable::constant(400 * MS),
    },
    uart: UartClock::FastUartCrystal { base: 0x8000_0000 },
    rolling: Some(blocks::ROLLING),
    jobs: JobRules {
        format: JobFormat::Header { length: 0x36 },
        slots: 16,
        shift: 3,
        low_bits: 4,
    },
    nonce: NonceLayout::Undetermined,
    sweep: SweepRules::HashCounting {
        slice: Slice::AddressStride {
            shift: 25,
            max_stride: 3,
        },
        core_slots: 512,
        percent: 100,
        trim: 85,
        subtract: 0,
        min: 1,
        overrun: 134,
    },
    soft_reset: Some(address::SOFT_RESET),
    report_gate: Some(ReportGate {
        open: 0xff00_c100,
        closed: 0x0000_c100,
    }),
    settings: &[
        blocks::HASH_FREQUENCY,
        blocks::nonce_reporting(0xff00_0000),
        blocks::clock_delay(Effect::CoreRestart),
        blocks::IO_DRIVE,
        blocks::TICKET_MASK,
        blocks::VERSION_MASK,
        blocks::HASH_COUNTING_NUMBER,
    ],
    bring_up: BRING_UP,
    core_restart: CORE_RESTART,
    telemetry: Telemetry {
        hash_counter: Some(address::HASH_COUNTER),
        domain_counters: &[0x88, 0x89, 0x8a, 0x8b, 0xac, 0xad, 0xae, 0xaf],
        clock_monitor: Some(address::CLOCK_MONITOR),
        programs: &blocks::SENSOR_V2_ADC_600_MV,
        cores: None,
        i2c: None,
    },
}
.checked();
