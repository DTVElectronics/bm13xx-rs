//! BM1370.
//!
//! Sequences follow captures of the stock firmware of the S21 Pro and S21 XP as recorded in
//! `bm1370` at commit 69e5eb8. Settle times after frequency steps come from a driver that runs
//! boards with this chip; the captures use 400 ms.

use super::blocks;
use crate::pll::{PllRules, PostDivider, SettleTable};
use crate::registers::{address, core_register};
use crate::spec::*;
use crate::sweep::{Slice, SweepRules};
use crate::telemetry::{CoreAccess, CountWindow, Telemetry};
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
        Value::Const(0x0007_01f0),
        10 * MS,
    ),
    write(
        Target::This,
        address::MISC_CONTROL,
        Value::NonceReporting,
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
    write(
        Target::All,
        address::SOFT_RESET,
        Value::Const(0x0007_0000),
        0,
    ),
    write(
        Target::All,
        address::MISC_CONTROL,
        Value::NonceReporting,
        100 * MS,
    ),
    Step::ChainInactive { settle_us: 30 * MS },
    Step::AssignAddresses { settle_us: 10 * MS },
    Step::Wait {
        settle_us: 100 * MS,
    },
    core(
        Target::All,
        core_register::CLOCK_SELECT,
        CoreInput::Const(0x00),
    ),
    core(
        Target::All,
        core_register::CLOCK_DELAY,
        CoreInput::ClockDelay,
    ),
    write(
        Target::All,
        address::TICKET_MASK,
        Value::TicketMask,
        10 * MS,
    ),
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
    Step::ChangeBaud {
        settle_us: 200 * MS,
    },
    Step::PerChip(CORE_RESTART),
    write(
        Target::All,
        address::ADC_CONTROL_1,
        Value::Const(0x4480),
        20 * MS,
    ),
    write(Target::All, address::ANALOG_MUX, Value::AnalogMux, 100 * MS),
    write(
        Target::All,
        address::ADC_CONTROL_1,
        Value::Const(0x4480),
        20 * MS,
    ),
    core(
        Target::All,
        core_register::VERSION_CONTROL,
        CoreInput::Const(0xee),
    ),
    write(Target::All, address::PLL0_DIVIDER, Value::Const(0), 2 * MS),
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
    name: "BM1370",
    ids: &[0x1370],
    maturity: Maturity::Experimental,
    geometry: Geometry {
        cores: 128,
        small_cores_per_core: 16,
        short_cores: &[(15, 12), (127, 12)],
        address_bits: 8,
        max_stride: 127,
        even_addresses: true,
    },
    pll: PllRules {
        register: address::PLL0,
        feedback: (160, 239),
        vco: (Hertz::mhz(2000), Hertz::mhz(3200)),
        post: PostDivider::MinusOne,
        max_step: Hertz::khz(6250),
        settle: SettleTable {
            down_us: 100 * MS,
            up_us: 400 * MS,
            high: Hertz::mhz(550),
            up_high_us: 2_700 * MS,
        },
    },
    uart: UartClock::FastUartWithPll1 {
        crystal: 0x0130_0000,
        pll: 0x8450_0000,
        pll_code: blocks::PLL1_2400_MHZ,
        pll_base: 50_000_000,
        pll_writes: 1,
    },
    rolling: Some(blocks::ROLLING),
    jobs: JobRules {
        format: JobFormat::Header { length: 0x36 },
        slots: 16,
        shift: 3,
        low_bits: 4,
    },
    nonce: NonceLayout::EqualShare,
    sweep: SweepRules::HashCounting {
        slice: Slice::EqualShare,
        core_slots: 128,
        percent: 80,
        trim: 100,
        subtract: 800,
        min: 2800,
        overrun: 134,
    },
    soft_reset: Some(address::SOFT_RESET),
    report_gate: Some(ReportGate {
        open: 0xf000_c100,
        closed: 0x0000_c100,
    }),
    settings: &[
        blocks::HASH_FREQUENCY,
        blocks::nonce_reporting(0xf000_0000),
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
        domain_counters: &[0x88, 0x89, 0x8a, 0x8b],
        clock_monitor: Some(address::CLOCK_MONITOR),
        programs: &blocks::ADC_1000_MV,
        cores: Some(CoreAccess {
            gate: 0x0f0f_0000,
            window: CountWindow::Fixed(4),
        }),
        i2c: None,
    },
}
.checked();
