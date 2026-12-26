//! BM1362.
//!
//! Sequences follow captures of the stock firmware of the S19j Pro as recorded in `bm1362` at
//! commit 69e5eb8.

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
        Value::Const(0x0000_0002),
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
        core_register::TIMING_BORROW_CONTROL,
        CoreInput::Const(0x40),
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
    write(Target::All, address::SOFT_RESET, Value::Const(0), MS),
    write(
        Target::All,
        address::MISC_CONTROL,
        Value::NonceReporting,
        200 * MS,
    ),
    Step::ChainInactive { settle_us: 30 * MS },
    Step::AssignAddresses { settle_us: 10 * MS },
    Step::Wait {
        settle_us: 100 * MS,
    },
    core(
        Target::All,
        core_register::TIMING_BORROW_CONTROL,
        CoreInput::Const(0x40),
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
    write(Target::All, address::ANALOG_MUX, Value::AnalogMux, 0),
    write(Target::All, address::IO_DRIVE, Value::IoDrive, 10 * MS),
    write(
        Target::Exceptions,
        address::IO_DRIVE,
        Value::IoDrive,
        10 * MS,
    ),
    Step::ChangeBaud {
        settle_us: 200 * MS,
    },
    Step::PerChip(CORE_RESTART),
    Step::Ramp,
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
    name: "BM1362",
    ids: &[0x1362],
    maturity: Maturity::Experimental,
    geometry: Geometry {
        cores: 65,
        small_cores_per_core: 8,
        short_cores: &[(4, 5), (64, 5)],
        address_bits: 8,
        max_stride: 126,
        even_addresses: true,
    },
    pll: PllRules {
        register: address::PLL0,
        feedback: (16, 250),
        vco: (Hertz::mhz(2000), Hertz::mhz(3200)),
        post: PostDivider::MinusOne,
        max_step: Hertz::khz(6250),
        settle: SettleTable::constant(300 * MS),
    },
    uart: UartClock::FastUartWithPll1 {
        crystal: 0x1130_0000,
        pll: 0x8450_0000,
        pll_code: blocks::PLL1_2400_MHZ,
        pll_base: 50_000_000,
        pll_writes: 2,
    },
    rolling: Some(blocks::ROLLING),
    jobs: JobRules {
        format: JobFormat::Header { length: 0x36 },
        slots: 16,
        shift: 3,
        low_bits: 3,
    },
    nonce: NonceLayout::AddressHigh,
    sweep: SweepRules::HashCounting {
        slice: Slice::AddressStride {
            shift: 24,
            max_stride: 255,
        },
        core_slots: 128,
        percent: 80,
        trim: 100,
        subtract: 0,
        min: 1,
        overrun: 67,
    },
    soft_reset: Some(address::SOFT_RESET),
    report_gate: Some(ReportGate {
        open: 0xb000_c100,
        closed: 0x0000_c100,
    }),
    settings: &[
        blocks::HASH_FREQUENCY,
        blocks::nonce_reporting(0xb000_0000),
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
        domain_counters: &[],
        clock_monitor: Some(address::CLOCK_MONITOR),
        programs: &[],
        cores: Some(CoreAccess {
            gate: 0,
            window: CountWindow::FastUart,
        }),
        i2c: None,
    },
}
.checked();
