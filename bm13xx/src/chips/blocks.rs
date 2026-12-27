//! Hardware blocks that several chips have, named by block version.

#![allow(dead_code)] // Depends on which chips are switched on.

use crate::registers::{address, core_register};
use crate::spec::{Effect, Place, RollingRules, Scope, Setting, SettingRule};
use crate::telemetry::{Measurement, Program, ProgramStep, Reading, Samples};
use crate::units::MS;

const ALL_BITS: u32 = u32::MAX;

const fn rule(
    setting: Setting,
    place: Place,
    scope: Scope,
    effect: Effect,
    compare: u32,
) -> SettingRule {
    SettingRule {
        setting,
        place,
        scope,
        effect,
        compare,
    }
}

/// Core clock in PLL0. The lock bit is status.
pub const HASH_FREQUENCY: SettingRule = rule(
    Setting::HashFrequency,
    Place::Register(address::PLL0),
    Scope::Chip,
    Effect::Running,
    0x7fff_ffff,
);

/// Gate for nonce reports in the top bits of register 0x18; `mask` covers one bit per group of
/// cores. The other bits of the register do something else.
pub const fn nonce_reporting(mask: u32) -> SettingRule {
    rule(
        Setting::NonceReporting,
        Place::Register(address::MISC_CONTROL),
        Scope::Chip,
        Effect::Running,
        mask,
    )
}

/// Clock delay in core register 0. Every sequence seen writes it only around a core reset.
pub const fn clock_delay(effect: Effect) -> SettingRule {
    rule(
        Setting::ClockDelay,
        Place::Core(core_register::CLOCK_DELAY),
        Scope::Chip,
        effect,
        0xff,
    )
}

/// Drive strength. Every sequence seen writes it only during bring-up.
pub const IO_DRIVE: SettingRule = rule(
    Setting::IoDrive,
    Place::Register(address::IO_DRIVE),
    Scope::Chip,
    Effect::BringUp,
    ALL_BITS,
);

/// Ticket mask. Only ever seen written to all chips.
pub const TICKET_MASK: SettingRule = rule(
    Setting::TicketMask,
    Place::Register(address::TICKET_MASK),
    Scope::Chain,
    Effect::Running,
    ALL_BITS,
);

/// Version rolling. The top half does not read back as written: 0x9000 becomes 0x8000.
pub const VERSION_MASK: SettingRule = rule(
    Setting::VersionMask,
    Place::Register(address::VERSION_ROLLING),
    Scope::Chain,
    Effect::Running,
    0xffff,
);

/// Hash counting number.
pub const HASH_COUNTING_NUMBER: SettingRule = rule(
    Setting::HashCountingNumber,
    Place::Register(address::HASH_COUNTING_NUMBER),
    Scope::Chain,
    Effect::Running,
    ALL_BITS,
);

/// Version rolling as every chip since the BM1362 does it.
pub const ROLLING: RollingRules = RollingRules {
    register: address::VERSION_ROLLING,
    enable: 0x9000_0000,
    mask: 0x1fff_e000,
};

/// PLL1 code for a 2.4 GHz oscillator, the UART clock above 3.125 Mbaud.
pub const PLL1_2400_MHZ: u32 = 0x5060_0111;

const fn write(register: u8, value: u32, settle_us: u32) -> ProgramStep {
    ProgramStep::Write {
        register,
        value,
        settle_us,
    }
}

// ---------------------------------------------------------------------------------------------
// Temperature sensor block
// ---------------------------------------------------------------------------------------------

/// Reads the result register of the temperature sensor: value, type and error flag, once the
/// result is there.
const fn sensor_result(register: u8) -> ProgramStep {
    ProgramStep::Sample {
        register,
        shift: 0,
        bits: 31,
        ready: 1 << 31,
        group: 0,
        skip_first: false,
    }
}

/// Temperature sensor with its registers at 0xB0 and 0xB4.
const SENSOR_V1: Program = Program {
    measurement: Measurement::DieTemperature,
    steps: &[
        write(address::TEMPERATURE_CONTROL_V1, 0x0002_0000, 10 * MS),
        write(address::TEMPERATURE_CONTROL_V1, 0x0102_0000, 10 * MS),
        write(address::TEMPERATURE_CONTROL_V1, 0x1002_0000, 10 * MS),
        sensor_result(address::TEMPERATURE_RESULT_V1),
        write(address::TEMPERATURE_CONTROL_V1, 0x8000_0000, 0),
    ],
    convert: sensor_v1_temperature,
};

/// Temperature sensor with its registers at 0xB2 and 0xB3.
const SENSOR_V2: Program = Program {
    measurement: Measurement::DieTemperature,
    steps: &[
        write(address::TEMPERATURE_CONTROL_V2, 0x4002_0000, 10 * MS),
        write(address::TEMPERATURE_CONTROL_V2, 0x6002_0000, 10 * MS),
        write(address::TEMPERATURE_CONTROL_V2, 0x6102_0000, 10 * MS),
        write(address::TEMPERATURE_CONTROL_V2, 0x7002_0000, 10 * MS),
        sensor_result(address::TEMPERATURE_RESULT_V2),
    ],
    convert: sensor_v2_temperature,
};

/// Degrees = output * 0.171342 - 299.5144
fn sensor_v1_temperature(samples: &Samples) -> Option<Reading> {
    let millidegrees = sensor_output(samples)? * 171_342 / 1000 - 299_514;
    Some(Reading::DieTemperature(millidegrees as i32))
}

/// Degrees = output * 683.254 / 4096 - 289.18
fn sensor_v2_temperature(samples: &Samples) -> Option<Reading> {
    let millidegrees = sensor_output(samples)? * 683_254 / 4096 - 289_180;
    Some(Reading::DieTemperature(millidegrees as i32))
}

/// What the sensor measured, unless it reports an error.
fn sensor_output(samples: &Samples) -> Option<i64> {
    const ERROR: u32 = 1 << 30;
    let result = samples.mean(0)?;
    (result & ERROR == 0).then_some((result & 0xffff) as i64)
}

// ---------------------------------------------------------------------------------------------
// ADC block
// ---------------------------------------------------------------------------------------------

/// Value of ADC control register 1 after a reset. Put back after every measurement: left at the
/// value a measurement needs, it is reported to disturb later ones.
const ADC_IDLE: ProgramStep = write(address::ADC_CONTROL_1, 0x4480, 0);
const ADC_CONTROL_2: u32 = 0x0004_0010;
const ADC_CONTROL_3: u32 = 0x0334_0e80;

const fn adc_sample(shift: u8, group: u8, ready: u32) -> ProgramStep {
    ProgramStep::Sample {
        register: address::ADC_RESULT,
        shift,
        bits: 15,
        ready,
        group,
        skip_first: true,
    }
}

/// Die temperature from two series of ADC conversions.
const ADC_TEMPERATURE: Program = Program {
    measurement: Measurement::DieTemperature,
    steps: &[
        write(address::ADC_CONTROL_0, 0x238c_000d, 0),
        write(address::ADC_CONTROL_2, ADC_CONTROL_2, 0),
        write(address::ADC_CONTROL_3, ADC_CONTROL_3, 20 * MS),
        ProgramStep::Repeat {
            times: 21,
            steps: &[
                write(address::ADC_CONTROL_0, 0x23ac_000d, 0),
                write(address::ADC_CONTROL_1, 0x3f41_41af, 60 * MS),
                adc_sample(0, 0, 0),
            ],
        },
        write(address::ADC_CONTROL_0, 0x238c_e00d, 0),
        write(address::ADC_CONTROL_1, 0x3f01_41af, 0),
        write(address::ADC_CONTROL_2, ADC_CONTROL_2, 0),
        write(address::ADC_CONTROL_3, ADC_CONTROL_3, 20 * MS),
        ProgramStep::Repeat {
            times: 21,
            steps: &[
                write(address::ADC_CONTROL_0, 0x23ac_e00d, 0),
                write(address::ADC_CONTROL_1, 0x3f41_41af, 60 * MS),
                adc_sample(16, 1, 0),
            ],
        },
        ADC_IDLE,
    ],
    convert: adc_temperature,
};

/// With `a` and `b` the means of the two series, code = a + 16384 - (a + b) / 2 and
/// degrees = code * 0.0309 - 769.25.
///
/// Some chips give no usable samples: on a board of 8 BM1370 two gave the ends of the scale and one
/// a constant value, which would be 240 and -245 degrees. That is no reading.
fn adc_temperature(samples: &Samples) -> Option<Reading> {
    let (a, b) = (samples.mean(0)? as i64, samples.mean(1)? as i64);
    let code = a + 16_384 - ((a + b) >> 1);
    let millidegrees = (code * 309 / 10 - 769_250) as i32;
    (-40_000..=150_000)
        .contains(&millidegrees)
        .then_some(Reading::DieTemperature(millidegrees))
}

/// Selector of each supply in ADC control register 0.
const SELECTORS: [u32; 4] = [1, 2, 4, 5];

/// The steps that measure supply `channel`.
macro_rules! supply_steps {
    ($channel:literal, $setup:literal, $control:literal, $start:literal) => {
        &[
            write(
                address::ADC_CONTROL_0,
                $setup | SELECTORS[$channel] << 13,
                0,
            ),
            write(address::ADC_CONTROL_1, $control, 0),
            write(address::ADC_CONTROL_2, ADC_CONTROL_2, 0),
            write(address::ADC_CONTROL_3, ADC_CONTROL_3, 0),
            ProgramStep::Repeat {
                times: 10,
                steps: &[
                    write(
                        address::ADC_CONTROL_0,
                        $start | SELECTORS[$channel] << 13,
                        60 * MS,
                    ),
                    adc_sample(0, 0, 1 << 31),
                ],
            },
            ADC_IDLE,
        ]
    };
}

macro_rules! supply {
    ($channel:literal, $setup:literal, $control:literal, $start:literal, $scale_mv:literal) => {
        Program {
            measurement: Measurement::SupplyVoltage($channel),
            steps: supply_steps!($channel, $setup, $control, $start),
            convert: |samples| supply_voltage(samples, $channel, $scale_mv),
        }
    };
}

/// Volts = k * scale * (mean / 16384 - 1), k = 1 for the first two supplies and 2 for the others.
fn supply_voltage(samples: &Samples, channel: u8, scale_mv: i64) -> Option<Reading> {
    let count = samples.count[0] as i64;
    let k = if channel < 2 { 1 } else { 2 };
    let above = samples.sum[0] as i64 - 16_384 * count;
    let microvolts = (above * scale_mv * 1000 * k).checked_div(16_384 * count)? as i32;
    Some(Reading::SupplyVoltage {
        channel,
        microvolts,
    })
}

/// Temperature and supplies through an ADC with a range of 1 V.
pub static ADC_1000_MV: [Program; 5] = [
    ADC_TEMPERATURE,
    supply!(0, 0x230c_030d, 0x3f01_4381, 0x232c_030d, 1000),
    supply!(1, 0x230c_030d, 0x3f01_4381, 0x232c_030d, 1000),
    supply!(2, 0x230c_030d, 0x3f01_4381, 0x232c_030d, 1000),
    supply!(3, 0x230c_030d, 0x3f01_4381, 0x232c_030d, 1000),
];

/// Temperature from the sensor block, supplies through an ADC with a range of 0.6 V.
pub static SENSOR_V2_ADC_600_MV: [Program; 5] = [
    SENSOR_V2,
    supply!(0, 0x230c_000d, 0x3f01_4081, 0x232c_000d, 600),
    supply!(1, 0x230c_000d, 0x3f01_4081, 0x232c_000d, 600),
    supply!(2, 0x230c_000d, 0x3f01_4081, 0x232c_000d, 600),
    supply!(3, 0x230c_000d, 0x3f01_4081, 0x232c_000d, 600),
];

/// Only the temperature sensor.
pub static SENSOR_V1_ONLY: [Program; 1] = [SENSOR_V1];

#[cfg(test)]
mod tests {
    use super::*;

    fn samples(sum: [u32; 2], count: [u8; 2]) -> Samples {
        Samples { sum, count }
    }

    /// The points of the sensor are from the documentation tests of commit 69e5eb8.
    #[test]
    fn temperatures() {
        let milli = |reading| match reading {
            Some(Reading::DieTemperature(t)) => t,
            other => panic!("{other:?}"),
        };
        let sensor = |dout| milli(sensor_v2_temperature(&samples([dout, 0], [1, 0])));
        assert!((sensor(1884) - 25_090).abs() < 10);
        assert!((sensor(2333) - 99_990).abs() < 10);
        assert_eq!(
            sensor_v2_temperature(&samples([1 << 30 | 1884, 0], [1, 0])),
            None
        );
        assert_eq!(adc_temperature(&samples([0, 0], [0, 0])), None);
        // What real chips sent: a good one, both ends of the scale, a constant. The first:
        // code = 26720 + 16384 - (26720 + 6433) / 2 = 26528.
        let real = |a, b| adc_temperature(&samples([a, b], [1, 1]));
        assert_eq!(milli(real(0x6860, 0x1921)), 50_465);
        assert_eq!(real(0x7ff8, 0), None);
        assert_eq!(real(0x431d, 0x3eb0), None);
    }

    #[test]
    fn voltages() {
        let reading = |channel| supply_voltage(&samples([9 * 20_480, 0], [9, 0]), channel, 1000);
        let microvolts = |channel, microvolts| {
            Some(Reading::SupplyVoltage {
                channel,
                microvolts,
            })
        };
        assert_eq!(reading(0), microvolts(0, 250_000));
        assert_eq!(reading(2), microvolts(2, 500_000));
    }
}
