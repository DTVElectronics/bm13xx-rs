#![doc = include_str!("../README.md")]
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![cfg_attr(docsrs, feature(doc_cfg))]

#[macro_use]
mod fmt;

pub mod board;
pub mod boards;
pub mod chips;
mod detector;
mod engine;
mod machine;
#[cfg(feature = "share")]
pub mod pattern;
mod pll;
pub mod protocol;
pub mod registers;
#[cfg(feature = "share")]
pub mod share;
pub mod spec;
#[cfg(feature = "stats")]
pub mod stats;
mod sweep;
mod telemetry;
#[cfg(feature = "tuning")]
pub mod tuning;
mod uart;
mod units;

pub use board::{Board, CountPolicy, IoDrive, Operating, RelayRule, ResetTiming};
pub use detector::{Detected, Detector};
pub use engine::{
    BringUpError, ChipIndex, Chips, Config, ConfigError, Engine, Error, Event, I2cTransfer, Job,
    JobToken, Known, Level, LinkCounters, Nonce, Output, Pending, Phase, QueuedJob, Rolled,
    SettingValue, SilentReason,
};
pub use machine::Machine;
pub use pll::{PllRules, PostDivider, SettleTable};
pub use spec::{Chip, ChipSpec, Maturity, Setting};
pub use sweep::{Slice, SweepRules};
pub use telemetry::{
    CoreAccess, CoreProbe, CountWindow, I2cMaster, Measurement, Program, ProgramStep, Reading,
    Samples, Telemetry,
};
pub use uart::UartClock;
pub use units::{Hertz, Instant};
