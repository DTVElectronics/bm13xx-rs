#![doc = include_str!("../README.md")]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

mod chain;
mod chip;
mod model;
mod wire;

pub use chain::{Chain, ClockChange, ReplyFault};
pub use model::Model;
pub use wire::Command;
