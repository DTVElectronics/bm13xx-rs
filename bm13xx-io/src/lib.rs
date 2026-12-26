#![doc = include_str!("../README.md")]
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![cfg_attr(docsrs, feature(doc_cfg))]

#[cfg(feature = "tokio")]
extern crate std;

mod chain;
mod clock;
mod port;

pub use chain::{Chain, Fault};
pub use clock::Clock;
#[cfg(feature = "embassy")]
pub use clock::EmbassyClock;
#[cfg(feature = "tokio")]
pub use clock::TokioClock;
#[cfg(feature = "tokio-serial")]
pub use port::SerialPort;
pub use port::{Halves, Port};

pub use bm13xx;
pub use embedded_hal::digital::OutputPin;
pub use embedded_io_async as io;
