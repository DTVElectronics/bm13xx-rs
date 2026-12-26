//! Frames, checksums and jobs. Nothing here knows a chip by name.

mod command;
mod crc;
mod job;
mod reply;

pub use command::{Destination, Frame, MAX_FRAME, MAX_TRANSMIT};
pub use crc::{crc5, crc16};
pub use job::{Header, Midstates, rolled_version};
pub use reply::{LONG_REPLY, Parsed, RawNonce, Reply, ReplyLength, SHORT_REPLY, parse};

#[cfg(test)]
mod tests;
