//! The chips, one module each. None refers to another; what they have in common is in
//! [`blocks`](self::blocks) under the name of the hardware block.

mod blocks;

#[cfg(feature = "bm1362")]
mod bm1362;
#[cfg(feature = "bm1366")]
mod bm1366;
#[cfg(feature = "bm1368")]
mod bm1368;
#[cfg(feature = "bm1370")]
mod bm1370;
#[cfg(feature = "bm1372")]
mod bm1372;
#[cfg(feature = "bm1397")]
mod bm1397;

use crate::spec::Chip;
#[allow(unused_imports)] // without any chip
use crate::spec::ChipSpec;

/// BM1362 (Antminer S19j Pro, S19).
#[cfg(feature = "bm1362")]
pub static BM1362: &ChipSpec = &bm1362::SPEC;
/// BM1366 (Antminer S19 XP, S19k Pro).
#[cfg(feature = "bm1366")]
pub static BM1366: &ChipSpec = &bm1366::SPEC;
/// BM1368 (Antminer S21).
#[cfg(feature = "bm1368")]
pub static BM1368: &ChipSpec = &bm1368::SPEC;
/// BM1370 (Antminer S21 Pro, S21 XP).
#[cfg(feature = "bm1370")]
pub static BM1370: &ChipSpec = &bm1370::SPEC;
/// BM1372 and BM1373.
#[cfg(feature = "bm1372")]
pub static BM1372: &ChipSpec = &bm1372::SPEC;
/// BM1397 (Antminer S17, T17).
#[cfg(feature = "bm1397")]
pub static BM1397: &ChipSpec = &bm1397::SPEC;

/// Every chip this build knows, for [`Detector`](crate::Detector).
pub static ALL: &[&dyn Chip] = &[
    #[cfg(feature = "bm1362")]
    &BM1362,
    #[cfg(feature = "bm1366")]
    &BM1366,
    #[cfg(feature = "bm1368")]
    &BM1368,
    #[cfg(feature = "bm1370")]
    &BM1370,
    #[cfg(feature = "bm1372")]
    &BM1372,
    #[cfg(feature = "bm1397")]
    &BM1397,
];
