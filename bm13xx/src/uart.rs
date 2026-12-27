//! The registers that set a chip's baud rate.

use crate::registers::address;
use crate::units::{Hertz, MS};

/// Which clock and divider registers set the baud rate.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum UartClock {
    /// Divider in register 0x18, crystal or PLL3 as source (BM1397). PLL3 only with a crystal of
    /// 25 MHz.
    MiscWithPll3 {
        /// Bits of 0x18 besides divider and source.
        misc: u32,
    },
    /// Divider and source in register 0x28, crystal or PLL1 as source. PLL1 only with a crystal of
    /// 25 MHz.
    FastUartWithPll1 {
        /// Bits of 0x28 besides the divider while the crystal is the source.
        crystal: u32,
        /// The same while PLL1 is the source.
        pll: u32,
        /// PLL1 code.
        pll_code: u32,
        /// Baud rate that divider field 0 gives: the PLL frequency divided by 8.
        pll_base: u32,
        /// How often the PLL code is written.
        pll_writes: u8,
    },
    /// Divider in register 0x28, only the crystal as source.
    FastUartCrystal {
        /// Bits of 0x28 besides the divider.
        base: u32,
    },
}

/// The register writes for a baud rate.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct BaudWrites {
    writes: [(u8, u32, u32); 4],
    len: u8,
}

impl BaudWrites {
    const NONE: Self = Self {
        writes: [(0, 0, 0); 4],
        len: 0,
    };

    fn push(&mut self, register: u8, value: u32, settle_us: u32) {
        self.writes[self.len as usize] = (register, value, settle_us);
        self.len += 1;
    }

    /// Register, value and wait in microseconds.
    pub fn as_slice(&self) -> &[(u8, u32, u32)] {
        &self.writes[..self.len as usize]
    }
}

/// The fastest rate any source mentions. The fastest one captured is 6.25 Mbaud.
const FASTEST: u32 = 12_500_000;

/// How far the real baud rate may be from the wanted one. The stock 1 Mbaud setting is off by 42.
const TOLERANCE_PERMILLE: u64 = 45;

/// The divider field for `baud` when field 0 gives `base` baud, if one comes close enough.
fn divider(base: u32, baud: u32, max: u32) -> Option<u32> {
    if baud == 0 || base == 0 || baud > FASTEST {
        return None;
    }
    let ratio = (base as u64 + baud as u64 / 2) / baud as u64;
    let field = ratio.checked_sub(1).filter(|&field| field <= max as u64)?;
    let real = base as u64 / ratio;
    (real.abs_diff(baud as u64) * 1000 <= baud as u64 * TOLERANCE_PERMILLE).then_some(field as u32)
}

impl UartClock {
    /// What to write to change the chips to `baud`. `None` if they cannot do it.
    pub(crate) fn writes(&self, baud: u32, crystal: Hertz) -> Option<BaudWrites> {
        let mut out = BaudWrites::NONE;
        let from_crystal = crystal.0 / 8;
        // The PLL codes are known for this crystal only.
        let pll_known = crystal.0 == 25_000_000;
        match *self {
            Self::MiscWithPll3 { misc } => {
                if let Some(field) = divider(from_crystal, baud, 0x1f) {
                    out.push(address::MISC_CONTROL, misc | (field << 8), 0);
                } else if !pll_known {
                    return None;
                } else {
                    // PLL3 at 2.8 GHz, divided by 7 to 400 MHz, and by 8 in the UART.
                    let field = divider(50_000_000, baud, 0x1ff)?;
                    out.push(address::PLL3, 0xc070_0111, MS);
                    out.push(address::PLL3, 0xc070_0111, MS);
                    out.push(address::FAST_UART, 0x0600_000f, 0);
                    let source = 1 << 16;
                    let split = ((field >> 5) << 24) | ((field & 0x1f) << 8);
                    out.push(address::MISC_CONTROL, misc | source | split, 0);
                }
            }
            Self::FastUartWithPll1 {
                crystal,
                pll,
                pll_code,
                pll_base,
                pll_writes,
            } => {
                if let Some(field) = divider(from_crystal, baud, 0xff) {
                    out.push(address::FAST_UART, crystal | (field << 8), 0);
                } else if !pll_known {
                    return None;
                } else {
                    let field = divider(pll_base, baud, 0xff)?;
                    for _ in 0..pll_writes {
                        out.push(address::PLL1, pll_code, 10 * MS);
                    }
                    out.push(address::FAST_UART, pll | (field << 8), 0);
                }
            }
            Self::FastUartCrystal { base } => {
                let field = divider(from_crystal, baud, 0xff)?;
                out.push(address::FAST_UART, base | (field << 8), 0);
            }
        }
        Some(out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const CLOCKS: [UartClock; 2] = [
        UartClock::MiscWithPll3 { misc: 0 },
        UartClock::FastUartWithPll1 {
            crystal: 0,
            pll: 0,
            pll_code: 0,
            pll_base: 50_000_000,
            pll_writes: 1,
        },
    ];

    /// The PLL codes give the rates they are meant for from a crystal of 25 MHz only.
    #[test]
    fn pll_rates_need_the_usual_crystal() {
        for clock in CLOCKS {
            assert!(clock.writes(6_250_000, Hertz::mhz(25)).is_some());
            for mhz in [20, 24, 40] {
                assert!(clock.writes(6_250_000, Hertz::mhz(mhz)).is_none());
                assert!(
                    clock
                        .writes(mhz * 1_000_000 / 16, Hertz::mhz(mhz))
                        .is_some()
                );
            }
        }
    }

    /// Nothing a caller can put in a configuration panics.
    #[test]
    fn extreme_rates() {
        for clock in CLOCKS {
            for baud in [0, 1, 2, FASTEST, FASTEST + 1, u32::MAX - 1, u32::MAX] {
                for crystal in [0, 1, 7, 8, 25_000_000, u32::MAX] {
                    if let Some(writes) = clock.writes(baud, Hertz(crystal)) {
                        assert!(!writes.as_slice().is_empty());
                    }
                }
            }
        }
    }
}
