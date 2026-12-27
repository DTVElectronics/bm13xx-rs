//! How long chips can work on one job.
//!
//! A chip that rolls the version tries a slice of the nonces with one version, then moves on to the
//! next version. The hash counting number (HCN) tells it when, in units of two crystal periods
//! (80 ns at 25 MHz). Too large a number makes neighbouring chips repeat each other's work.

use crate::units::Hertz;

/// How a chip's slice of the nonces follows from the chain.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Slice {
    /// The spacing of the chip addresses, shifted left by `shift`, but never counting more than
    /// `max_stride`.
    AddressStride {
        /// Shift.
        shift: u8,
        /// Largest spacing that counts.
        max_stride: u8,
    },
    /// All nonces divided by the number of chips, set up through the nonce offset registers.
    EqualShare,
}

/// How long a job lasts.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum SweepRules {
    /// The chip has a hash counting number:
    /// `(slice / core_slots * crystal / f * percent / 200 * trim / 100) - subtract`, every division
    /// rounded down.
    HashCounting {
        /// A chip's nonces.
        slice: Slice,
        /// Number of cores rounded up to a power of two.
        core_slots: u16,
        /// Percentage of the slice searched.
        percent: u8,
        /// A second percentage, applied after the first.
        trim: u8,
        /// Subtracted at the end.
        subtract: u16,
        /// Smallest result.
        min: u32,
        /// What the chip adds to each sweep.
        overrun: u16,
    },
    /// No such number: a core tries `2^bits` nonces for every address the chip covers, once.
    AddressSpan {
        /// Nonce bits below the core and address fields.
        bits: u8,
    },
}

/// The chain as the sweep sees it.
#[derive(Debug, Clone, Copy)]
pub(crate) struct SweepInput {
    pub fastest: Hertz,
    pub crystal: Hertz,
    pub chips: u16,
    pub stride: u16,
}

impl SweepRules {
    /// The hash counting number for the fastest chip of the chain: the usual one or, as far as the
    /// chip's own nonces allow, the `wanted` one. `None` if the chip has none, or if it would be 0
    /// or too large for the register.
    pub(crate) fn hash_counting_number(
        &self,
        input: SweepInput,
        wanted: Option<u32>,
    ) -> Option<u32> {
        let Self::HashCounting {
            slice,
            core_slots,
            percent,
            trim,
            subtract,
            min,
            overrun,
        } = *self
        else {
            return None;
        };
        if input.fastest.0 == 0 || input.chips == 0 {
            return None;
        }
        let nonces = match slice {
            Slice::AddressStride { shift, max_stride } => {
                (input.stride.min(max_stride as u16) as u64) << shift
            }
            Slice::EqualShare => (1u64 << 32) / input.chips as u64,
        };
        let full = nonces / core_slots as u64 * input.crystal.0 as u64 / input.fastest.0 as u64;
        let units = full * percent as u64 / 200 * trim as u64 / 100;
        // A unit is two cycles of the crystal.
        let own = (full / 2).saturating_sub(overrun as u64);
        // On a long chain the smallest number can be more than a chip's own nonces take.
        let units = units
            .saturating_sub(subtract as u64)
            .max(own.min(min as u64));
        // Somebody may want another number, but never one that makes a chip repeat the work of the
        // next one.
        let units = wanted.map_or(units, |wanted| own.min(wanted as u64));
        u32::try_from(units).ok().filter(|&units| units > 0)
    }

    /// How long a job lasts, in microseconds.
    pub(crate) fn job_micros(
        &self,
        input: SweepInput,
        hash_counting_number: Option<u32>,
        versions_per_core: u32,
    ) -> Option<u64> {
        match *self {
            Self::HashCounting { overrun, .. } => {
                let units = hash_counting_number? as u64 + overrun as u64;
                // Not a real number any more if it is that large, but the caller may write any.
                let clocks = units.saturating_mul(versions_per_core as u64 * 2_000_000);
                Some(clocks / input.crystal.0.max(1) as u64)
            }
            Self::AddressSpan { bits } => {
                let nonces = (input.stride as u64) << bits;
                (input.fastest.0 > 0).then(|| nonces * 1_000_000 / input.fastest.0 as u64)
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const fn share(core_slots: u16) -> SweepRules {
        SweepRules::HashCounting {
            slice: Slice::EqualShare,
            core_slots,
            percent: 80,
            trim: 100,
            subtract: 800,
            min: 2800,
            overrun: 94,
        }
    }

    const fn input(chips: u16, stride: u16, mhz: u32) -> SweepInput {
        SweepInput {
            fastest: Hertz::mhz(mhz),
            crystal: Hertz::mhz(25),
            chips,
            stride,
        }
    }

    fn hcn(rules: SweepRules, chips: u16, stride: u16, mhz: u32) -> u32 {
        rules
            .hash_counting_number(input(chips, stride, mhz), None)
            .unwrap()
    }

    /// Values the stock firmware writes, taken from the tests of commit 69e5eb8.
    #[test]
    fn stock_values() {
        let by_stride = SweepRules::HashCounting {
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
        };
        assert_eq!(hcn(by_stride, 126, 2, 525), 0x1381);
        assert_eq!(hcn(by_stride, 126, 2, 675), 0x0f2b);
        assert_eq!(hcn(by_stride, 110, 2, 485), 0x151c);
        assert_eq!(hcn(by_stride, 77, 2, 590), 0x115a);
        assert_eq!(hcn(share(128), 108, 2, 490), 0x15a4);
        assert_eq!(hcn(share(128), 1, 2, 500), 670_288);
        assert_eq!(hcn(share(128), 91, 2, 490), 0x1a44);
        assert_eq!(hcn(share(128), 65, 2, 596), 0x1eb5);
        assert_eq!(hcn(share(128), 91, 2, 448), 7430);
        let v3 = SweepRules::HashCounting {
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
        };
        assert_eq!(hcn(v3, 2, 16, 490), 4262);
        assert_eq!(hcn(v3, 60, 2, 490), 2841);
    }

    /// Chips on a long chain must not go on into the nonces of the next one, minimum or not.
    #[test]
    fn long_chains_do_not_overlap() {
        for chips in [1u16, 8, 65, 80, 91, 128, 150, 200, 256] {
            for mhz in [300, 490, 625, 800] {
                let units = hcn(share(128), chips, 1, mhz) as u64 + 94;
                // A unit is two cycles of the crystal, in which a core tries 2 * f / crystal nonces.
                let tried = units * 2 * mhz as u64 / 25;
                let own = (1u64 << 32) / chips as u64 / 128;
                assert!(tried <= own, "{chips} chips at {mhz} MHz: {tried} of {own}");
            }
        }
    }

    /// A number somebody sets is taken as it is, up to the end of the chip's own nonces.
    #[test]
    fn wanted_number_stays_within_the_chips_own_nonces() {
        let number = |chips, mhz, wanted| {
            share(128)
                .hash_counting_number(input(chips, 1, mhz), Some(wanted))
                .unwrap()
        };
        for chips in [4, 8, 80, 91] {
            assert_eq!(number(chips, 625, 0x1a44), 0x1a44, "{chips} chips");
        }
        assert_eq!(number(256, 300, 0x1000), 0x1000);
        // 2^32 / 256 chips / 128 cores * 25 MHz / 625 MHz / 2 - 94
        assert_eq!(number(256, 625, 0x1a44), 2621 - 94);
    }

    #[test]
    fn no_number_without_a_clock_or_a_chip() {
        let mut input = SweepInput {
            fastest: Hertz(0),
            crystal: Hertz::mhz(25),
            chips: 1,
            stride: 1,
        };
        assert_eq!(share(128).hash_counting_number(input, None), None);
        input = SweepInput {
            fastest: Hertz::mhz(1),
            chips: 0,
            ..input
        };
        assert_eq!(share(128).hash_counting_number(input, None), None);
    }
}
