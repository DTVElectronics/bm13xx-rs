//! Time and frequency.

/// A point in time: microseconds since any fixed moment, supplied by the caller.
///
/// It must never go backwards.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Instant(u64);

impl Instant {
    /// The far future.
    pub(crate) const MAX: Self = Self(u64::MAX);

    /// From microseconds.
    pub const fn from_micros(us: u64) -> Self {
        Self(us)
    }

    /// In microseconds.
    pub const fn as_micros(self) -> u64 {
        self.0
    }

    /// This moment plus `us` microseconds.
    #[must_use]
    pub const fn after(self, us: u32) -> Self {
        Self(self.0.saturating_add(us as u64))
    }

    /// Microseconds from `earlier` to this moment, 0 if `earlier` is later.
    pub const fn since(self, earlier: Self) -> u64 {
        self.0.saturating_sub(earlier.0)
    }
}

pub(crate) const MS: u32 = 1_000;

/// A frequency in hertz.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Default, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Hertz(pub u32);

impl Hertz {
    /// From whole megahertz. The highest value stands for everything above.
    pub const fn mhz(mhz: u32) -> Self {
        Self(mhz.saturating_mul(1_000_000))
    }

    /// From kilohertz. The highest value stands for everything above.
    pub const fn khz(khz: u32) -> Self {
        Self(khz.saturating_mul(1_000))
    }

    /// The highest value stands for everything above.
    pub(crate) const fn from_u64(hz: u64) -> Self {
        if hz > u32::MAX as u64 {
            Self(u32::MAX)
        } else {
            Self(hz as u32)
        }
    }

    /// In megahertz.
    pub fn as_mhz_f32(self) -> f32 {
        self.0 as f32 / 1e6
    }
}

/// Time `len` bytes (one start and one stop bit each) take on a wire at `baud`, rounded up.
pub(crate) const fn wire_micros(len: usize, baud: u32) -> u32 {
    if baud == 0 {
        return 0;
    }
    let us = (len as u64 * 10_000_000).div_ceil(baud as u64);
    if us > u32::MAX as u64 {
        u32::MAX
    } else {
        us as u32
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 4,295 MHz must not turn into 32 kHz.
    #[test]
    fn frequencies_do_not_wrap_around() {
        assert_eq!(Hertz::mhz(490).0, 490_000_000);
        assert_eq!(Hertz::mhz(4_295).0, u32::MAX);
        assert_eq!(Hertz::khz(4_294_968).0, u32::MAX);
        assert_eq!(Hertz::from_u64(1 << 32).0, u32::MAX);
    }

    #[test]
    fn time_on_the_wire() {
        assert_eq!(wire_micros(88, 1_000_000), 880);
        assert_eq!(wire_micros(11, 3_125_000), 36);
        assert_eq!(wire_micros(11, 0), 0);
        // Longer than the type can say: the longest, not the remainder.
        assert_eq!(wire_micros(11 * 256, 1), u32::MAX);
    }
}
