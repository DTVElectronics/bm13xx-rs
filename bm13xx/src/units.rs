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
    /// From whole megahertz.
    pub const fn mhz(mhz: u32) -> Self {
        Self(mhz * 1_000_000)
    }

    /// From kilohertz.
    pub const fn khz(khz: u32) -> Self {
        Self(khz * 1_000)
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
    (len as u64 * 10_000_000).div_ceil(baud as u64) as u32
}
