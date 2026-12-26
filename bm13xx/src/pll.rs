//! Which PLL code gives which frequency.

use crate::registers::PllCode;
use crate::units::Hertz;

/// What a post-divider field of the PLL register means.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum PostDivider {
    /// The divider is the field plus one.
    MinusOne,
    /// The divider is the field itself; 0 is not allowed.
    Plain,
}

impl PostDivider {
    const fn divider(self, field: u8) -> u32 {
        match self {
            Self::MinusOne => field as u32 + 1,
            Self::Plain => field as u32,
        }
    }
}

/// How long to wait after a frequency step.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct SettleTable {
    /// After a step down, in microseconds.
    pub down_us: u32,
    /// After a step up, in microseconds.
    pub up_us: u32,
    /// Steps up that end above this frequency wait for `up_high_us` instead.
    pub high: Hertz,
    /// See `high`.
    pub up_high_us: u32,
}

impl SettleTable {
    /// The same wait after every step.
    pub const fn constant(us: u32) -> Self {
        Self {
            down_us: us,
            up_us: us,
            high: Hertz(u32::MAX),
            up_high_us: us,
        }
    }

    /// The wait after a step.
    pub(crate) const fn after(&self, from: Hertz, to: Hertz) -> u32 {
        if to.0 <= from.0 {
            self.down_us
        } else if to.0 > self.high.0 {
            self.up_high_us
        } else {
            self.up_us
        }
    }
}

/// Limits of the PLL that clocks the cores, and how it is moved.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct PllRules {
    /// The register.
    pub register: u8,
    /// Smallest and largest feedback divider.
    pub feedback: (u16, u16),
    /// The oscillator must run faster than the first and at most as fast as the second.
    pub vco: (Hertz, Hertz),
    /// Meaning of the post-divider fields.
    pub post: PostDivider,
    /// Largest change made at once.
    pub max_step: Hertz,
    /// Waits between changes.
    pub settle: SettleTable,
}

/// From this oscillator frequency on, the PLL needs its "high" bit.
const VCO_HIGH: u32 = 2_400_000_000;
/// The fastest oscillator allowed with the reference divider at 1.
const VCO_MAX_UNDIVIDED: u32 = 3_125_000_000;

impl PllRules {
    /// The frequency a code gives, `None` if the PLL is off or a divider is 0.
    pub const fn frequency(&self, code: u32, crystal: Hertz) -> Option<Hertz> {
        let code = PllCode::from_bits(code);
        let divider = code.reference() as u32
            * self.post.divider(code.post1())
            * self.post.divider(code.post2());
        if !code.enabled() || divider == 0 || code.feedback() == 0 {
            return None;
        }
        let hz = crystal.0 as u64 * code.feedback() as u64 / divider as u64;
        if hz > u32::MAX as u64 {
            None
        } else {
            Some(Hertz(hz as u32))
        }
    }

    /// The code whose frequency is closest to `target` without leaving `range`.
    ///
    /// Among equally close codes the first found wins, in the order the original firmware searches:
    /// reference divider 2 before 1, small post dividers first.
    pub fn solve(&self, target: Hertz, range: (Hertz, Hertz), crystal: Hertz) -> Option<u32> {
        if crystal.0 == 0 {
            return None;
        }
        let mut best: Option<(u32, u32)> = None;
        let first_field = match self.post {
            PostDivider::MinusOne => 0,
            PostDivider::Plain => 1,
        };
        for reference in [2u8, 1] {
            for post2 in first_field..=7 {
                for post1 in post2..=7 {
                    let post = self.post.divider(post1) * self.post.divider(post2);
                    let divider = post * reference as u32;
                    let hz = |feedback: u64| crystal.0 as u64 * feedback / divider as u64;
                    let mut feedback = (target.0 as u64 * divider as u64 + crystal.0 as u64 / 2)
                        / crystal.0 as u64;
                    // The closest may lie just outside when the target is at the limit.
                    if hz(feedback) > range.1.0 as u64 {
                        feedback -= 1;
                    } else if hz(feedback) < range.0.0 as u64 {
                        feedback += 1;
                    }
                    if feedback < self.feedback.0 as u64 || feedback > self.feedback.1 as u64 {
                        continue;
                    }
                    let vco = crystal.0 as u64 * feedback / reference as u64;
                    let vco_max = if reference == 1 {
                        self.vco.1.0.min(VCO_MAX_UNDIVIDED)
                    } else {
                        self.vco.1.0
                    };
                    if vco <= self.vco.0.0 as u64 || vco > vco_max as u64 {
                        continue;
                    }
                    let hz = (vco / post as u64) as u32;
                    let error = hz.abs_diff(target.0);
                    if hz < range.0.0
                        || hz > range.1.0
                        || best.is_some_and(|(least, _)| error >= least)
                    {
                        continue;
                    }
                    let code = PllCode::new()
                        .with_enabled(true)
                        .with_vco_high(vco >= VCO_HIGH as u64)
                        .with_feedback(feedback as u16)
                        .with_reference(reference)
                        .with_post1(post1)
                        .with_post2(post2);
                    best = Some((error, code.into_bits()));
                }
            }
        }
        best.map(|(_, code)| code)
    }

    /// The next code on the way from one code to another: `to` itself if it is at most one step
    /// away, else a code on the grid of whole steps, never more than one step away.
    ///
    /// `None` if a code gives no frequency or no code lies in reach.
    pub fn next_code(&self, from: u32, to: u32, crystal: Hertz) -> Option<u32> {
        let now = self.frequency(from, crystal)?.0;
        let goal = self.frequency(to, crystal)?.0;
        let step = self.max_step.0;
        if now.abs_diff(goal) <= step {
            return Some(to);
        }
        if goal > now {
            let grid = (now / step + 1) * step;
            let range = (Hertz(now + 1), Hertz(now + step));
            self.solve(Hertz(grid), range, crystal)
        } else {
            let grid = (now.div_ceil(step) - 1) * step;
            let range = (Hertz(now - step), Hertz(now - 1));
            self.solve(Hertz(grid), range, crystal)
        }
    }
}
