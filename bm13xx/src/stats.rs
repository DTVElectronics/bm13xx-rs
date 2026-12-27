//! How many nonces each chip finds, against how many it should.

use crate::engine::{ChipIndex, Engine, Nonce};
use crate::units::Instant;

/// Nonce counts of a chain of up to `N` chips.
///
/// Expected counts follow the clock of each chip, also while it changes, if
/// [`advance`](Self::advance) is called now and then.
#[derive(Debug, Clone, PartialEq)]
pub struct NonceStats<const N: usize> {
    good: [u32; N],
    errors: [u32; N],
    expected: [f32; N],
    unassigned: u32,
    since: Option<Instant>,
}

impl<const N: usize> Default for NonceStats<N> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const N: usize> NonceStats<N> {
    /// All zero.
    pub const fn new() -> Self {
        Self {
            good: [0; N],
            errors: [0; N],
            expected: [0.0; N],
            unassigned: 0,
            since: None,
        }
    }

    /// Start again.
    pub fn clear(&mut self) {
        *self = Self {
            since: self.since,
            ..Self::new()
        };
    }

    /// Add what the chips should have found since the last call, at their present clocks. Call it
    /// before and after a change of clocks or of the ticket mask, and when reading the numbers. The
    /// first call only starts the clock.
    pub fn advance<const M: usize>(&mut self, now: Instant, engine: &Engine<M>) {
        let Some(since) = self.since.replace(now) else {
            return;
        };
        let seconds = now.since(since) as f32 / 1e6;
        for (i, expected) in self.expected.iter_mut().enumerate() {
            *expected += seconds * engine.expected_nonce_rate(ChipIndex(i as u16));
        }
    }

    /// Count a nonce. `good`: whether it passed a check such as
    /// [`share::check`](crate::share::check).
    pub fn record(&mut self, nonce: &Nonce, good: bool) {
        let counts = if good {
            &mut self.good
        } else {
            &mut self.errors
        };
        match nonce.chip.and_then(|chip| counts.get_mut(chip.0 as usize)) {
            Some(count) => *count = count.saturating_add(1),
            None => self.unassigned = self.unassigned.saturating_add(1),
        }
    }

    /// Good nonces of each chip.
    pub fn good(&self) -> &[u32; N] {
        &self.good
    }

    /// Wrong nonces of each chip.
    pub fn errors(&self) -> &[u32; N] {
        &self.errors
    }

    /// Nonces each chip should have found.
    pub fn expected(&self) -> &[f32; N] {
        &self.expected
    }

    /// Nonces that name no chip.
    pub fn unassigned(&self) -> u32 {
        self.unassigned
    }

    /// Chips that found nothing although at least `min_expected` nonces were due.
    pub fn idle(&self, min_expected: f32) -> impl Iterator<Item = ChipIndex> + '_ {
        (0..N)
            .filter(move |&i| {
                self.good[i] == 0 && self.errors[i] == 0 && self.expected[i] >= min_expected
            })
            .map(|i| ChipIndex(i as u16))
    }
}
