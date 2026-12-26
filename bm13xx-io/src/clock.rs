//! Where time comes from.

use core::future::Future;

use bm13xx::Instant;

/// A clock that counts microseconds and never goes backwards.
pub trait Clock {
    /// The time now, from any starting point.
    fn now(&self) -> Instant;

    /// Wait until `at`. Must do nothing lasting if it is dropped.
    fn sleep_until(&self, at: Instant) -> impl Future<Output = ()>;
}

impl<C: Clock> Clock for &C {
    fn now(&self) -> Instant {
        (*self).now()
    }

    fn sleep_until(&self, at: Instant) -> impl Future<Output = ()> {
        (*self).sleep_until(at)
    }
}

/// `embassy-time`. Its tick rate should be at least 10 kHz; waits are rounded up to a tick.
#[cfg(feature = "embassy")]
#[derive(Debug, Clone, Copy, Default)]
pub struct EmbassyClock;

#[cfg(feature = "embassy")]
impl Clock for EmbassyClock {
    fn now(&self) -> Instant {
        Instant::from_micros(embassy_time::Instant::now().as_micros())
    }

    async fn sleep_until(&self, at: Instant) {
        // One tick more, so that `now` has reached `at` afterwards whatever the tick rate.
        let ticks = embassy_time::Instant::from_micros(at.as_micros()).as_ticks();
        embassy_time::Timer::at(embassy_time::Instant::from_ticks(ticks.saturating_add(1))).await;
    }
}

/// `tokio::time`.
#[cfg(feature = "tokio")]
#[derive(Debug, Clone, Copy)]
pub struct TokioClock {
    start: tokio::time::Instant,
}

#[cfg(feature = "tokio")]
impl TokioClock {
    /// Starts at 0 now.
    pub fn new() -> Self {
        Self {
            start: tokio::time::Instant::now(),
        }
    }
}

#[cfg(feature = "tokio")]
impl Default for TokioClock {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(feature = "tokio")]
impl Clock for TokioClock {
    fn now(&self) -> Instant {
        Instant::from_micros(self.start.elapsed().as_micros() as u64)
    }

    async fn sleep_until(&self, at: Instant) {
        let after = core::time::Duration::from_micros(at.as_micros());
        tokio::time::sleep_until(self.start + after).await;
    }
}
