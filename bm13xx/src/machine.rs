//! What an input/output driver needs from the state machines of this crate.

use crate::detector::{Detected, Detector};
use crate::engine::{Engine, Event, Output};
use crate::units::Instant;

/// A state machine that asks for input and output instead of doing it: [`Engine`] or [`Detector`].
pub trait Machine {
    /// What it reports.
    type Event;

    /// What to do now, see [`Engine::poll_output`]. Transmits at most
    /// [`MAX_TRANSMIT`](crate::protocol::MAX_TRANSMIT) bytes at once.
    fn poll_output(&mut self, now: Instant) -> Output<'_, Self::Event>;
    /// The action given out last is complete.
    fn action_done(&mut self, now: Instant);
    /// The action given out last failed.
    fn action_failed(&mut self, now: Instant);
    /// Hand over received bytes, returns how many were taken.
    fn receive(&mut self, now: Instant, bytes: &[u8]) -> usize;
    /// Hold the chips in reset.
    fn shutdown(&mut self);
}

macro_rules! machine {
    ([$($generics:tt)*] $type:ty, $event:ty) => {
        impl $($generics)* Machine for $type {
            type Event = $event;

            fn poll_output(&mut self, now: Instant) -> Output<'_, Self::Event> {
                self.poll_output(now)
            }

            fn action_done(&mut self, now: Instant) {
                self.action_done(now);
            }

            fn action_failed(&mut self, now: Instant) {
                self.action_failed(now);
            }

            fn receive(&mut self, now: Instant, bytes: &[u8]) -> usize {
                self.receive(now, bytes)
            }

            fn shutdown(&mut self) {
                self.shutdown();
            }
        }
    };
}

machine!([<const N: usize>] Engine<N>, Event);
machine!([] Detector, Detected);

/// So that a driver can borrow an engine that lives elsewhere, such as in a static.
impl<M: Machine> Machine for &mut M {
    type Event = M::Event;

    fn poll_output(&mut self, now: Instant) -> Output<'_, Self::Event> {
        (**self).poll_output(now)
    }

    fn action_done(&mut self, now: Instant) {
        (**self).action_done(now);
    }

    fn action_failed(&mut self, now: Instant) {
        (**self).action_failed(now);
    }

    fn receive(&mut self, now: Instant, bytes: &[u8]) -> usize {
        (**self).receive(now, bytes)
    }

    fn shutdown(&mut self) {
        (**self).shutdown();
    }
}
