//! Replies that are still on their way.
//!
//! A reply names chip and register, not the question it answers. If a register is written while an
//! answer from before is still due, a new question would get the old value. So it has to wait.

use crate::units::Instant;

const SLOTS: usize = 3;

#[derive(Clone, Copy)]
struct Due {
    register: u8,
    /// Written since it was asked for.
    outdated: bool,
    /// Replies to come, 0 if the slot is free.
    left: u16,
    /// Whatever has not come by then is lost.
    until: Instant,
}

pub(super) struct DueReplies([Due; SLOTS]);

impl DueReplies {
    pub const NONE: Self = Self(
        [Due {
            register: 0,
            outdated: false,
            left: 0,
            until: Instant::from_micros(0),
        }; SLOTS],
    );

    /// How long a register must not be asked for.
    pub fn blocked(&self, now: Instant, register: u8) -> Option<Instant> {
        let open = |due: &&Due| due.left > 0 && now < due.until;
        if let Some(due) = self.0.iter().filter(open).find(|d| d.register == register) {
            return due.outdated.then_some(due.until);
        }
        if self.0.iter().filter(open).count() < SLOTS {
            return None;
        }
        self.0.iter().map(|due| due.until).min()
    }

    /// `replies` answers will come. [`blocked`](Self::blocked) must have allowed it.
    pub fn asked(&mut self, now: Instant, register: u8, replies: u16, until: Instant) {
        let same = |due: &Due| due.register == register && due.left > 0 && now < due.until;
        let free = |due: &Due| due.left == 0 || now >= due.until;
        let slot = self.0.iter().position(same);
        let Some(slot) = slot.or_else(|| self.0.iter().position(free)) else {
            return;
        };
        let due = &mut self.0[slot];
        *due = if same(due) {
            Due {
                left: due.left.saturating_add(replies),
                until: due.until.max(until),
                ..*due
            }
        } else {
            Due {
                register,
                outdated: false,
                left: replies,
                until,
            }
        };
    }

    pub fn written(&mut self, register: u8) {
        for due in self.0.iter_mut().filter(|due| due.register == register) {
            due.outdated = true;
        }
    }

    /// A reply came. The next one may take until `until`.
    pub fn received(&mut self, register: u8, until: Instant) {
        for due in self.0.iter_mut().filter(|due| due.register == register) {
            due.left = due.left.saturating_sub(1);
            due.until = due.until.max(until);
        }
    }
}
