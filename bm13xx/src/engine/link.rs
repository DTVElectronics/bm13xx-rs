//! Finding out who still listens after a frame that may have been cut short.

use super::*;

/// How long the line stays idle before the chips are asked, so that they can give up on a frame
/// that was cut short.
const IDLE_GAP: u32 = 10 * MS;

#[derive(Debug, Clone, Copy)]
pub(super) struct LinkCheck {
    stage: Stage,
    /// Probes that were sent and not answered by all.
    attempts: u8,
    /// Probes in a row that could not be sent.
    failures: u8,
    filler: u8,
    filler_len: u8,
}

#[derive(Debug, Clone, Copy)]
enum Stage {
    Quiet(Instant),
    Asked,
    Listen(Instant),
}

impl LinkCheck {
    /// A chip answered. Others may take until `until`.
    pub fn heard(&mut self, until: Instant) {
        if let Stage::Listen(end) = &mut self.stage {
            *end = until.max(*end);
        }
    }
}

impl<const N: usize> Engine<N> {
    /// Ask every chip whether it is still there. The other lanes wait meanwhile.
    ///
    /// Happens by itself after a failed transmit. Chips that were silent and answer now take part
    /// again; [`apply`](Self::apply) gives them the settings they missed.
    pub fn check_link(&mut self) -> Result<(), Error> {
        self.need_running()?;
        if self.outstanding.is_some() || self.link.is_some() {
            return Err(Error::Busy);
        }
        self.start_link_check(self.wire_free);
        Ok(())
    }

    pub(super) fn start_link_check(&mut self, now: Instant) {
        let quiet = Stage::Quiet(now.after(IDLE_GAP));
        if let Some(check) = &mut self.link {
            // The probe itself failed. Chips may now hold a part of it, so the check cannot end
            // before one got through.
            check.stage = quiet;
            check.failures += 1;
            if check.failures >= TRIES {
                self.lose_link();
            }
            return;
        }
        let (filler, filler_len) = self.frame.filler();
        self.link = Some(LinkCheck {
            stage: quiet,
            attempts: 0,
            failures: 0,
            filler,
            filler_len,
        });
        for chip in &mut self.chips {
            chip.set(ANSWERED, false);
        }
        self.work.ask_again();
        self.reads.ask_again();
    }

    pub(super) fn link_sent(&mut self, now: Instant) {
        let patience = REPLY_TIMEOUT + wire_micros(11 * self.count as usize, self.baud);
        if let Some(check) = &mut self.link {
            check.stage = Stage::Listen(now.after(patience));
            check.failures = 0;
        }
    }

    pub(super) fn link_next(&mut self, now: Instant) -> Next {
        let Some(check) = &mut self.link else {
            return Next::Idle;
        };
        match check.stage {
            Stage::Quiet(until) if now < until => Next::Wait(until),
            Stage::Quiet(_) => {
                check.stage = Stage::Asked;
                let probe = Op::Probe {
                    filler: check.filler,
                    len: check.filler_len,
                };
                Next::Do(probe, 0)
            }
            Stage::Asked => Next::Idle,
            Stage::Listen(until) => {
                let used = &self.chips[..self.count as usize];
                let all = used.iter().all(|chip| chip.is(ANSWERED));
                if !all && now < until {
                    return Next::Wait(until);
                }
                check.attempts += 1;
                if all || check.attempts >= TRIES {
                    self.finish_link_check();
                } else {
                    check.stage = Stage::Quiet(now.after(IDLE_GAP));
                }
                Next::Again
            }
        }
    }

    fn finish_link_check(&mut self) {
        self.link = None;
        let used = &mut self.chips[..self.count as usize];
        if !used.iter().any(|chip| chip.is(ANSWERED)) {
            self.lose_link();
            return;
        }
        for chip in used {
            let silent = !chip.is(ANSWERED);
            if silent && !chip.is(SILENT) {
                chip.forget();
                chip.set(REPORT_SILENT, true);
                self.silent_reports += 1;
            }
            chip.set(SILENT, silent);
        }
    }
}
