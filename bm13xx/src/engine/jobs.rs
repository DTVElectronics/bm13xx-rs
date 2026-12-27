//! The job lane: numbering jobs, asking for work in time, and matching nonces to jobs.

use super::*;
use crate::protocol::{Header, Midstates, RawNonce};
use crate::spec::JobFormat;

/// Work for the chain.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Job {
    /// The header.
    pub header: Header,
    /// Its midstates, for chips that take them (BM1397). Computed if `None` and the feature
    /// `midstate` is on, for [`Operating::version_mask`] or a later [`SettingValue::VersionMask`].
    pub midstates: Option<Midstates>,
}

impl From<Header> for Job {
    fn from(header: Header) -> Self {
        Self {
            header,
            midstates: None,
        }
    }
}

/// A job the engine has taken.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct QueuedJob {
    /// Its name in [`Nonce::job`].
    pub token: JobToken,
    /// A job that was still waiting to be sent and has been replaced by this one.
    pub replaced: Option<JobToken>,
}

const SLOTS: usize = 32;
/// Ask for work when this much of the job's time has passed, in percent.
const ASK_AT: u64 = 90;

pub(super) struct JobLane {
    frame: Frame,
    /// Token of the job in `frame`, 0 if there is none.
    pending: u32,
    last_token: u32,
    next_slot: u8,
    /// Tokens of the present and the previous job in each slot, 0 for none.
    slots: [[u32; 2]; SLOTS],
    /// When the chips got their job.
    started: Option<Instant>,
    asked: bool,
}

impl JobLane {
    pub const NEW: Self = Self {
        frame: Frame::EMPTY,
        pending: 0,
        last_token: 0,
        next_slot: 0,
        slots: [[0; 2]; SLOTS],
        started: None,
        asked: true,
    };

    pub fn clear(&mut self) {
        *self = Self {
            last_token: self.last_token,
            ..Self::NEW
        };
    }

    /// The chain is running: ask for the first job.
    pub fn start(&mut self) {
        self.asked = false;
    }
}

const fn token(raw: u32) -> Option<JobToken> {
    if raw == 0 { None } else { Some(JobToken(raw)) }
}

impl<const N: usize> Engine<N> {
    /// Queue a job. It is sent before anything else, also in the middle of a frequency ramp, and
    /// takes the place of a job that has not been sent yet.
    pub fn send_job(&mut self, job: &Job) -> Result<QueuedJob, Error> {
        self.need_running()?;
        match self.spec.jobs.format {
            JobFormat::Header { length } => self.jobs.frame.header_job(0, length, &job.header),
            JobFormat::Midstates => {
                #[cfg(feature = "midstate")]
                let computed = Some(Midstates::compute(&job.header, self.defaults.version_mask));
                #[cfg(not(feature = "midstate"))]
                let computed: Option<Midstates> = None;
                let midstates = job.midstates.or(computed).ok_or(Error::MidstatesMissing)?;
                self.jobs.frame.midstate_job(0, &job.header, &midstates);
            }
        }
        let replaced = token(self.jobs.pending);
        // 0 means "none".
        self.jobs.last_token = self.jobs.last_token.wrapping_add(1).max(1);
        self.jobs.pending = self.jobs.last_token;
        Ok(QueuedJob {
            token: JobToken(self.jobs.pending),
            replaced,
        })
    }

    /// The job that is not with the chips yet: it waits for its turn, or is being sent.
    pub fn unsent_job(&self) -> Option<JobToken> {
        let waiting = token(self.jobs.pending);
        waiting.or_else(|| {
            let sending = self.outstanding.is_some_and(|it| it.op == Op::Job);
            token(self.jobs.slots[self.last_slot()][0]).filter(|_| sending)
        })
    }

    /// The slot of the job sent last.
    fn last_slot(&self) -> usize {
        let slots = self.spec.jobs.slots;
        ((self.jobs.next_slot + slots - 1) % slots) as usize
    }

    pub(super) fn job_next(&mut self, now: Instant) -> Next {
        if self.jobs.pending != 0 {
            return Next::Do(Op::Job, 0);
        }
        if self.jobs.asked {
            return Next::Idle;
        }
        let due = match (self.jobs.started, self.job_duration_us()) {
            (None, _) => now,
            (Some(started), Some(us)) => {
                started.after((us.saturating_mul(ASK_AT) / 100).min(u32::MAX as u64) as u32)
            }
            (Some(_), None) => return Next::Idle,
        };
        if now < due {
            return Next::Wait(due);
        }
        self.jobs.asked = true;
        self.events.push(Event::WorkWanted);
        Next::Again
    }

    /// Number the pending job and put it in the transmit buffer.
    pub(super) fn load_job(&mut self) {
        let rules = &self.spec.jobs;
        let jobs = &mut self.jobs;
        let slot = jobs.next_slot;
        jobs.next_slot = (slot + 1) % rules.slots;
        jobs.frame.set_job_id(slot << rules.shift);
        self.frame = jobs.frame;
        // Some chips may take it even if sending it is reported as failed.
        let tokens = &mut jobs.slots[slot as usize];
        *tokens = [jobs.pending, tokens[0]];
        jobs.pending = 0;
    }

    pub(super) fn job_sent(&mut self, end: Instant) {
        self.jobs.started = Some(end);
        self.jobs.asked = false;
    }

    pub(super) fn job_failed(&mut self) {
        if let Some(token) = token(self.jobs.slots[self.last_slot()][0]) {
            self.events.push(Event::JobDropped(token));
        }
        // The caller has to send another one.
        self.jobs.started = None;
        self.jobs.asked = false;
    }

    /// Work out which job, chip and core a nonce belongs to.
    pub(super) fn nonce_event(&self, raw: RawNonce) -> Nonce {
        let rules = &self.spec.jobs;
        let low = raw.job & ((1 << rules.low_bits) - 1);
        let (slot, rolled, extra_zero_bits, small_core) = match rules.format {
            JobFormat::Header { .. } => {
                let packed = u16::from_be_bytes([raw.extra, raw.job]);
                (
                    (packed >> rules.low_bits) & 0x1f,
                    Rolled::VersionBits(raw.version_bits.unwrap_or(0)),
                    (packed >> (rules.low_bits + 5)) as u8,
                    Some(low),
                )
            }
            JobFormat::Midstates => (
                (raw.job >> rules.low_bits) as u16,
                Rolled::Midstate(low),
                0,
                None,
            ),
        };
        let slot = if slot < rules.slots as u16 {
            self.jobs.slots[slot as usize]
        } else {
            [0; 2]
        };
        let origin = self.chip.decode_nonce(raw.as_searched(), &self.chain_cx());
        Nonce {
            job: token(slot[0]),
            previous_job: token(slot[1]),
            nonce: raw.nonce,
            rolled,
            extra_zero_bits,
            small_core,
            core: origin.core,
            chip: origin.chip.map(ChipIndex),
        }
    }
}
