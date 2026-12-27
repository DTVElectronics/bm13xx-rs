//! The loop that does what a state machine asks for.

use core::future::pending;
use core::task::Poll;

use bm13xx::protocol::MAX_TRANSMIT;
use bm13xx::{Instant, Level, Machine, Output};
use embassy_futures::poll_once;
use embassy_futures::select::{Either3, select3};
use embedded_hal::digital::{OutputPin, PinState};
use embedded_io_async::{ErrorKind, Read, Write};

use crate::port::kind;
use crate::{Clock, Port};

/// Something the hardware could not do.
///
/// It has been dealt with: the state machine knows, and decides what to do about it. Keep calling
/// [`Chain::next_event`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Fault {
    /// Reading from the UART.
    Read(ErrorKind),
    /// Writing to the UART.
    Write(ErrorKind),
    /// Changing its baud rate.
    Baud(ErrorKind),
    /// Driving the reset pin.
    Reset,
}

impl core::fmt::Display for Fault {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::Read(kind) => write!(f, "reading from the UART failed: {kind:?}"),
            Self::Write(kind) => write!(f, "writing to the UART failed: {kind:?}"),
            Self::Baud(kind) => write!(f, "changing the baud rate failed: {kind:?}"),
            Self::Reset => f.write_str("driving the reset pin failed"),
        }
    }
}

impl core::error::Error for Fault {}

/// What is under way. Kept here and not in a future, so that nothing is lost if one is dropped.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Action {
    None,
    /// The frame, from this byte on.
    Write(usize),
    /// All bytes are written. Wait until they are out.
    Flush,
    /// The same, then change the baud rate.
    Baud(u32),
}

/// How long to leave a UART alone that only returns errors, in microseconds.
const READ_PAUSE: u32 = 10_000;

/// A chain of chips behind a UART and a reset pin.
///
/// `M` is what runs it: an [`Engine`](bm13xx::Engine), or a [`Detector`](bm13xx::Detector) that finds
/// out which chips there are.
pub struct Chain<M, P, R, C> {
    machine: M,
    port: P,
    reset: R,
    clock: C,
    action: Action,
    frame: [u8; MAX_TRANSMIT],
    len: usize,
    rx: [u8; 64],
    /// Received bytes the machine has not taken yet.
    unread: core::ops::Range<usize>,
    /// Errors in a row, and when to read again.
    read_errors: u8,
    read_after: Instant,
}

impl<M, P, R, C> Chain<M, P, R, C>
where
    M: Machine,
    P: Port,
    R: OutputPin,
    C: Clock,
{
    /// Put the parts together. `reset` is the chips' reset pin, which resets while it is low.
    pub fn new(machine: M, port: P, reset: R, clock: C) -> Self {
        Self {
            machine,
            port,
            reset,
            clock,
            action: Action::None,
            frame: [0; MAX_TRANSMIT],
            len: 0,
            rx: [0; 64],
            unread: 0..0,
            read_errors: 0,
            read_after: Instant::from_micros(0),
        }
    }

    /// The engine, to ask it something.
    pub fn engine(&self) -> &M {
        &self.machine
    }

    /// The engine, to give it commands. They take effect while [`next_event`](Self::next_event) is
    /// awaited.
    pub fn engine_mut(&mut self) -> &mut M {
        &mut self.machine
    }

    /// Take everything apart. Assert reset first, with [`shutdown`](Self::shutdown).
    pub fn into_parts(self) -> (M, P, R, C) {
        (self.machine, self.port, self.reset, self.clock)
    }

    /// Hold the chips in reset, now. A stuck UART cannot delay this, and nothing has to be awaited.
    ///
    /// If the pin cannot be driven, the engine tries again while [`next_event`](Self::next_event) is
    /// awaited.
    pub fn shutdown(&mut self) -> Result<(), Fault> {
        let driven = self.reset.set_low();
        self.action = Action::None;
        self.unread = 0..0;
        self.machine.shutdown();
        driven.map_err(|_| Fault::Reset)
    }

    /// Run the chain until something happens.
    ///
    /// Everything happens in here: nothing is sent or received while this is not awaited. The future
    /// may be dropped at any time, for instance by a `select`; the next call goes on where it was, in
    /// the middle of a frame if need be. Do not leave a long pause, though: received bytes pile up,
    /// and the chips may give up on a frame that is cut in half. What arrived during a pause is looked
    /// at before anything is called late.
    ///
    /// An error is a report like an event, not an end; see [`Fault`].
    pub async fn next_event(&mut self) -> Result<M::Event, Fault> {
        self.catch_up()?;
        loop {
            self.hand_over();
            match self.poll()? {
                Step::Event(event) => return Ok(event),
                Step::Again => {}
                // Polling has made room for the rest.
                Step::Wait(_) if !self.unread.is_empty() => {}
                Step::Wait(deadline) => self.wait(deadline).await?,
            }
        }
    }

    /// Give the machine what has been received, as much as it takes.
    fn hand_over(&mut self) {
        if !self.unread.is_empty() {
            let bytes = &self.rx[self.unread.clone()];
            self.unread.start += self.machine.receive(self.clock.now(), bytes);
        }
    }

    /// Receive what is already there. After a pause the machine would otherwise see the time first,
    /// and take an answer that came long ago for a missing one.
    fn catch_up(&mut self) -> Result<(), Fault> {
        loop {
            self.hand_over();
            if !self.unread.is_empty() || self.clock.now() < self.read_after {
                return Ok(());
            }
            let (mut rx, _) = self.port.split();
            let received = poll_once(rx.read(&mut self.rx)).map(|it| it.map_err(kind));
            drop(rx);
            match received {
                Poll::Ready(received) => self.received(received)?,
                Poll::Pending => return Ok(()),
            }
        }
    }

    /// Ask the machine what to do. What can be done at once is done here.
    fn poll(&mut self) -> Result<Step<M::Event>, Fault> {
        // If there is a new action although another one is under way, the machine has given up on
        // that one.
        match self.machine.poll_output(self.clock.now()) {
            Output::Transmit(bytes) => {
                self.len = bytes.len().min(self.frame.len());
                self.frame[..self.len].copy_from_slice(&bytes[..self.len]);
                self.action = Action::Write(0);
            }
            Output::SetBaud(baud) => self.action = Action::Baud(baud),
            Output::SetReset(level) => {
                self.action = Action::None;
                let state = PinState::from(level == Level::High);
                let driven = self.reset.set_state(state).map_err(|_| Fault::Reset);
                self.report(driven)?;
            }
            Output::Event(event) => return Ok(Step::Event(event)),
            Output::WaitUntil(deadline) => return Ok(Step::Wait(Some(deadline))),
            Output::Idle => return Ok(Step::Wait(None)),
        }
        Ok(Step::Again)
    }

    /// Tell the machine what became of its action.
    fn report(&mut self, result: Result<(), Fault>) -> Result<(), Fault> {
        self.action = Action::None;
        let now = self.clock.now();
        match result {
            Ok(()) => self.machine.action_done(now),
            Err(_) => self.machine.action_failed(now),
        }
        result
    }

    /// Get on with the action and receive, until one of them has got somewhere or it is time.
    async fn wait(&mut self, deadline: Option<Instant>) -> Result<(), Fault> {
        let happened = self.first_to_happen(deadline).await;
        let done = match happened {
            Either3::First(done) => done,
            Either3::Second(received) => return self.received(received),
            Either3::Third(()) => return Ok(()),
        };
        match (done, self.action) {
            (Err(kind), Action::Baud(_)) => self.report(Err(Fault::Baud(kind))),
            (Err(kind), _) => self.report(Err(Fault::Write(kind))),
            (Ok(0), Action::Write(_)) => self.report(Err(Fault::Write(ErrorKind::WriteZero))),
            (Ok(sent), Action::Write(from)) => {
                let from = from + sent;
                self.action = if from < self.len {
                    Action::Write(from)
                } else {
                    Action::Flush
                };
                Ok(())
            }
            (Ok(_), Action::Baud(baud)) => {
                let changed = self.port.set_baud(baud).map_err(Fault::Baud);
                self.report(changed)
            }
            (Ok(_), Action::Flush | Action::None) => self.report(Ok(())),
        }
    }

    async fn first_to_happen(
        &mut self,
        deadline: Option<Instant>,
    ) -> Either3<Result<usize, ErrorKind>, Result<usize, ErrorKind>, ()> {
        let (mut rx, mut tx) = self.port.split();
        let act = async {
            match self.action {
                Action::None => pending().await,
                Action::Write(from) => tx.write(&self.frame[from..self.len]).await.map_err(kind),
                Action::Flush | Action::Baud(_) => tx.flush().await.map(|()| 0).map_err(kind),
            }
        };
        let read = async {
            if self.clock.now() < self.read_after {
                self.clock.sleep_until(self.read_after).await;
            }
            rx.read(&mut self.rx).await.map_err(kind)
        };
        let time = async {
            match deadline {
                Some(deadline) => self.clock.sleep_until(deadline).await,
                None => pending().await,
            }
        };
        // The order matters: a line that never stops talking must not keep a frame from going out.
        // The other way round it cannot happen, because frames are short.
        select3(act, read, time).await
    }

    fn received(&mut self, received: Result<usize, ErrorKind>) -> Result<(), Fault> {
        let error = match received {
            Ok(n) if n > 0 => {
                self.unread = 0..n;
                self.read_errors = 0;
                return Ok(());
            }
            Ok(_) => ErrorKind::BrokenPipe,
            Err(kind) => kind,
        };
        // One error, such as an overrun, says nothing about the next byte. Many in a row would keep
        // everything else from running.
        self.read_errors = self.read_errors.saturating_add(1);
        if self.read_errors > 1 {
            self.read_after = self.clock.now().after(READ_PAUSE);
        }
        Err(Fault::Read(error))
    }
}

/// What came of polling the machine.
enum Step<E> {
    Event(E),
    /// Something was done, or is to be done now. Poll again.
    Again,
    /// Nothing to do until then, or until something arrives.
    Wait(Option<Instant>),
}
