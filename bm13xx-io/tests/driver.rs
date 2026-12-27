//! The driver on a simulated chain, in virtual time, with a UART that takes a few bytes at a time and
//! with futures that are dropped wherever they wait.

use std::cell::RefCell;
use std::convert::Infallible;
use std::future::{Future, poll_fn};
use std::pin::pin;
use std::rc::Rc;
use std::task::{Context, Poll, Waker};

use bm13xx::*;
use bm13xx_io::io::{ErrorKind, ErrorType, Read, Write};
use bm13xx_io::{Chain, Clock, Fault, OutputPin, Port};
use bm13xx_sim::{Chain as SimChain, Model};

/// The hardware, with its time.
struct World {
    sim: SimChain,
    now: u64,
    /// Bytes the UART takes at once. 0: it is stuck.
    chunk: usize,
    /// The UART's transmit buffer is free again at this time.
    tx_ready: u64,
    baud: u32,
    /// The next moment something waits for.
    wake: u64,
    fail_writes: u32,
    fail_reads: u32,
}

type Shared = Rc<RefCell<World>>;

struct SimPort(Shared);
struct Half(Shared);
struct SimClock(Shared);
struct ResetPin(Shared);

impl ErrorType for Half {
    type Error = ErrorKind;
}

impl Read for Half {
    async fn read(&mut self, buf: &mut [u8]) -> Result<usize, ErrorKind> {
        poll_fn(|_| {
            let world = &mut *self.0.borrow_mut();
            if world.fail_reads > 0 {
                world.fail_reads -= 1;
                return Poll::Ready(Err(ErrorKind::Other));
            }
            match world.sim.receive(world.now, buf) {
                0 => {
                    let next = world.sim.next_byte_at().unwrap_or(u64::MAX);
                    world.wake = world.wake.min(next);
                    Poll::Pending
                }
                n => Poll::Ready(Ok(n)),
            }
        })
        .await
    }
}

impl Write for Half {
    async fn write(&mut self, buf: &[u8]) -> Result<usize, ErrorKind> {
        poll_fn(|_| {
            let world = &mut *self.0.borrow_mut();
            if world.fail_writes > 0 {
                world.fail_writes -= 1;
                return Poll::Ready(Err(ErrorKind::Other));
            }
            if world.chunk == 0 {
                return Poll::Pending;
            }
            if world.now < world.tx_ready {
                world.wake = world.wake.min(world.tx_ready);
                return Poll::Pending;
            }
            let n = buf.len().min(world.chunk);
            world.sim.transmit(world.now, &buf[..n]);
            world.tx_ready = world.now + (n as u64 * 10_000_000).div_ceil(world.baud as u64);
            Poll::Ready(Ok(n))
        })
        .await
    }

    async fn flush(&mut self) -> Result<(), ErrorKind> {
        poll_fn(|_| {
            let world = &mut *self.0.borrow_mut();
            if world.now < world.tx_ready {
                world.wake = world.wake.min(world.tx_ready);
                return Poll::Pending;
            }
            Poll::Ready(Ok(()))
        })
        .await
    }
}

impl Port for SimPort {
    type Rx<'a> = Half;
    type Tx<'a> = Half;

    fn split(&mut self) -> (Half, Half) {
        (Half(self.0.clone()), Half(self.0.clone()))
    }

    fn set_baud(&mut self, baud: u32) -> Result<(), ErrorKind> {
        let world = &mut *self.0.borrow_mut();
        assert!(world.now >= world.tx_ready, "bytes are still going out");
        world.baud = baud;
        world.sim.set_baud(baud);
        Ok(())
    }
}

impl Clock for SimClock {
    fn now(&self) -> Instant {
        Instant::from_micros(self.0.borrow().now)
    }

    async fn sleep_until(&self, at: Instant) {
        poll_fn(|_| {
            let world = &mut *self.0.borrow_mut();
            if world.now >= at.as_micros() {
                return Poll::Ready(());
            }
            world.wake = world.wake.min(at.as_micros());
            Poll::Pending
        })
        .await;
    }
}

impl embedded_hal::digital::ErrorType for ResetPin {
    type Error = Infallible;
}

impl OutputPin for ResetPin {
    fn set_low(&mut self) -> Result<(), Infallible> {
        let world = &mut *self.0.borrow_mut();
        world.sim.set_reset(world.now, false);
        Ok(())
    }

    fn set_high(&mut self) -> Result<(), Infallible> {
        let world = &mut *self.0.borrow_mut();
        world.sim.set_reset(world.now, true);
        Ok(())
    }
}

type Driver<M> = Chain<M, SimPort, ResetPin, SimClock>;

const CHIPS: u16 = 3;

fn config() -> Config {
    Config {
        chip: &chips::BM1370,
        board: Board {
            chips: CHIPS,
            domains: 1,
            crystal: Hertz::mhz(25),
            reset_baud: 115_200,
            baud: 3_125_000,
            io_drive: IoDrive {
                normal: 0x0001_1111,
                domain_end: None,
            },
            relay: RelayRule::None,
            clock_delay: 0x10,
            analog_mux: 2,
            frequency: (Hertz::mhz(50), Hertz::mhz(600)),
            count: CountPolicy::Exact,
            reset: ResetTiming::default(),
        },
        operating: Operating {
            start: Hertz::khz(62_500),
            target: Hertz::mhz(75),
            version_mask: 0x1fff_e000,
            ticket_difficulty: 256,
        },
        accept_experimental: true,
    }
}

fn driver<M: Machine>(machine: M, chunk: usize) -> (Driver<M>, Shared) {
    let world = Rc::new(RefCell::new(World {
        sim: SimChain::new(Model::Bm1370, CHIPS as usize),
        now: 1,
        chunk,
        tx_ready: 0,
        baud: 115_200,
        wake: u64::MAX,
        fail_writes: 0,
        fail_reads: 0,
    }));
    let chain = Chain::new(
        machine,
        SimPort(world.clone()),
        ResetPin(world.clone()),
        SimClock(world.clone()),
    );
    (chain, world)
}

/// When to drop the future of `next_event`.
#[derive(Clone, Copy)]
enum Drops {
    Never,
    /// Each time it waits.
    Always,
    /// Only the time with this number.
    At(usize),
}

/// Run until the next event, or until `until`. `waits` counts how often the driver had to wait.
fn next<M: Machine>(
    chain: &mut Driver<M>,
    world: &Shared,
    drops: Drops,
    waits: &mut usize,
    until: u64,
) -> Option<Result<M::Event, Fault>> {
    let mut cx = Context::from_waker(Waker::noop());
    loop {
        let mut future = pin!(chain.next_event());
        loop {
            world.borrow_mut().wake = u64::MAX;
            if let Poll::Ready(result) = future.as_mut().poll(&mut cx) {
                return Some(result);
            }
            let drop_it = match drops {
                Drops::Never => false,
                Drops::Always => true,
                Drops::At(n) => *waits == n,
            };
            *waits += 1;
            let world = &mut *world.borrow_mut();
            assert!(world.wake > world.now, "busy waiting");
            if world.wake > until {
                world.now = until;
                return None;
            }
            world.now = world.wake;
            if drop_it {
                break;
            }
        }
    }
}

fn header() -> Job {
    Job::from(protocol::Header {
        version: 0x2000_0000,
        prev_hash: [3; 32],
        merkle_root: [5; 32],
        time: 1,
        bits: 0x1702_4ce1,
    })
}

/// Bring a chain up, send a job, change one clock. Returns every byte that was sent, and how often
/// the driver waited.
fn session(drops: Drops, chunk: usize) -> (Vec<u8>, usize) {
    let (mut chain, world) = driver(Engine::<4>::new(config()).unwrap(), chunk);
    chain.engine_mut().bring_up().unwrap();
    let mut waits = 0;
    loop {
        let event = next(&mut chain, &world, drops, &mut waits, u64::MAX).unwrap();
        match event.expect("no faults") {
            Event::Running { chips } => {
                assert_eq!(chips, CHIPS);
                let engine = chain.engine_mut();
                engine.send_job(&header()).unwrap();
                let clock = SettingValue::HashFrequency(Hertz::khz(87_500));
                engine.set_override(ChipIndex(1), clock).unwrap();
                engine.apply().unwrap();
            }
            Event::Applied(_) => break,
            Event::WorkWanted | Event::Nonce(_) => {}
            event => panic!("{event:?}"),
        }
    }
    let world = world.borrow();
    assert!((world.sim.clock(1) - 87.5e6).abs() < 1.0);
    assert!(world.sim.is_hashing(2));
    (world.sim.bytes().to_vec(), waits)
}

/// Dropped at every place where it can wait, one after the other and all together, the driver sends
/// the very same bytes.
#[test]
fn a_dropped_future_changes_nothing() {
    for chunk in [1, 5, 160] {
        let (bytes, waits) = session(Drops::Never, chunk);
        assert!(session(Drops::Always, chunk).0 == bytes);
        let step = if chunk == 1 { 7 } else { 1 };
        for at in (0..waits).step_by(step) {
            assert!(
                session(Drops::At(at), chunk).0 == bytes,
                "at {at} of {waits}"
            );
        }
        println!("{waits} places to be dropped with {chunk} bytes at a time");
    }
}

/// How the bytes are cut into pieces makes no difference either.
#[test]
fn a_slow_uart_sends_the_same() {
    let whole = session(Drops::Never, 1000).0;
    for chunk in [1, 3, 64] {
        assert!(session(Drops::Never, chunk).0 == whole);
    }
}

fn running(chunk: usize) -> (Driver<Engine<4>>, Shared) {
    let (mut chain, world) = driver(Engine::new(config()).unwrap(), chunk);
    chain.engine_mut().bring_up().unwrap();
    loop {
        let event = next(&mut chain, &world, Drops::Never, &mut 0, u64::MAX);
        if matches!(event, Some(Ok(Event::Running { .. }))) {
            return (chain, world);
        }
    }
}

/// Shutdown works with a UART that takes nothing, and at once.
#[test]
fn shutdown_does_not_wait_for_the_uart() {
    let (mut chain, world) = running(8);
    world.borrow_mut().chunk = 0;
    chain.engine_mut().send_job(&header()).unwrap();
    let until = world.borrow().now + 500;
    while next(&mut chain, &world, Drops::Never, &mut 0, until).is_some() {}
    assert!(!world.borrow().sim.in_reset());
    let now = world.borrow().now;
    chain.shutdown().unwrap();
    assert!(world.borrow().sim.in_reset());
    assert_eq!(world.borrow().now, now);
    assert_eq!(chain.engine().phase(), Phase::Down);
    // And it can be brought up again.
    world.borrow_mut().chunk = 8;
    chain.engine_mut().bring_up().unwrap();
    loop {
        let event = next(&mut chain, &world, Drops::Never, &mut 0, u64::MAX);
        match event.unwrap().unwrap() {
            Event::Running { .. } => break,
            Event::BringUpFailed(error) => panic!("{error:?}"),
            _ => {}
        }
    }
}

/// A UART that stops taking bytes: the engine notices after a second and goes to reset.
#[test]
fn a_stuck_uart_ends_in_reset() {
    let (mut chain, world) = running(8);
    world.borrow_mut().chunk = 0;
    chain.engine_mut().send_job(&header()).unwrap();
    let start = world.borrow().now;
    loop {
        let event = next(&mut chain, &world, Drops::Always, &mut 0, u64::MAX);
        if event.unwrap() == Ok(Event::LinkLost) {
            break;
        }
    }
    while next(&mut chain, &world, Drops::Never, &mut 0, start + 20_000_000).is_some() {}
    assert!(world.borrow().sim.in_reset());
}

/// Errors are reported and do not end anything.
#[test]
fn uart_errors_are_survived() {
    let (mut chain, world) = running(8);
    let mut faults = Vec::new();
    for round in 1..7 {
        {
            let mut world = world.borrow_mut();
            world.fail_writes = (round % 3 == 0) as u32;
            world.fail_reads = (round % 3 != 0) as u32 * round;
        }
        let engine = chain.engine_mut();
        let clock = SettingValue::HashFrequency(Hertz::khz(75_000 + 6_250 * round));
        engine.set_default(clock).unwrap();
        engine.apply().unwrap();
        loop {
            let event = next(&mut chain, &world, Drops::Never, &mut 0, u64::MAX);
            match event.unwrap() {
                Ok(Event::Applied(_)) => break,
                Ok(Event::WorkWanted | Event::Nonce(_)) => {}
                Ok(event) => panic!("{event:?}"),
                Err(fault) => faults.push(fault),
            }
        }
        for i in 0..CHIPS as usize {
            let clock = world.borrow().sim.clock(i);
            assert!((clock - 75e6 - 6.25e6 * round as f64).abs() < 1.0);
        }
    }
    let count = |fault| faults.iter().filter(|&&f| f == fault).count();
    assert_eq!(count(Fault::Write(ErrorKind::Other)), 2);
    assert_eq!(count(Fault::Read(ErrorKind::Other)), 1 + 2 + 4 + 5);
}

/// The caller was busy for a while. An answer that came meanwhile is not taken for a missing one.
#[test]
fn an_answer_that_came_during_a_pause_counts() {
    let (mut chain, world) = running(160);
    let from = Chips::One(ChipIndex(1));
    chain.engine_mut().read_register(from, 0x00).unwrap();
    // Until the question is out.
    let until = world.borrow().now + 25;
    while next(&mut chain, &world, Drops::Never, &mut 0, until).is_some() {}
    world.borrow_mut().now += 700_000;
    let sent = world.borrow().sim.bytes().len();
    loop {
        match next(&mut chain, &world, Drops::Never, &mut 0, u64::MAX).unwrap() {
            Ok(Event::Register { value, .. }) => break assert_eq!(value >> 16, 0x1370),
            Ok(Event::WorkWanted) => {}
            other => panic!("{other:?}"),
        }
    }
    assert_eq!(world.borrow().sim.bytes().len(), sent, "asked again");
    assert_eq!(chain.engine().counters().unexpected_replies, 0);
}

/// The same driver finds out which chips there are.
#[test]
fn detection() {
    let detector = Detector::new(chips::ALL, 115_200, ResetTiming::default());
    let (mut chain, world) = driver(detector, 3);
    let found = next(&mut chain, &world, Drops::Always, &mut 0, u64::MAX);
    match found.unwrap().unwrap() {
        Detected::Chain { chip, count, .. } => {
            assert_eq!((chip.spec().name, count), ("BM1370", CHIPS));
        }
        other => panic!("{other:?}"),
    }
    assert!(world.borrow().sim.in_reset());
}
