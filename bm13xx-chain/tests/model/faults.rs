//! The driver on a serial port that breaks: whichever command breaks, and however, running the
//! broken operation again leaves the chips as if nothing had.

use super::*;
use bm13xx_chain::known::{Known, Setting};
use std::collections::BTreeSet;
use std::future::{pending, Future};
use std::pin::pin;
use std::task::{Context, Poll, Waker};

/// The error of a broken write.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Broken;

impl core::fmt::Display for Broken {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str("broken")
    }
}

impl std::error::Error for Broken {}

impl embedded_io::Error for Broken {
    fn kind(&self) -> embedded_io::ErrorKind {
        embedded_io::ErrorKind::Other
    }
}

/// How much of a command leaves the host when its write breaks.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Sent {
    Nothing,
    Half,
    All,
}

/// How a write, or a delay, breaks.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Fault {
    /// The write returns an error.
    Error(Sent),
    /// The write never ends and the caller gives the operation up.
    GivenUp(Sent),
    /// The caller gives the operation up during a delay.
    GivenUpWaiting,
}

pub const FAULTS: [Fault; 7] = [
    Fault::Error(Sent::Nothing),
    Fault::Error(Sent::Half),
    Fault::Error(Sent::All),
    Fault::GivenUp(Sent::Nothing),
    Fault::GivenUp(Sent::Half),
    Fault::GivenUp(Sent::All),
    Fault::GivenUpWaiting,
];

/// What breaks, and what the driver did.
#[derive(Default)]
pub struct Line {
    pub writes: Cell<usize>,
    pub delays: Cell<usize>,
    /// The write, or the delay, that breaks, counted from the first one.
    pub breaks: Cell<Option<(usize, Fault)>>,
    /// The registers written.
    pub registers: RefCell<BTreeSet<u8>>,
}

impl Line {
    /// The writes, or the delays, so far, whichever `fault` breaks.
    pub fn count(&self, fault: Fault) -> usize {
        match fault {
            Fault::GivenUpWaiting => self.delays.get(),
            _ => self.writes.get(),
        }
    }
}

/// The host's serial port, one write of which breaks.
pub struct FaultyUart<M: Model> {
    inner: Uart<M>,
    line: Rc<Line>,
}

impl<M: Model> embedded_io_async::ErrorType for FaultyUart<M> {
    type Error = Broken;
}

impl<M: Model> Read for FaultyUart<M> {
    async fn read(&mut self, buf: &mut [u8]) -> Result<usize, Broken> {
        Ok(self.inner.read(buf).await.unwrap())
    }
}

impl<M: Model> ReadReady for FaultyUart<M> {
    fn read_ready(&mut self) -> Result<bool, Broken> {
        Ok(self.inner.read_ready().unwrap())
    }
}

impl<M: Model> Write for FaultyUart<M> {
    async fn write(&mut self, buf: &[u8]) -> Result<usize, Broken> {
        let n = self.line.writes.replace(self.line.writes.get() + 1);
        if buf.len() == 11 && matches!(buf[2], 0x41 | 0x51) {
            self.line.registers.borrow_mut().insert(buf[5]);
        }
        let (sent, error) = match self.line.breaks.get() {
            Some((at, Fault::Error(sent))) if at == n => (sent, true),
            Some((at, Fault::GivenUp(sent))) if at == n => (sent, false),
            _ => return Ok(self.inner.write(buf).await.unwrap()),
        };
        let sent = match sent {
            Sent::Nothing => 0,
            Sent::Half => buf.len() / 2,
            Sent::All => buf.len(),
        };
        self.inner.write(&buf[..sent]).await.unwrap();
        if !error {
            pending::<()>().await;
        }
        Err(Broken)
    }

    async fn flush(&mut self) -> Result<(), Broken> {
        Ok(())
    }
}

impl<M: Model> Baud for FaultyUart<M> {
    fn set_baudrate(&mut self, baudrate: u32) {
        self.inner.set_baudrate(baudrate);
    }
}

/// Time that passes, one delay of which the caller does not wait for.
pub struct FaultyDelay<M: Model> {
    inner: Delay<M>,
    line: Rc<Line>,
}

impl<M: Model> DelayNs for FaultyDelay<M> {
    async fn delay_ns(&mut self, ns: u32) {
        let n = self.line.delays.replace(self.line.delays.get() + 1);
        if self.line.breaks.get() == Some((n, Fault::GivenUpWaiting)) {
            pending::<()>().await;
        }
        self.inner.delay_ns(ns).await;
    }

    async fn delay_ms(&mut self, ms: u32) {
        let n = self.line.delays.replace(self.line.delays.get() + 1);
        if self.line.breaks.get() == Some((n, Fault::GivenUpWaiting)) {
            pending::<()>().await;
        }
        self.inner.0.run(u64::from(ms) * 1_000_000);
    }
}

pub type FaultyDriver<A, M> = Chain<A, FaultyUart<M>, Busy<M>, Reset<M>, FaultyDelay<M>>;

/// A chain of `count` chips on a serial port that may break.
pub async fn connect_faulty<A: Asic + Clone, M: Model>(
    asic: A,
    model: M,
    count: usize,
) -> (FaultyDriver<A, M>, Rc<Board<M>>, Rc<Line>) {
    let board = Board::new(model, count);
    let line = Rc::new(Line::default());
    let uart = FaultyUart {
        inner: Uart {
            board: board.clone(),
            baudrate: 115_200,
        },
        line: line.clone(),
    };
    let delay = FaultyDelay {
        inner: Delay(board.clone()),
        line: line.clone(),
    };
    let chain = Chain::enumerate(asic, uart, Busy(board.clone()), Reset(board.clone()), delay)
        .await
        .unwrap();
    assert_eq!(chain.asic_cnt, count);
    (chain, board, line)
}

/// Polls an operation, which only waits when it breaks: it is then given up (`None`).
pub fn run_or_give_up<F: Future>(operation: F) -> Option<F::Output> {
    match pin!(operation).poll(&mut Context::from_waker(Waker::noop())) {
        Poll::Ready(output) => Some(output),
        Poll::Pending => None,
    }
}

/// Runs an operation until it succeeds, as often as it takes: once, or twice when it breaks.
macro_rules! until_done {
    ($operation:expr) => {{
        let mut tries = 0;
        loop {
            tries += 1;
            assert!(tries <= 2, "broken twice");
            if let Some(Ok(output)) = run_or_give_up($operation) {
                break output;
            }
        }
    }};
}

/// The core register that counts the jobs.
const JOB_VALID_CNT: u8 = 9;

/// What the chips are set to.
#[derive(Debug, PartialEq)]
pub struct Settings {
    registers: Vec<(usize, u8, u32)>,
    core_registers: Vec<(usize, u8, Option<u16>)>,
    frequencies: Vec<u64>,
    baudrate: u32,
}

impl Settings {
    /// Of the `count` chips of `board`, with their `registers`.
    pub fn of<M: Model>(board: &Board<M>, count: usize, registers: &BTreeSet<u8>) -> Self {
        let chips = board.chips.borrow();
        let each = |ids: Vec<u8>| {
            (0..count).flat_map(move |i| ids.clone().into_iter().map(move |id| (i, id)))
        };
        Self {
            registers: each(registers.iter().copied().collect())
                .map(|(i, addr)| (i, addr, chips.read_register(i, addr).unwrap()))
                .collect(),
            // but the jobs received, which a job sent again adds to
            core_registers: each((0..32).filter(|&id| id != JOB_VALID_CNT).collect())
                .map(|(i, id)| (i, id, chips.read_core_register(i, 0, id)))
                .collect(),
            frequencies: (0..count).map(|i| chips.core_frequency_hz(i, 0)).collect(),
            baudrate: chips.baudrate(),
        }
    }
}

/// The operations of a bring-up, in order.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Step {
    Init,
    Baudrate(u32),
    ResetCores,
    Frequency,
    SplitNonces,
    VersionRolling,
}

const BRING_UP: [Step; 7] = [
    Step::Init,
    Step::Baudrate(1_000_000),
    Step::Baudrate(3_125_000),
    Step::ResetCores,
    Step::Frequency,
    Step::SplitNonces,
    Step::VersionRolling,
];

async fn run_step<A: Asic + Clone, M: Model>(
    chain: &mut FaultyDriver<A, M>,
    step: Step,
) -> Result<(), bm13xx_chain::Error<Broken, Infallible, Infallible>> {
    match step {
        Step::Init => chain.init(256).await,
        Step::Baudrate(baudrate) => chain.change_baudrate(baudrate).await,
        Step::ResetCores => chain.reset_all_cores().await,
        Step::Frequency => chain.set_hash_freq(HertzU64::MHz(200)).await,
        Step::SplitNonces => chain.split_nonce_between_chips().await,
        Step::VersionRolling => chain.enable_version_rolling(0x1fff_e000).await,
    }
}

/// Breaks each command and each delay of a bring-up in turn, runs the operation it broke again,
/// and compares the chips with those of a bring-up where nothing broke. `rolling` tells whether
/// the chips roll the version.
async fn check_broken_bring_ups<A: Asic + Clone, M: Model>(
    name: &str,
    asic: fn() -> A,
    model: fn() -> M,
    rolling: bool,
) {
    const COUNT: usize = 3;
    let steps = &BRING_UP[..BRING_UP.len() - usize::from(!rolling)];
    let mut wrong = vec![];
    for fault in FAULTS {
        let (mut chain, board, line) = connect_faulty(asic(), model(), COUNT).await;
        let start = line.count(fault);
        for &step in steps {
            run_step(&mut chain, step).await.unwrap();
        }
        let end = line.count(fault);
        let registers = line.registers.borrow().clone();
        let expected = Settings::of(&board, COUNT, &registers);
        let mut differs = 0;
        for at in start..end {
            let (mut chain, board, line) = connect_faulty(asic(), model(), COUNT).await;
            line.breaks.set(Some((at, fault)));
            let mut broken = None;
            for &step in steps {
                let before = line.count(fault);
                until_done!(run_step(&mut chain, step));
                if (before..line.count(fault)).contains(&at) {
                    broken = Some(step);
                }
            }
            for index in 0..COUNT {
                assert_eq!(chain.verify_settings(index).await, Ok(Some(true)));
            }
            if Settings::of(&board, COUNT, &registers) != expected {
                differs += 1;
                wrong.push((fault, at - start, broken));
            }
        }
        println!(
            "{name} {fault:?}: {differs} of {} leave other settings",
            end - start
        );
    }
    assert!(wrong.is_empty(), "{name}: {} {wrong:?}", wrong.len());
}

macro_rules! broken_bring_ups {
    ($($name:ident: $asic:expr, $model:expr, $rolling:expr;)*) => { $(
        #[tokio::test]
        async fn $name() {
            check_broken_bring_ups(stringify!($name), || $asic, || $model, $rolling).await;
        }
    )* };
}

broken_bring_ups! {
    bm1362_is_brought_up_whatever_breaks: bm1362::BM1362::default(), bm1362::model::Bm1362, true;
    bm1366_is_brought_up_whatever_breaks: bm1366::BM1366::default(), bm1366::model::Bm1366, true;
    bm1368_is_brought_up_whatever_breaks: bm1368::BM1368::default(), bm1368::model::Bm1368, true;
    bm1370_is_brought_up_whatever_breaks: bm1370::BM1370::default(), bm1370::model::Bm1370, true;
    bm1372_is_brought_up_whatever_breaks: bm1372::BM1372::default(), bm1372::model::Bm1372, true;
    bm1397_is_brought_up_whatever_breaks: bm1397::BM1397::default(), bm1397::model::Bm1397, false;
}

/// Lets the delay of a step pass, and checks that no chip moved by more than a step.
fn pass<M: Model>(board: &Board<M>, before: &mut Vec<f64>, delay_ms: u32) {
    let now = mhz(board);
    for (before, now) in before.iter().zip(&now) {
        assert!((before - now).abs() < 9.5, "{before} to {now} MHz");
    }
    *before = now;
    board.run(u64::from(delay_ms) * 1_000_000);
}

/// What a miner does once the chips mine: jobs, the frequency of each chip then of the chain
/// around the one that keeps its own, a sensor meanwhile, and the other settings. Returns the
/// reading of the sensor.
async fn run_operations<A: Asic + Clone, M: Model>(
    chain: &mut FaultyDriver<A, M>,
    board: &Board<M>,
    rolling: bool,
) -> Option<f32> {
    let work = BITCOIN_BLOCKS_0_TO_2[1];
    let mut before = mhz(board);
    let targets = [
        HertzU64::MHz(225),
        HertzU64::MHz(200),
        HertzU64::kHz(212_500),
    ];
    let mut ramp = ChipFreqsRamp::new(targets, HertzU64::kHz(6250), 5);
    let mut read = SensorRead::new(1, Sensor::DieTemp);
    let mut value = None;
    while let Some(step) = until_done!(chain.chip_hash_freqs_step(&mut ramp)) {
        pass(board, &mut before, step.delay_ms);
        if value.is_none() {
            match until_done!(chain.poll_sensor(&mut read)) {
                SensorPoll::Wait { delay_ms } => board.run(u64::from(delay_ms) * 1_000_000),
                SensorPoll::Done(celsius) => value = Some(celsius),
            }
        }
        until_done!(chain.send_job(
            work.version,
            work.prev_block_header_hash,
            work.merkle_root,
            work.n_bits,
            work.n_time,
        ));
    }
    chain.set_chip_own_hash_freq(2, Some(HertzU64::kHz(206_250)));
    let mut ramp = HashFreqRamp::new(HertzU64::kHz(218_750));
    while let Some(step) = until_done!(chain.hash_freq_step(&mut ramp)) {
        pass(board, &mut before, step.delay_ms);
    }
    until_done!(chain.set_ticket_mask(512));
    if rolling {
        until_done!(chain.enable_version_rolling(0x00ff_e000));
    }
    until_done!(chain.reset_chip_cores(1));
    for index in 0..chain.asic_cnt {
        assert_eq!(until_done!(chain.verify_settings(index)), Some(true));
    }
    while value.is_none() {
        match until_done!(chain.poll_sensor(&mut read)) {
            SensorPoll::Wait { delay_ms } => board.run(u64::from(delay_ms) * 1_000_000),
            SensorPoll::Done(celsius) => value = Some(celsius),
        }
    }
    value.flatten()
}

/// All the chips have the last job, and the driver gets its nonces.
async fn check_nonces<A: Asic + Clone, M: Model>(chain: &mut FaultyDriver<A, M>, board: &Board<M>) {
    board.hashes_per_ms.set(50);
    board.chips.borrow_mut().set_easy_bits(Some(2));
    let mut nonces = 0;
    for step in 0..20 {
        // the last ones only let the responses come
        if step == 10 {
            board.hashes_per_ms.set(0);
        }
        board.run(1_000_000);
        while let Some(response) = chain.poll_response().await.unwrap() {
            // or a late answer to a read that broke
            nonces += u32::from(!matches!(response, ResponseType::Reg(_)));
        }
    }
    let chips = board.chips.borrow();
    let returned = (0..chain.asic_cnt).map(|index| chips.chip(index).unwrap().nonces());
    assert!(returned.clone().all(|count| count > 0));
    assert_eq!(nonces, returned.sum());
}

/// Breaks each command and each delay of a chain that mines in turn, runs the step it broke
/// again, and compares the chips and the sensor with those of a chain where nothing broke.
async fn check_broken_operations<A: Asic + Clone, M: Model>(
    name: &str,
    asic: fn() -> A,
    model: fn() -> M,
    rolling: bool,
) {
    const COUNT: usize = 3;
    let running = async || {
        let (mut chain, board, line) = connect_faulty(asic(), model(), COUNT).await;
        for &step in &BRING_UP[..BRING_UP.len() - usize::from(!rolling)] {
            run_step(&mut chain, step).await.unwrap();
        }
        board.chips.borrow_mut().set_die_temperature(1, 61.0);
        (chain, board, line)
    };
    let mut wrong = vec![];
    for fault in FAULTS {
        let (mut chain, board, line) = running().await;
        let start = line.count(fault);
        let sensor = run_operations(&mut chain, &board, rolling).await;
        let end = line.count(fault);
        assert_eq!(mhz(&board), [218.75, 218.75, 206.25]);
        let registers = line.registers.borrow().clone();
        let expected = Settings::of(&board, COUNT, &registers);
        check_nonces(&mut chain, &board).await;
        let mut differs = 0;
        for at in start..end {
            let (mut chain, board, line) = running().await;
            line.breaks.set(Some((at, fault)));
            let read = run_operations(&mut chain, &board, rolling).await;
            if read != sensor || Settings::of(&board, COUNT, &registers) != expected {
                differs += 1;
                wrong.push((fault, at - start));
            }
            check_nonces(&mut chain, &board).await;
        }
        println!(
            "{name} {fault:?}: {differs} of {} leave other settings",
            end - start
        );
    }
    assert!(wrong.is_empty(), "{name}: {} {wrong:?}", wrong.len());
}

macro_rules! broken_operations {
    ($($name:ident: $asic:expr, $model:expr, $rolling:expr;)*) => { $(
        #[tokio::test]
        async fn $name() {
            check_broken_operations(stringify!($name), || $asic, || $model, $rolling).await;
        }
    )* };
}

broken_operations! {
    bm1362_runs_whatever_breaks: bm1362::BM1362::default(), bm1362::model::Bm1362, true;
    bm1366_runs_whatever_breaks: bm1366::BM1366::default(), bm1366::model::Bm1366, true;
    bm1368_runs_whatever_breaks: bm1368::BM1368::default(), bm1368::model::Bm1368, true;
    bm1370_runs_whatever_breaks: bm1370::BM1370::default(), bm1370::model::Bm1370, true;
    bm1372_runs_whatever_breaks: bm1372::BM1372::default(), bm1372::model::Bm1372, true;
    bm1397_runs_whatever_breaks: bm1397::BM1397::default(), bm1397::model::Bm1397, false;
}

/// Breaks each command and each delay of a baud rate change in turn. The caller does not run it
/// again and goes on: whichever rate the chips are at, they still take the commands and answer.
async fn check_abandoned_baudrate_changes<A: Asic + Clone, M: Model>(
    asic: fn() -> A,
    model: fn() -> M,
) {
    const COUNT: usize = 3;
    for fault in FAULTS {
        for at in 0.. {
            let (mut chain, board, line) = connect_faulty(asic(), model(), COUNT).await;
            chain.init(256).await.unwrap();
            chain.change_baudrate(1_000_000).await.unwrap();
            let start = line.count(fault);
            line.breaks.set(Some((start + at, fault)));
            let broken = !matches!(
                run_or_give_up(chain.change_baudrate(3_125_000)),
                Some(Ok(()))
            );
            if !broken {
                break;
            }
            chain.set_hash_freq(HertzU64::MHz(200)).await.unwrap();
            for index in 0..COUNT {
                let hz = board.chips.borrow().core_frequency_hz(index, 0);
                assert_eq!(hz, 200_000_000, "{fault:?} at {at}: chip {index}");
                let id = chain.read_register(index, 0x00).await.unwrap();
                assert_eq!(id, Some(board.register(index, 0x00)));
            }
        }
    }
}

#[tokio::test]
async fn an_abandoned_baudrate_change_keeps_the_chips_in_reach() {
    check_abandoned_baudrate_changes(bm1362::BM1362::default, || bm1362::model::Bm1362).await;
    check_abandoned_baudrate_changes(bm1366::BM1366::default, || bm1366::model::Bm1366).await;
    check_abandoned_baudrate_changes(bm1368::BM1368::default, || bm1368::model::Bm1368).await;
    check_abandoned_baudrate_changes(bm1370::BM1370::default, || bm1370::model::Bm1370).await;
    check_abandoned_baudrate_changes(bm1372::BM1372::default, || bm1372::model::Bm1372).await;
    check_abandoned_baudrate_changes(bm1397::BM1397::default, || bm1397::model::Bm1397).await;
}

#[tokio::test]
async fn the_settings_of_each_chip_are_known() {
    let (mut chain, board, line) =
        connect_faulty(bm1370::BM1370::default(), bm1370::model::Bm1370, 3).await;
    let known = |chain: &FaultyDriver<_, _>, index| {
        Setting::ALL.map(|setting| chain.known_setting(index, setting))
    };
    assert_eq!(known(&chain, 1), [Known::Unknown; 5]);
    for step in BRING_UP {
        run_step(&mut chain, step).await.unwrap();
    }
    let register = |index, setting: Setting| board.register(index, setting.reg_addr());
    let is_ticket_mask = |known| known == Known::Assumed(register(0, Setting::TicketMask));
    for index in 0..3 {
        assert!(known(&chain, index)
            .iter()
            .all(|k| matches!(k, Known::Assumed(_))));
        assert!(is_ticket_mask(
            chain.known_setting(index, Setting::TicketMask)
        ));
        assert_eq!(chain.verify_settings(index).await, Ok(Some(true)));
        assert!(known(&chain, index)
            .iter()
            .all(|k| matches!(k, Known::Verified(_))));
    }

    // a broken write to one chip leaves only that setting of that chip in doubt
    let targets = [200, 206, 200].map(HertzU64::MHz);
    let step = HertzU64::MHz(6);
    line.breaks
        .set(Some((line.writes.get() + 1, Fault::Error(Sent::Nothing))));
    let error = chain.set_chip_hash_freqs(&targets, step, 0).await;
    assert_eq!(error, Err(bm13xx_chain::Error::Io(Broken)));
    assert_eq!(chain.known_setting(1, Setting::HashPll), Known::Unknown);
    assert!(matches!(
        chain.known_setting(0, Setting::HashPll),
        Known::Verified(_)
    ));
    assert!(matches!(
        chain.known_setting(1, Setting::TicketMask),
        Known::Verified(_)
    ));
    assert_eq!(chain.verify_settings(1).await, Ok(Some(false)));
    chain.set_chip_hash_freqs(&targets, step, 0).await.unwrap();
    assert_eq!(chain.verify_settings(1).await, Ok(Some(true)));

    // a chip that lost a setting by itself
    board.chips.borrow_mut().write_register(2, 0x14, 0);
    assert_eq!(chain.verify_settings(2).await, Ok(Some(false)));
    assert_eq!(chain.known_setting(2, Setting::TicketMask), Known::Unknown);
    chain.set_ticket_mask(256).await.unwrap();
    assert_eq!(chain.verify_settings(2).await, Ok(Some(true)));

    chain.reset().await.unwrap();
    assert_eq!(known(&chain, 1), [Known::Unknown; 5]);
}
