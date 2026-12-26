//! Try a chain from the command line, on a serial port or simulated.
//!
//! ```text
//! cargo run --example cli --features tokio-serial -- sim:bm1370 detect
//! cargo run --example cli --features tokio-serial -- /dev/ttyUSB0 mine board=s21-xp reset=rts mhz=300
//! ```
//!
//! What it mines is a made-up job: this is for looking at chips, not for earning money.

use std::collections::HashMap;
use std::error::Error;
use std::process::ExitCode;
use std::time::Duration;

use bm13xx::pattern::{BITCOIN_BLOCKS_0_TO_2, PatternTest};
use bm13xx::protocol::Header;
use bm13xx::share::check;
use bm13xx::stats::NonceStats;
use bm13xx::*;
use bm13xx_io::{Chain, OutputPin, Port, SerialPort, TokioClock};
use bm13xx_sim::Model;
use tokio_serial::SerialPort as _;

#[path = "common/sim_port.rs"]
mod sim_port;
use sim_port::{SimPort, SimReset};

const USAGE: &str = "\
usage: cli PORT COMMAND [OPTION=VALUE]...

PORT      a serial port, or sim:CHIP for a simulated chain, such as sim:bm1370
COMMAND   detect    say which chips answer
          mine      bring the chain up, mine a made-up job, print what happens
          status    bring the chain up, print everything the chips can measure
          pattern   bring the chain up, let it solve the first Bitcoin blocks
OPTION    board=    s19j-pro s19-xp s19k-pro s21 s21-pro s21-xp naja-duo
                    without it: a bare chain of the chips that were detected
          reset=    how the port drives the chips' reset: rts, dtr, or the path of a file that takes
                    0 and 1, such as a GPIO in /sys/class/gpio; needed for a serial port
          chips=    length of a simulated chain
          baud=     baud rate to work at
          mhz=      core clock, 100 by default
          seconds=  how long to mine, 30 by default";

type Result<T> = std::result::Result<T, Box<dyn Error>>;

/// Lowest difficulty a nonce must have. The simulated chips only pretend to be good at this.
const REAL: f64 = 1.0;
const SIMULATED: f64 = 1.0 / (1 << 20) as f64;

const MASK: u32 = 0x1fff_e000;
const MAX_CHIPS: usize = 256;

/// What was given, and the lowest difficulty to believe.
struct Options(HashMap<String, String>, f64);

impl Options {
    fn number(&self, name: &str, default: u32) -> Result<u32> {
        match self.0.get(name) {
            Some(value) => Ok(value.parse().map_err(|_| format!("{name}: not a number"))?),
            None => Ok(default),
        }
    }
}

#[tokio::main(flavor = "current_thread")]
async fn main() -> ExitCode {
    match start().await {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("{error}");
            ExitCode::FAILURE
        }
    }
}

async fn start() -> Result<()> {
    let mut args = std::env::args().skip(1);
    let (Some(port), Some(command)) = (args.next(), args.next()) else {
        return Err(USAGE.into());
    };
    if !["detect", "mine", "status", "pattern"].contains(&command.as_str()) {
        return Err(format!("{command}: no such command\n{USAGE}").into());
    }
    let options = args
        .map(|arg| match arg.split_once('=') {
            Some((name, value)) => Ok((name.to_string(), value.to_string())),
            None => Err(format!("{arg}: not OPTION=VALUE")),
        })
        .collect::<std::result::Result<_, _>>()?;
    let simulated = port.starts_with("sim:");
    let options = Options(options, if simulated { SIMULATED } else { REAL });
    if let Some(chip) = port.strip_prefix("sim:") {
        let (model, board) = match chip {
            "bm1362" => (Model::Bm1362, boards::S19J_PRO),
            "bm1366" => (Model::Bm1366, boards::S19_XP),
            "bm1368" => (Model::Bm1368, boards::S21),
            "bm1370" => (Model::Bm1370, boards::S21_XP),
            "bm1372" => (Model::Bm1372, boards::NAJA_DUO),
            "bm1373" => (Model::Bm1373, boards::NAJA_DUO),
            "bm1397" => (Model::Bm1397, boards::NAJA_DUO),
            _ => return Err(format!("{chip}: no such chip").into()),
        };
        let chips = match options.0.get("board") {
            Some(_) => board.chips as u32,
            None => 4,
        };
        let port = SimPort::new(model, options.number("chips", chips)? as usize);
        let reset = SimReset(port.clone());
        run(port, reset, &command, &options).await
    } else {
        let mut port = SerialPort::open(&port, 115_200)?;
        let reset = match options.0.get("reset").map(String::as_str) {
            None => return Err("say how to reset the chips, with reset=".into()),
            Some("rts") => Reset::Rts(port.stream().try_clone()?),
            Some("dtr") => Reset::Dtr(port.stream().try_clone()?),
            Some(path) => Reset::File(path.to_string()),
        };
        run(port, reset, &command, &options).await
    }
}

/// Ways for a computer to drive a pin.
enum Reset {
    Rts(Box<dyn tokio_serial::SerialPort>),
    Dtr(Box<dyn tokio_serial::SerialPort>),
    File(String),
}

#[derive(Debug)]
struct ResetError;

impl embedded_hal::digital::Error for ResetError {
    fn kind(&self) -> embedded_hal::digital::ErrorKind {
        embedded_hal::digital::ErrorKind::Other
    }
}

impl embedded_hal::digital::ErrorType for Reset {
    type Error = ResetError;
}

impl Reset {
    fn set(&mut self, high: bool) -> std::result::Result<(), ResetError> {
        match self {
            Self::Rts(port) => port.write_request_to_send(high).map_err(|_| ResetError),
            Self::Dtr(port) => port.write_data_terminal_ready(high).map_err(|_| ResetError),
            Self::File(path) => {
                std::fs::write(path, if high { "1" } else { "0" }).map_err(|_| ResetError)
            }
        }
    }
}

impl OutputPin for Reset {
    fn set_low(&mut self) -> std::result::Result<(), ResetError> {
        self.set(false)
    }

    fn set_high(&mut self) -> std::result::Result<(), ResetError> {
        self.set(true)
    }
}

type Driver<P, R> = Chain<Engine<MAX_CHIPS>, P, R, TokioClock>;

async fn run<P: Port, R: OutputPin>(
    port: P,
    reset: R,
    command: &str,
    options: &Options,
) -> Result<()> {
    let detector = Detector::new(chips::ALL, 115_200, ResetTiming::default());
    let mut chain = Chain::new(detector, port, reset, TokioClock::new());
    let found = chain.next_event().await?;
    let (_, port, reset, clock) = chain.into_parts();
    println!("{found:?}");
    let Detected::Chain { chip, count, .. } = found else {
        return Err("nothing to work with".into());
    };
    if command == "detect" {
        return Ok(());
    }

    let mhz = options.number("mhz", 100)?;
    let mut board = match options.0.get("board").map(String::as_str) {
        None => bare(chip, count),
        Some("s19j-pro") => boards::S19J_PRO,
        Some("s19-xp") => boards::S19_XP,
        Some("s19k-pro") => boards::S19K_PRO,
        Some("s21") => boards::S21,
        Some("s21-pro") => boards::S21_PRO,
        Some("s21-xp") => boards::S21_XP,
        Some("naja-duo") => boards::NAJA_DUO,
        Some(board) => return Err(format!("{board}: no such board").into()),
    };
    board.baud = options.number("baud", board.baud)?;
    let engine = Engine::new(Config {
        chip,
        board,
        operating: Operating {
            start: Hertz::khz(62_500).min(Hertz::mhz(mhz)),
            target: Hertz::mhz(mhz),
            version_mask: MASK,
            ticket_difficulty: if command == "pattern" { 1 } else { 256 },
        },
        accept_experimental: true,
    })
    .map_err(|error| format!("this cannot work: {error:?}"))?;

    let mut chain: Driver<P, R> = Chain::new(engine, port, reset, clock);
    let done = tokio::select! {
        done = work(&mut chain, command, options) => done,
        _ = tokio::signal::ctrl_c() => Ok(()),
    };
    chain.shutdown()?;
    done
}

/// A board nobody has described: no domains, no relays, the drive strength chips start with.
fn bare(chip: &'static dyn Chip, chips: u16) -> Board {
    let (normal, clock_delay, analog_mux) = match chip.spec().name {
        "BM1362" => (0x0001_1111, 0x08, 3),
        "BM1366" => (0x0211_1111, 0x20, 3),
        "BM1368" => (0x0211_1111, 0x18, 3),
        "BM1372" => (0x0001_1111, 0x5a, 2),
        "BM1397" => (0x0211_2111, 0xb4, 0),
        _ => (0x0001_1111, 0x10, 2),
    };
    Board {
        chips,
        domains: 1,
        baud: 1_000_000,
        io_drive: IoDrive {
            normal,
            domain_end: None,
        },
        relay: RelayRule::None,
        clock_delay,
        analog_mux,
        ..boards::S21_XP
    }
}

async fn work<P: Port, R: OutputPin>(
    chain: &mut Driver<P, R>,
    command: &str,
    options: &Options,
) -> Result<()> {
    chain.engine_mut().bring_up()?;
    loop {
        match chain.next_event().await {
            Ok(Event::Running { chips }) => {
                println!("{chips} chips are running");
                break;
            }
            Ok(Event::BringUpFailed(error)) => return Err(format!("{error:?}").into()),
            Ok(event) => println!("{event:?}"),
            Err(fault) => println!("{fault}"),
        }
    }
    match command {
        "mine" => mine(chain, options.number("seconds", 30)?, options.1).await,
        "status" => status(chain).await,
        _ => pattern(chain).await,
    }
}

fn header(number: u32) -> Header {
    let mut merkle_root = [0x5a; 32];
    merkle_root[..4].copy_from_slice(&number.to_le_bytes());
    Header {
        version: 0x2000_0000,
        prev_hash: [0xa5; 32],
        merkle_root,
        time: 1_700_000_000,
        bits: 0x1702_4ce1,
    }
}

async fn mine<P: Port, R: OutputPin>(
    chain: &mut Driver<P, R>,
    seconds: u32,
    least: f64,
) -> Result<()> {
    let mut stats = Box::new(NonceStats::<MAX_CHIPS>::new());
    let mut jobs = HashMap::new();
    let end = tokio::time::Instant::now() + Duration::from_secs(seconds as u64);
    let mut new_job = tokio::time::interval(Duration::from_secs(5));
    let start = tokio::time::Instant::now();
    let now =
        |start: tokio::time::Instant| Instant::from_micros(start.elapsed().as_micros() as u64);
    stats.advance(now(start), chain.engine());
    loop {
        // `next_event` is dropped whenever another branch wins. That is fine.
        let event = tokio::select! {
            event = chain.next_event() => event,
            _ = new_job.tick() => Ok(Event::WorkWanted),
            _ = tokio::time::sleep_until(end) => break,
        };
        match event {
            Ok(Event::WorkWanted) => {
                let header = header(jobs.len() as u32);
                let queued = chain.engine_mut().send_job(&Job::from(header))?;
                jobs.insert(queued.token, header);
            }
            Ok(Event::Nonce(nonce)) => {
                stats.advance(now(start), chain.engine());
                let share = check(&nonce, |job| jobs.get(&job).copied(), MASK, least);
                stats.record(&nonce, share.is_some());
                match share {
                    Some(share) => println!(
                        "nonce {:08x} from chip {:?}, difficulty {:.2e}",
                        nonce.nonce,
                        nonce.chip.map(|chip| chip.0),
                        share.difficulty()
                    ),
                    None => println!("wrong nonce: {nonce:?}"),
                }
            }
            Ok(event) => println!("{event:?}"),
            Err(fault) => println!("{fault}"),
        }
    }
    stats.advance(now(start), chain.engine());
    println!(
        "{:.1} GH/s nominal, {:?}",
        chain.engine().nominal_hashrate() / 1e9,
        chain.engine().counters()
    );
    for i in 0..chain.engine().chip_count() as usize {
        println!(
            "chip {i}: {} nonces, {} wrong, {:.1} expected",
            stats.good()[i],
            stats.errors()[i],
            stats.expected()[i]
        );
    }
    Ok(())
}

async fn status<P: Port, R: OutputPin>(chain: &mut Driver<P, R>) -> Result<()> {
    chain.engine_mut().send_job(&Job::from(header(0)))?;
    let all = [
        Measurement::PllLock,
        Measurement::HashClock,
        Measurement::DieTemperature,
        Measurement::SupplyVoltage(0),
        Measurement::SupplyVoltage(1),
        Measurement::SupplyVoltage(2),
        Measurement::SupplyVoltage(3),
        Measurement::HashCounter,
        Measurement::DomainCounters,
    ];
    for i in 0..chain.engine().chip_count() {
        for measurement in all {
            match chain.engine_mut().read_telemetry(ChipIndex(i), measurement) {
                Err(bm13xx::Error::Unsupported) => continue,
                started => started?,
            }
            loop {
                match chain.next_event().await {
                    Ok(Event::Reading { reading, .. }) => println!("chip {i}: {reading:?}"),
                    Ok(Event::ReadDone { .. }) => break,
                    Ok(Event::ReadFailed) => {
                        println!("chip {i}: {measurement:?} failed");
                        break;
                    }
                    _ => {}
                }
            }
        }
    }
    Ok(())
}

async fn pattern<P: Port, R: OutputPin>(chain: &mut Driver<P, R>) -> Result<()> {
    let mut test = PatternTest::<MAX_CHIPS>::new(&BITCOIN_BLOCKS_0_TO_2);
    while let Some(job) = test.next_job(chain.engine()) {
        chain.engine_mut().send_job(&job)?;
        // Without version rolling the nonces are done in a moment. With it, the chips try the
        // version as it is first, so there is no need to wait for all others.
        let end = tokio::time::Instant::now() + Duration::from_secs(2);
        while let Ok(event) = tokio::time::timeout_at(end, chain.next_event()).await {
            if let Ok(Event::Nonce(nonce)) = event {
                test.on_nonce(&nonce);
            }
        }
    }
    let chips = chain.engine().chip_count() as usize;
    println!(
        "expected {:?}\nfound    {:?}",
        &test.expected()[..chips],
        &test.found()[..chips]
    );
    match test.failing().next() {
        None => Ok(()),
        Some(chip) => Err(format!("chip {chip} missed a nonce").into()),
    }
}
