//! [`SerialPort`] on a pair of pseudo terminals, in real time. A simulated chain is at the other end.

use std::convert::Infallible;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use bm13xx::*;
use bm13xx_io::{Chain, OutputPin, SerialPort, TokioClock};
use bm13xx_sim::{Chain as SimChain, Model};
use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio_serial::{SerialPort as _, SerialStream};

type Shared = Arc<Mutex<SimChain>>;

struct ResetPin(Shared, Instant);

impl ResetPin {
    fn set(&self, high: bool) {
        let now = self.1.elapsed().as_micros() as u64;
        self.0.lock().unwrap().set_reset(now, high);
    }
}

impl embedded_hal::digital::ErrorType for ResetPin {
    type Error = Infallible;
}

impl OutputPin for ResetPin {
    fn set_low(&mut self) -> Result<(), Infallible> {
        self.set(false);
        Ok(())
    }

    fn set_high(&mut self) -> Result<(), Infallible> {
        self.set(true);
        Ok(())
    }
}

/// Pass bytes between the chain and the other end of the line.
async fn serve(sim: Shared, start: Instant, mut line: SerialStream) {
    let mut buf = [0; 512];
    loop {
        // Both ends of a pseudo terminal share their settings.
        let baud = line.baud_rate().unwrap();
        let read = tokio::time::timeout(Duration::from_millis(1), line.read(&mut buf)).await;
        let now = start.elapsed().as_micros() as u64;
        let mut out = [0; 512];
        let n = {
            let mut sim = sim.lock().unwrap();
            sim.set_baud(baud);
            if let Ok(Ok(n)) = read {
                sim.transmit(now, &buf[..n]);
            }
            sim.receive(now, &mut out)
        };
        line.write_all(&out[..n]).await.unwrap();
    }
}

#[tokio::test]
async fn a_chain_on_a_serial_port() {
    let (ours, theirs) = SerialStream::pair().unwrap();
    let start = Instant::now();
    let sim = Arc::new(Mutex::new(SimChain::new(Model::Bm1370, 3)));
    sim.lock().unwrap().set_nonces(Some(8));
    let server = tokio::spawn(serve(sim.clone(), start, theirs));

    let engine: Engine<8> = Engine::new(Config {
        chip: &chips::BM1370,
        board: Board {
            chips: 3,
            domains: 1,
            baud: 1_000_000,
            io_drive: IoDrive {
                normal: 0x0001_1111,
                domain_end: None,
            },
            relay: RelayRule::None,
            ..boards::S21_XP
        },
        operating: Operating {
            start: Hertz::khz(62_500),
            target: Hertz::mhz(75),
            version_mask: 0x1fff_e000,
            ticket_difficulty: 64,
        },
        accept_experimental: true,
    })
    .unwrap();
    let reset = ResetPin(sim.clone(), start);
    let mut chain = Chain::new(engine, SerialPort::new(ours), reset, TokioClock::new());
    chain.engine_mut().bring_up().unwrap();

    let test = async {
        loop {
            match chain.next_event().await.expect("no fault") {
                Event::Running { chips } => break assert_eq!(chips, 3),
                Event::BringUpFailed(error) => panic!("{error:?}"),
                _ => {}
            }
        }
        chain
            .engine_mut()
            .send_job(&Job::from(protocol::Header {
                version: 0x2000_0000,
                prev_hash: [1; 32],
                merkle_root: [2; 32],
                time: 3,
                bits: 4,
            }))
            .unwrap();
        loop {
            if let Event::Nonce(_) = chain.next_event().await.expect("no fault") {
                break;
            }
        }
    };
    tokio::time::timeout(Duration::from_secs(60), test)
        .await
        .expect("a nonce in time");
    assert_eq!(chain.engine().counters().bad_checksums, 0);
    {
        let sim = sim.lock().unwrap();
        for chip in 0..3 {
            assert!((sim.clock(chip) - 75e6).abs() < 2e6);
            assert!((sim.chip_baud(chip) / 1e6 - 1.0).abs() < 0.05);
        }
    }
    chain.shutdown().unwrap();
    assert!(sim.lock().unwrap().in_reset());
    server.abort();
}
