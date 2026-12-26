//! A simulated chain as a [`Port`], in real time.

use std::convert::Infallible;
use std::sync::{Arc, Mutex, MutexGuard};
use std::time::{Duration, Instant};

use bm13xx::pattern::BITCOIN_BLOCKS_0_TO_2;
use bm13xx_io::io::{ErrorKind, ErrorType, Read, Write};
use bm13xx_io::{OutputPin, Port};
use bm13xx_sim::{Chain, Model};

#[derive(Clone)]
pub struct SimPort {
    sim: Arc<Mutex<Chain>>,
    start: Instant,
}

impl SimPort {
    /// Chips that know the solutions of the first Bitcoin blocks. They cannot really find anything
    /// at this speed: other nonces come at the right rate, but only the first 12 zero bits of their
    /// hashes are real.
    pub fn new(model: Model, chips: usize) -> Self {
        let mut sim = Chain::new(model, chips);
        for known in &BITCOIN_BLOCKS_0_TO_2 {
            sim.add_solution(known.header.to_bytes(known.nonce));
        }
        sim.set_nonces(Some(12));
        Self {
            sim: Arc::new(Mutex::new(sim)),
            start: Instant::now(),
        }
    }

    fn sim(&self) -> (MutexGuard<'_, Chain>, u64) {
        let now = self.start.elapsed().as_micros() as u64;
        (self.sim.lock().expect("no panic elsewhere"), now)
    }
}

impl ErrorType for SimPort {
    type Error = Infallible;
}

impl Read for SimPort {
    async fn read(&mut self, buf: &mut [u8]) -> Result<usize, Infallible> {
        loop {
            {
                let (mut sim, now) = self.sim();
                let n = sim.receive(now, buf);
                if n > 0 {
                    return Ok(n);
                }
            }
            tokio::time::sleep(Duration::from_millis(1)).await;
        }
    }
}

impl Write for SimPort {
    async fn write(&mut self, buf: &[u8]) -> Result<usize, Infallible> {
        let (mut sim, now) = self.sim();
        sim.transmit(now, buf);
        Ok(buf.len())
    }

    async fn flush(&mut self) -> Result<(), Infallible> {
        Ok(())
    }
}

impl Port for SimPort {
    type Rx<'a> = SimPort;
    type Tx<'a> = SimPort;

    fn split(&mut self) -> (SimPort, SimPort) {
        (self.clone(), self.clone())
    }

    fn set_baud(&mut self, baud: u32) -> Result<(), ErrorKind> {
        self.sim().0.set_baud(baud);
        Ok(())
    }
}

/// The reset pin of the same chain.
pub struct SimReset(pub SimPort);

impl embedded_hal::digital::ErrorType for SimReset {
    type Error = Infallible;
}

impl OutputPin for SimReset {
    fn set_low(&mut self) -> Result<(), Infallible> {
        let (mut sim, now) = self.0.sim();
        sim.set_reset(now, false);
        Ok(())
    }

    fn set_high(&mut self) -> Result<(), Infallible> {
        let (mut sim, now) = self.0.sim();
        sim.set_reset(now, true);
        Ok(())
    }
}
