# bm13xx-io

Async driver for chains of Bitmain BM13xx mining chips: [`bm13xx`] connected to a UART, a reset pin and
a clock.

- Works with any UART that has `embedded-io-async` halves. Adapters for `tokio-serial` and for HALs
  that split their UART.
- One future to call in a loop, [`Chain::next_event`]. **It can be dropped at any time** (in `select!`,
  with a timeout): what was half sent is continued by the next call.
- An error of the UART is reported and dealt with, it does not end anything.

```
use bm13xx_io::bm13xx::{protocol::Header, *};
use bm13xx_io::{Chain, Clock, Port, OutputPin};

async fn mine<P: Port, R: OutputPin, C: Clock>(
    engine: Engine<1>,
    port: P,
    reset: R,
    clock: C,
    mut next_header: impl FnMut() -> Header,
) -> Result<(), Error> {
    let mut chain = Chain::new(engine, port, reset, clock);
    chain.engine_mut().bring_up()?;
    loop {
        match chain.next_event().await {
            Ok(Event::Running { .. } | Event::WorkWanted) => {
                chain.engine_mut().send_job(&Job::from(next_header()))?;
            }
            Ok(Event::Nonce(nonce)) => { /* hash it, submit it */ }
            Ok(Event::BringUpFailed(_) | Event::LinkLost) => return Ok(()),
            Ok(_) => {}
            Err(fault) => { /* log it and go on */ }
        }
    }
}
```

Everything else is a call of [`Chain::engine_mut`], between two events: jobs, clocks, measurements.
None of these calls waits.

## Examples

- `examples/cli.rs` runs on a serial port, or without hardware:
  `cargo run --example cli --features tokio-serial -- sim:bm1370 mine`
- `examples/esp32s3` in the repository is a small firmware for one chip.

## Features

| Feature | |
|---|---|
| `embassy` | [`Clock`] from `embassy-time` |
| `tokio` | [`Clock`] from `tokio` (needs `std`) |
| `tokio-serial` | [`Port`] for `tokio-serial` (needs `std`) |
| `defmt` | Logging |

This crate turns none of the chips on. If you depend on `bm13xx` as well, which you need for its other
features, its defaults do.

The minimum Rust version is 1.88. MIT or Apache-2.0, at your option.

[`bm13xx`]: https://docs.rs/bm13xx
