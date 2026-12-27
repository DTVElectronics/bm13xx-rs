# bm13xx-sim

Simulated chains of Bitmain BM13xx mining chips, to test drivers without hardware. Bytes go in, bytes
come out, and time passes only when you say so. It does not depend on any driver.

BM1362, BM1366, BM1368, BM1370, BM1372, BM1373 and BM1397, with

- reset, addresses, registers and core registers with their reset values, UART relaying;
- the baud rate each chip works at: bytes at another rate are noise;
- clocks that follow from the PLL registers, and a record of every change;
- temperature, supply voltages, hash counters, clock monitor, I2C devices behind a chip;
- nonces with a real hash for the job that was sent, found by the chip and core that would find them,
  at the rate the clock and the ticket mask give. Known solutions, wrong nonces, a cut chain;
- **faults**: commands that arrive in part, replies that are lost, damaged or late, pauses between them, chips that die,
  come back, reset themselves or miss a command.

```
use bm13xx_sim::{Chain, Model};

let mut chain = Chain::new(Model::Bm1370, 2);
chain.set_reset(0, true);
// Read register 0 of all chips.
chain.transmit(10_000, &[0x55, 0xaa, 0x52, 0x05, 0x00, 0x00, 0x0a]);
let mut replies = [0; 64];
assert_eq!(chain.receive(20_000, &mut replies), 2 * 9);
assert_eq!(replies[..4], [0xaa, 0x55, 0x13, 0x70]);
```

## How true is it?

It was written from public documentation, captures of stock firmware and the behaviour other drivers
rely on, not from measurements. Where sources disagree or nobody knows, it is on the strict side: a
chip obeys any frame with a right checksum, and holds the beginning of a cut frame for a while, or for
ever if you want (`Chain::set_patience`). Known gaps:

- BM1372 and BM1373 nonces do not show who found them; the sources disagree.
- Random BM1397 nonces all carry the address of the chip that found them, as if it had not got further
  in its part of the nonces yet.
- Analog behaviour, heat and voltage have no effect. A chip can be told to make errors.

The minimum Rust version is 1.88. MIT or Apache-2.0, at your option.
