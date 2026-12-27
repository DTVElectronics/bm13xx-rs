# `bm13xx-rs`

[![Crate][crate-image]][crate-link]
[![Docs][docs-image]][docs-link]
![MIT licensed][license-image]

Rust driver for the BM13xx Bitcoin Mining Asic family.

## A new driver

This repository also holds a driver written from scratch, in three crates:

| Crate | |
|---|---|
| [`bm13xx`](bm13xx) | The driver without input and output: `no_std`, no heap, no async. BM1362, BM1366, BM1368, BM1370, BM1372/73 and BM1397 |
| [`bm13xx-io`](bm13xx-io) | An async driver on top of it, for embedded systems and for Linux |
| [`bm13xx-sim`](bm13xx-sim) | Simulated chips, to test a driver without hardware |

On hardware it has run one chain of 8 BM1370, with a bring-up list that belongs to another program
([what those chips said](PARITY.md#what-real-chips-say)). Everything else, the bring-up lists in this
repository among it, has been tested on simulated chips only.

- [ARCHITECTURE.md](ARCHITECTURE.md): how it works, and why
- [PARITY.md](PARITY.md): its features compared with `GPTechinno/bm13xx-rs`
- [PROVENANCE.md](PROVENANCE.md): where its facts about the chips come from

To see it run: `cargo run --example cli -p bm13xx-io --features tokio-serial -- sim:bm1370 mine`

The other crates here are the older driver.

## Resources

- [BM1397 documentation][doc-bm1397]
- [BM1366 documentation][doc-bm1366]

## License

Dual licensed under your choice of either of:

 - Apache License, Version 2.0 ([LICENSE-APACHE](LICENSE-APACHE) or
   http://www.apache.org/licenses/LICENSE-2.0)
 - MIT license ([LICENSE-MIT](LICENSE-MIT) or
   http://opensource.org/licenses/MIT)

### Contribution

Unless you explicitly state otherwise, any contribution intentionally submitted
for inclusion in the work by you, as defined in the Apache-2.0 license, shall
be dual licensed as above, without any additional terms or conditions.

[crate-image]: https://img.shields.io/crates/v/bm13xx-rs.svg
[crate-link]: https://crates.io/crates/bm13xx-rs
[docs-image]: https://docs.rs/bm13xx-rs/badge.svg
[docs-link]: https://docs.rs/bm13xxrs/
[license-image]: https://img.shields.io/badge/license-Apache2.0/MIT-blue.svg
[doc-bm1397]: https://github.com/skot/BM1397/blob/master/bm1397.md
[doc-bm1366]: https://github.com/skot/BM1397/blob/master/bm1366.md
