# Where this comes from

This file covers the crates `bm13xx`, `bm13xx-io` and `bm13xx-sim`. They are licensed MIT OR
Apache-2.0. It lists where their facts about the chips come from, so that everybody can judge both
how far to trust them and whether their origin is acceptable.

## The code

The three crates were written from scratch. No source file was copied from another project.

They do build on [`GPTechinno/bm13xx-rs`](https://github.com/GPTechinno/bm13xx-rs) at commit
**`69e5eb80f9dd679d1ac1807a02e75aab3d2e44e6`** (2026-12-04), which was MIT OR Apache-2.0. Taken from
there:

- the register writes of the stock firmware, recorded in its documentation tests
  (`bm13xx/tests/captures/`, and the bring-up tables in `bm13xx/src/chips/`);
- test vectors: checksums, frames, hash counting numbers, temperatures;
- formulas and the method of the frequency sweep and the domain guard (`bm13xx/src/tuning.rs`).

Its authors up to that commit are Georges Palauqui (148 commits) and Daniel Warloch (5 commits). Its
`LICENSE-MIT` names no copyright holder; the text is kept in this repository as it was.

On 2026-12-09 that project changed its licence to GPL-3.0-or-later (commit `e0240f5`). **No code,
comment, documentation, test or structure was taken from any later commit.** The same goes for the
other GPL projects named below. They were read for facts: an address, a number, a bit position, a
waiting time. Upstream's emulator (`bm13xx-model`) is newer than the licence change; `bm13xx-sim` was
designed independently of it.

## Facts from GPL sources

These are all the facts that come from a GPL source and are not in the permissive snapshot. Whoever
does not want one of them can remove it at the place given; what is lost is in the last column.

Upstream commits are of `GPTechinno/bm13xx-rs`, after the licence change.

| # | Fact | Source | Used in | Without it |
|---|---|---|---|---|
| 1 | Core registers are read through 0x3C and answer in 0x40: core number in the top half, value in the bottom half. Numbers 3, 4, 10, 15 and 16 are clock control, clock counter, gold tickets, process monitor control and data; a process monitor starts with `4 \| selection`; the first answer takes up to 50 ms, gaps between answers up to 30 ms | upstream `05e6d26`, `86baf28`, `9594c27` | `registers.rs`, `engine/reads.rs` | `read_cores` |
| 2 | On BM1366, BM1368 and BM1370, cores answer only while bits `0x0F0F0000` of register 0x18 are set; on the BM1362 they always do | upstream `9594c27`, `aede138` | `CoreAccess::gate` | `read_cores` |
| 3 | The clock counter of a core counts for 4 crystal periods; on BM1362 and BM1366, bits 28:27 of register 0x28 select 4, 4, 8 or 16 | upstream `9594c27`, `c163ec6` | `CoreAccess::window` | `Engine::core_clock` |
| 4 | The BM1362 has a hash counter in register 0x8C | upstream `aede138` | `chips/bm1362.rs` | that measurement on the BM1362 |
| 5 | Which cores of BM1366, BM1368, BM1370 and BM1372 are short of small cores. The permissive snapshot has the totals, and the cores of the BM1362 | upstream `fbf0e6b` | `Geometry::short_cores` | only the total would be needed |
| 6 | Temperature of the BM1368: `0.171342 * x - 299.5144` | upstream `ff7004a` | `chips/blocks.rs` | about 1 °C; the snapshot uses the constants of the BM1372 |
| 7 | ADC control register 1 is put back to `0x4480` after a measurement | upstream `1ea7b3d` | `chips/blocks.rs` | one write |
| 8 | Nonces of the BM1397: the byte order in which the chip address is found (the bits, 21:14, are in the snapshot) and the core in bits 30:23 | upstream `05ddcc8` | `NonceLayout::AddressLow` | chip and core of a nonce |
| 9 | What a chip adds to the hash counting number: 67 (BM1362, BM1366), 94 (BM1368), 134 (BM1370, BM1372) | upstream's emulator | `SweepRules::HashCounting::overrun` | the time a job lasts would be shorter than it is, by 1.5 to 5 % on a full board |
| 10 | The name of register 0xC4 | upstream | `registers.rs` | a name |
| 11 | One unit of the hash counting number is two crystal periods | [Mujina](https://github.com/256foundation/mujina) `REFERENCE.md`, measured there | `sweep.rs` | the time a job lasts |
| 12 | Waiting times of the BM1370 after a frequency step: 100 ms down, 400 ms up, 2.7 s above 550 MHz | a GPL miner that runs boards with this chip | `chips/bm1370.rs` | the captures' 400 ms |
| 13 | Order of words and bytes of the midstates in a BM1397 job; the low two bits of its reply's job field are the number of the midstate | [ESP-Miner](https://github.com/bitaxeorg/ESP-Miner), [cgminer](https://github.com/kanoi/cgminer) | `protocol/command.rs`, `protocol/reply.rs` | the BM1397 |
| 14 | Register values after a reset that differ from the snapshot: BM1362 core register 0 (`0x70`) and 0x30 (`0x41`), core register 4 (`0x0808`) | upstream `aede138`, `c3b4806` | `bm13xx-sim` only | nothing the driver relies on |

## Everything else

Comes from the permissive snapshot: register addresses, PLL parameters, baud rate settings, sequences
and their waiting times, drive strengths and relays of the boards, the remaining nonce layouts, the
formula of the hash counting number, conversions of the ADC and the other temperature sensor, the I2C
master.

Public documentation used to understand it:
[BM1397](https://github.com/skot/BM1397/blob/master/bm1397.md) and
[BM1366](https://github.com/skot/BM1397/blob/master/bm1366.md) by Skot.

## What is uncertain

Only the BM1370 has been checked on chips with these crates, 8 of them, see
[PARITY.md](PARITY.md#what-real-chips-say). In particular:

- **Nonces of the BM1372 and BM1373.** Published sources disagree about where the chip is in them.
  The driver says it cannot tell (`NonceLayout::Undetermined`).
- **Nonces of the BM1397.** Sources disagree here as well. The driver follows upstream, whose
  documentation decodes example nonces. Whether a chip goes on past its own address, up to the next
  chip's, is assumed.
- **BM1366 above 3.125 Mbaud.** The setting comes from the snapshot. It gives the intended rate only if
  the PLL divider in register 0x28 has four bits; on the chips that came after it has six.
- **Hash counting number of the BM1372.** The formula reproduces the values recorded for two chain
  lengths. Later upstream versions compute it differently.
- **Waiting times** come from captures of one or two boards for each chip.
- **What a chip does with a frame that is cut short** is not documented anywhere. The driver assumes
  the worst: that the chip keeps the beginning for as long as it likes and takes the next bytes as the
  rest.
