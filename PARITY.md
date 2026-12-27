# Features compared with `GPTechinno/bm13xx-rs`

"Upstream" is [`GPTechinno/bm13xx-rs`](https://github.com/GPTechinno/bm13xx-rs) at commit `f9b04b4`
(2026-12-26). "Here" is the crates `bm13xx`, `bm13xx-io` and `bm13xx-sim`.

**The tests named here run on simulated chips.** Of these crates, only the engine has run on hardware,
on [one chain of 8 BM1370](#what-real-chips-say). Upstream's authors have run theirs on more, and much of what is known about these chips, here too, is their work (see
[PROVENANCE.md](PROVENANCE.md)).

Tests are named `file::test`; the files are in `bm13xx/tests/`, `bm13xx-io/tests/` and
`bm13xx/src/`. Run them all with

```sh
cargo test -p bm13xx -p bm13xx-io -p bm13xx-sim --features bm13xx-io/tokio-serial
```

## Upstream's features

| Upstream | Here | Status | Shown by |
|---|---|---|---|
| **Chips** | | | |
| BM1362, BM1366, BM1368, BM1370, BM1372/73, BM1397 | the same | done | `bring_up::every_chip_comes_up_as_wanted`, `captures::bring_up_follows_the_captures` |
| Board configurations | `boards` | done | `bring_up::known_boards`, `running::a_full_board_with_different_clocks` |
| **Bring-up** | | | |
| Enumeration, addresses, `init` | `Engine::bring_up` | done | `bring_up::*` |
| `change_baudrate` up to 6.25 Mbaud | `Board::baud`, part of the bring-up | done; BM1366 above 3.125 Mbaud is in doubt, see below | `robust::baud_rates` |
| Baud rate changed later | needs another bring-up | partial | |
| `reset_all_cores`, `reset_chip_cores` | `restart_cores` | done; not on the BM1397 in either | `faults::restarting_the_cores_of_all_chips`, `measure::reading_cores_does_not_undo_a_setting` |
| Busy signal driven low | not driven; the board has to hold it low | missing | |
| **Clocks and work** | | | |
| `set_hash_freq`, `hash_freq_step` | `set_default`, `apply` | done | `running::work_goes_on_during_a_ramp_and_every_nonce_is_right` |
| `set_chip_hash_freqs` | `set_override`, `apply` | done | `running::changing_the_chain_never_moves_a_chip_with_a_clock_of_its_own` |
| … with only one chip of each voltage domain moving at a time | all chips move in the same round, each by one step | missing | |
| Hash counting number that follows the clock | the same, or set by hand | done | `running::chips_never_search_each_others_nonces` |
| Asks for a new job after lowering it | the job's end is computed again, `WorkWanted` comes earlier | done differently | `running::work_is_wanted_in_time` |
| `split_nonce_between_chips` | part of the bring-up | done | `captures::*`, `running::nonces_are_credited_to_the_right_chip` |
| `enable_version_rolling` | `Operating::version_mask`, can be changed | done | `running::the_version_mask_can_be_changed_later` |
| Header and midstate jobs | `send_job`, for both | done | `wire_format::header_jobs`, `running::work_goes_on_…` |
| `rolling_duration` | `job_duration_us`, `Event::WorkWanted` | done | `running::work_is_wanted_in_time` |
| `theoretical_hashrate_ghs` | `nominal_hashrate` | done | `bring_up::hashrate` |
| **Nonces** | | | |
| Chip and core of a nonce | `Nonce::chip`, `Nonce::core` | done; on the BM1372/73 neither driver names them | `running::nonces_are_credited_to_the_right_chip` |
| Hash domain of a core (`core_hash_domain`) | | missing | |
| Nonces of each chip, expected nonces, silent chips | `stats::NonceStats` | done | `running::a_chip_that_finds_nothing_is_noticed` |
| Difficulty of a share | `share::check`, `reported_zero_bits` | done | `optional::hardware_errors` |
| Hardware errors by checking the hash (`nonce-check`) | feature `share`, `NonceStats::errors` | done | `optional::hardware_errors` |
| Dropped bytes | `Engine::counters` | done | `robust::random_bytes_are_dropped` |
| Known nonces (`known_nonce_test`) | `pattern` | done | `optional::chips_find_the_first_bitcoin_blocks`, `optional::a_chip_that_misses_its_nonce_is_found` |
| **Measurements** | | | |
| Hash counter, domain counters | `read_telemetry` | done | `measure::every_measurement_of_every_chip` |
| PLL lock, measured clock | the same | done | same |
| Die temperature: BM1368, BM1370, BM1372 | the same | done | same |
| Supply voltages: BM1370, BM1372 | the same | done | same |
| Any register | `read_register`, of one chip or all | done | `measure::registers_of_one_chip_and_of_all` |
| Core registers, core clock, process monitors, gold tickets: BM1362, BM1366, BM1368, BM1370 | `read_cores`, `core_clock` | done | `measure::core_registers` |
| `write_core_register` | feature `raw` | done | `measure::raw_writes` |
| `cores_answer` | `read_cores` and count the answers | done differently | `measure::core_registers` |
| I2C behind a BM1397 | `i2c_transfer` | done | `measure::i2c_through_the_chip` |
| **Tuning** | | | |
| `FreqSweep`, `DomainGuard` | `tuning` | done | `optional::tuning_finds_what_each_chip_can_do`, unit tests in `tuning.rs` |
| **Tools** | | | |
| Command line example | `bm13xx-io/examples/cli.rs`, on a serial port or simulated | done | `serial::a_chain_on_a_serial_port` tests the same path over a pseudo terminal |
| Small examples that probe the protocol on hardware | | missing | |
| `log`, `defmt` | the same | done | built by `.github/workflows/engine.yml` |
| **Emulator** | | | |
| A model of every chip: registers, core registers, baud rate, paced replies, temperatures, voltages, hashing at low difficulty, known solutions, cut chain | `bm13xx-sim` | done | used by all tests |

The emulator also has things of its own: frames that arrive in part, lost, damaged and late replies,
chips that reset themselves, wrong nonces, I2C devices behind a chip.

## What is new

| | Shown by |
|---|---|
| **A failed write leaves nothing wrong.** Every write of a bring-up (1566 in all, over all chips) and of a ramp with work (398) fails once. In the end every register holds what the engine says | `faults::bring_up_survives_a_failure_of_every_write`, `faults::applying_survives_a_failure_of_every_write`, `faults::restarting_cores_survives_a_failure_of_every_write`, `faults::full_boards_survive_failures_all_over_the_place` |
| … also if it was sent in part, if nobody reports, or if the future was dropped | `faults::half_a_frame_is_never_completed_into_a_command`, `faults::bring_up_survives_a_write_nobody_reports_on`, `driver::a_dropped_future_changes_nothing` |
| **Each setting of each chip is known to be `Unknown`, `Assumed` or `Verified`**, and can be read back | `faults::verification_finds_what_the_host_cannot_see`, `measure::verifying_during_a_ramp_reports_no_mismatch` |
| **Jobs and nonces keep flowing while single chips change their clocks** | `running::work_goes_on_during_a_ramp_and_every_nonce_is_right` |
| **A change of the chain keeps the clocks of single chips.** No chip ever moves by more than one step (6.25 MHz) | `running::changing_the_chain_never_moves_a_chip_with_a_clock_of_its_own` |
| **Sensors can be read during a ramp**, and nobody waits while a conversion settles | `running::sensors_can_be_read_during_a_ramp` |
| **The version mask can be changed later** | `running::the_version_mask_can_be_changed_later` |
| **The chip is found when the program runs**, from a list | `detect::every_chip_is_detected_and_then_runs` |
| **Another crate can add a chip** | `detect::a_chip_from_another_crate` |
| **A reply that was damaged unseen by its checksum does no harm.** It neither fails a bring-up nor makes a chip's clock jump | `robust::a_damaged_id_does_not_fail_the_bring_up`, `robust::a_damaged_clock_is_not_believed`, `detect::a_bad_reply_does_not_change_what_is_detected` |
| **No chip is deaf when the bring-up says it is done**, whichever command was lost on the way | `bring_up::a_lost_command_leaves_no_chip_deaf` |
| A chain of 256 chips, also if its replies come with pauses | `running::chain_of_256_mines`, `robust::slow_answers_of_a_long_chain_are_waited_for` |
| A chip that stops answering is left out, the others go on; it can return | `faults::a_chip_that_resets_itself_is_left_out_and_the_rest_go_on`, `faults::half_a_chain_goes_on_and_the_other_half_can_return` |
| A nonce names both jobs its slot number can stand for | `running::a_reused_slot_names_both_jobs` |
| No async needed, no lock to hold: the engine can be driven from any loop | all tests in `bm13xx/tests` do |

For comparison, four of these were tried with upstream's driver on upstream's own emulator, with five
BM1370:

| | Upstream `f9b04b4` |
|---|---|
| One write after the enumeration is lost and returns an error; the failed method is called again until it returns `Ok` | a register differs from a run without failure for 16 of 71 writes |
| `enable_version_rolling` with a second mask | returns `Ok`, the register keeps the first |
| `set_chip_hash_freqs` puts one chip at 100 MHz and the others at 200, then `set_hash_freq(300 MHz)` | all chips end at 300 MHz; the slow one gets there in one step of 106 MHz |
| `hash_freq_step` and `sensor_step` in turn | neither is finished after 20,000 turns |

## This driver on upstream's emulator

An emulator by the same author can repeat the driver's mistakes. So this driver was also run against
upstream's, which was written by somebody else. That program is not part of this repository, because the
emulator's licence is the GPL.

138 checks agree, for all chips: chains of 1, 2, 5 and a full board; ramps with one chip at a clock of its
own; reading back; changing the version mask; every measurement; about 45,000 nonces, all credited to
the right chip where the chip can be told; one failed write at every position with 12 different numbers
of bytes sent (4272 bring-ups) and at every position of a ramp with work (1896 ramps). After each of them
every register was right.

Three do not:

- **BM1366 at 6.25 and 12.5 Mbaud** (two checks). The emulator reads six bits of register 0x28 as the
  divider of the PLL, and gets another baud rate from the value that both drivers write. Only a chip can
  tell. Until then, stay at 3.125 Mbaud or below on the BM1366.
- **BM1397, known nonces.** The emulator lets a chip find only nonces that carry its exact address. This
  driver also expects those up to the address of the next chip.

## What real chips say

8 BM1370 on one board. It comes up and mines, also at 6.25 Mbaud, and with chip addresses that are next
to each other, odd ones among them, as a chain of 256 chips needs them. At 525 MHz and 1.1 V:

- Every setting reads back as written. The clock monitor gives 524.9 to 525.1 MHz.
- The nonces the chips say they sent (register 0x94) all arrive. Their rate is the expected one within
  1 %, none is wrong and none comes twice.
- The four supply voltages of a chip add up to 1.084 to 1.106 V.
- The process monitors tell the chips apart: those with the slowest transistors and the lowest supply
  make the most errors near the voltage limit.
- The die temperature is usable on five of the chips, and 10 to 24 degrees above the board's sensor.
  The other three give no usable samples; that is `Event::ReadFailed`.

## What has not been tried

- Any chip but the BM1370, and that one not with the start-up sequence in `chips/bm1370.rs`: it ran on
  boards of 8 with the description of another program. All chips are marked `Maturity::Experimental`,
  and a program has to accept that explicitly.
- A chain of more than 8 chips, and several boards in one chain. What is said about them comes from the
  simulation.
- The ESP32-S3 example: it is built, not run.
- Which chip finds which nonce on BM1372 and BM1373. Published sources disagree.
