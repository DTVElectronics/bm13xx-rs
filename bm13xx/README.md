# bm13xx

Driver for chains of Bitmain BM13xx Bitcoin mining chips. This crate does everything but input and
output: it is a state machine that takes received bytes and the time, and says what to send next and
when to come back.

- `no_std`, no heap, no `unsafe`, no async, no time or serial port of its own.
- BM1362, BM1366, BM1368, BM1370, BM1372 and BM1373, BM1397, from one engine. Each chip is constant
  data; another crate can add one.
- Bring-up, clocks, jobs, nonces and measurements go on side by side. No call blocks.
- It knows which settings each chip has, and which only might have arrived. A lost, half-sent or
  cancelled command is noticed and put right.

For an async driver on top of it, see [`bm13xx-io`]. For chips to try it on without hardware, see
[`bm13xx-sim`].

> **None of the chip descriptions in this crate has been run on hardware.** The engine has: it mines
> on a chain of 8 BM1370, but with a description that belongs to another program. The bring-up
> sequences here are compared byte by byte with what stock firmware sends, and tested on simulated
> chips. That is why [`Config::accept_experimental`] has to be `true` for every chip.
> [`Maturity::Proven`] is kept for descriptions with a recorded hardware run.

## Example

One turn of the loop looks at the UART, asks the engine what to do, does it, and says so. Here the
hardware is simulated.

```
use bm13xx::protocol::Header;
use bm13xx::*;
use bm13xx_sim::{Chain, Model};

let config = Config {
    chip: &chips::BM1370,
    board: Board { chips: 4, domains: 1, relay: RelayRule::None, ..boards::S21_XP },
    operating: Operating {
        start: Hertz::khz(62_500),
        target: Hertz::mhz(100),
        version_mask: 0x1fff_e000,
        ticket_difficulty: 256,
    },
    accept_experimental: true,
};
let mut engine: Engine<4> = Engine::new(config)?;
let mut hardware = Chain::new(Model::Bm1370, 4);
hardware.set_nonces(Some(8)); // find nonces, though not of the full difficulty
let mut now = 0; // microseconds

engine.bring_up()?;
let nonce = loop {
    let mut buf = [0; 64];
    let n = hardware.receive(now, &mut buf);
    engine.receive(Instant::from_micros(now), &buf[..n]);

    match engine.poll_output(Instant::from_micros(now)) {
        Output::Transmit(bytes) => {
            hardware.transmit(now, bytes);
            engine.action_done(Instant::from_micros(now)); // or action_failed
        }
        Output::SetBaud(baud) => {
            hardware.set_baud(baud);
            engine.action_done(Instant::from_micros(now));
        }
        Output::SetReset(level) => {
            hardware.set_reset(now, level == Level::High);
            engine.action_done(Instant::from_micros(now));
        }
        Output::Event(Event::Running { .. } | Event::WorkWanted) => {
            let header = Header {
                version: 0x2000_0000,
                prev_hash: [1; 32],
                merkle_root: [2; 32],
                time: 1_700_000_000,
                bits: 0x1702_4ce1,
            };
            engine.send_job(&Job::from(header))?;
        }
        Output::Event(Event::Nonce(nonce)) => break nonce,
        Output::Event(Event::BringUpFailed(error)) => panic!("{error:?}"),
        Output::Event(_) => {}
        // Sleep until then, or until a byte arrives.
        Output::WaitUntil(_) | Output::Idle => now += 100,
    }
};
assert!(nonce.chip.is_some());
# Ok::<(), Box<dyn std::error::Error>>(())
```

## What to know

**Settings.** [`Engine::set_default`] sets a value for the chain, [`Engine::set_override`] for one
chip; [`Engine::apply`] sends the difference between what is wanted and what is known. Nothing is sent
if there is none. Changing the chain leaves chips with a value of their own alone. Clocks move in
steps no chip exceeds, while jobs and nonces keep flowing.

**Knowledge.** [`Engine::known`] says `Unknown`, `Assumed` (written, all bytes sent) or `Verified` (read
back) for every setting of every chip. [`Engine::verify`] reads everything back. The checksum of a
reply has only five bits, so a value nobody expected has to come twice before it counts.

**Failures.** If something could not be sent, report [`Engine::action_failed`], or just poll again:
the engine takes an action it never heard of for failed. It then clears the chips' receivers in a way
that cannot complete the cut command, makes sure that they answer, and writes again what was in doubt.
If they do not answer it holds them in reset and reports [`Event::LinkLost`].

**Nonces.** A chip names a job by a slot number that is used again after 8 or 16 jobs, and it does
report wrong hashes. So a [`Nonce`] names the job now in the slot and the one before; hash the header
to see which it was ([`share::check`] does).

**Silent chips.** The engine notices one when it asks: in [`Engine::verify`], [`Engine::check_link`]
or a ramp. A chip that dies between two of these is just quiet; [`stats::NonceStats::idle`] finds it.

**Your part.** Power supplies, fans, temperature limits, the pool. Have the core voltage on before
[`Engine::bring_up`], and call [`Engine::shutdown`] before you switch it off.

## Features

| Feature | |
|---|---|
| `bm1362` … `bm1397` | The chips. All are on by default. |
| `midstate` | Compute midstates for the BM1397 from a header. |
| `share` | Check nonces by hashing; tests with known nonces. |
| `stats` | Nonces, hardware errors and expected nonces of each chip. |
| `tuning` | Find the clock of each chip; keep voltage domains stable. |
| `raw` | Write any register. The engine cannot know what you did. |
| `defmt`, `log` | Logging. |

An [`Engine`] for one chip takes about 1.5 KB of RAM, each further chip 24 bytes.

The minimum Rust version is 1.88.

## Licence

MIT or Apache-2.0, at your option. Where the facts about the chips come from is listed in
`PROVENANCE.md` in the repository.

[`bm13xx-io`]: https://docs.rs/bm13xx-io
[`bm13xx-sim`]: https://docs.rs/bm13xx-sim
