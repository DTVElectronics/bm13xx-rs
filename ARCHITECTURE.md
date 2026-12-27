# Architecture

This describes the crates `bm13xx`, `bm13xx-io` and `bm13xx-sim`, and why they are built the way they
are.

| Crate | Task | Depends on |
|---|---|---|
| `bm13xx` | Decides what to send and what a reply means. No input, output, time or heap | nothing that does I/O |
| `bm13xx-io` | Connects it to a UART, a reset pin and a clock, async | `bm13xx`, `embedded-io-async` |
| `bm13xx-sim` | Simulated chips | neither of the two |

## The problem

A hash board is up to 126 chips on one serial line, and there are addresses for 256. Commands to them are not acknowledged. A driver
only knows that it has written bytes, not that a chip has understood them, and an `await` that fails or
is cancelled leaves it with a command that is out by half.

At the same time everything wants to use the line: jobs every second or so, a clock ramp that takes
minutes, sensors that need seconds. If each of them is a function that returns when it is done, either
the others wait, or their bytes get mixed.

So there is one place that owns the line, and it never waits.

## The engine

`Engine` is a state machine. The caller passes it received bytes and the present time, and asks what to
do:

```text
        bytes, time                       Transmit(bytes)   SetBaud   SetReset
UART ----------------->  Engine::receive                         ^
                         Engine::poll_output ------------------- +
UART <- the caller does it, then reports                         |
        action_done  /  action_failed          Event(...)   WaitUntil(time)   Idle
```

Only one action is out at a time. The outcome matters: what a write was meant to change is **unknown**
from the moment it is handed out until it is reported done. If no report ever comes, it counts as
failed. That one rule covers errors, partly sent commands and cancelled futures alike.

Commands from the application (`set_default`, `apply`, `send_job`, `read_telemetry`, …) only change the
engine's state and return at once.

### What is wanted, what is known

The engine keeps two things for each setting of each chip:

- **wanted**: the chain's default, or the chip's own value (`set_default`, `set_override`);
- **known**: `Unknown`, `Assumed` (written, and all bytes were sent) or `Verified` (read back).

There is no list of steps still to do. The next write always follows from the difference between the two.
A retry is therefore nothing special, nothing can be marked as done too early, and a change of mind in
the middle of a ramp needs no code of its own.

It costs 24 bytes for each chip. Settings that are the same everywhere (ticket mask, version mask, hash
counting number) are stored once, with a small table for chips that turned out to hold something else.

### Three lanes

1. **Jobs.** The newest one that has not been sent. It goes first; a chip without work earns nothing.
2. **Procedure.** Bring-up, applying settings, restarting cores. One at a time.
3. **Reads.** Registers, sensors, verification. One at a time.

Each lane has waits of its own. While a sensor settles, a ramp goes on; while a ramp settles, jobs do.
A lane only delays the others by the bytes it sends.

### Clocks

A ramp goes in rounds: every chip that is not where it should be moves one step of at most 6.25 MHz, then
all wait as long as the slowest of these steps needs. If all chips take the same step, one command does
it; a chip with another clock keeps it. In a bring-up the ramp starts by asking the chips for their
clocks. A chip that sets its frequency at once has a step that asks for the address of every chip
instead (`Step::CheckAddresses`): some question has to be answered at the new baud rate before the
engine says that the chain is running.

The hash counting number tells a chip when to go on to the next version. If it is too large for the
clock, chips repeat each other's work; if it is too small, nonces are left out. So it is lowered before
the fastest chip gets faster, and raised after it got slower.

### After a failed write

A chip may now hold the beginning of a command and wait for the rest. Its five bit checksum is right by
chance one time in 32, so whatever is sent next can turn into a command nobody gave. Zeros do that
[for some commands](bm13xx/tests/faults.rs). The engine

1. waits until chips that do give up on an incomplete command have done so;
2. sends filler bytes chosen so that **no** beginning of the lost command gets a right checksum with
   them;
3. asks all chips for their ID.

Only when the question itself got through completely does this end. Then writing goes on where knowledge
is missing. Chips that did not answer are left out and reported. If nobody answers, the chips go to
reset and `LinkLost` is reported.

Writing again is harmless because every write sets an absolute value.

### Replies

- A reply names a chip and a register, not the question. If a register is written while an answer from
  before is due, a new question waits until that answer has come or cannot come any more.
- With version rolling on, replies have 11 bytes instead of 9. Around the change both are accepted.
- A chip names a job by a slot number that is used again. A nonce that arrives just after a slot was
  refilled belongs to the old job. `Nonce` names both; only hashing the header can tell.
- A value nobody expected has to come twice before it is believed: the checksum lets 1 in 32 damaged
  replies through. That goes for a value that contradicts what was written, for the clock a ramp starts
  at, and for the ID of a chip that does not belong here.
- An answer of all chips is over when they all have answered, or when none has come for 30 ms. How long
  a chain takes to pass on its replies is not assumed.

## Chips are data

A chip is a `ChipSpec`: a constant with its geometry, PLL limits, baud rate registers, job format, nonce
layout, settings, bring-up steps and measurements. `ChipSpec::checked` rejects a table that does not fit
together, at compile time.

What data cannot say goes into the trait `Chip`, which has two hooks with defaults: a step of its own in
the bring-up, and a nonce layout of its own. None of the six chip families needs either. A chip in
another crate can: `a_chip_from_another_crate` in `bm13xx/tests/detect.rs` uses both.

The engine never asks which chip it drives. The BM1397, which takes midstates, has no version rolling
and another divider behind its PLL, and the BM1372, with 7 bit addresses, 432 cores and no PLL for its
UART, are what this was tried on.

The engine holds the chip as `&'static dyn Chip`, so which one it is can be decided when it runs.
`Detector` asks the chain and picks it from a list.

`Board` holds what belongs to the board: length, voltage domains, baud rate, drive strength, relays.
`boards.rs` has some known ones.

A setting has a scope (chain or chip) and says when it can change: while hashing, with a core restart, or
only with a bring-up. `apply` does what is possible and reports the rest as pending.

`Maturity` says whether a chip was ever seen working with the description in this repository. None was;
the BM1370 that have run did so with the description of another program. Every configuration has to
accept that explicitly.

## The async driver

`bm13xx_io::Chain` is a loop around `poll_output`. What it is in the middle of is stored in the struct,
not in the future, so `next_event` can be dropped at any `await` and called again. Bytes that a UART
has taken are never sent twice.

`Port` is a UART whose two directions can be used at the same time and whose baud rate can be changed.
An error of the UART is reported, and the state machine deals with it as with any other failure.

The trait `Machine` is what `Engine` and `Detector` have in common.

## The simulator

It takes bytes and returns bytes, and has a clock that the test moves. It has its own decoder and its own
chip tables, on purpose: were they shared, a mistake would agree with itself. Where nobody knows what a
chip does, the simulated one does the worst: it obeys any frame with a right checksum, and it can hold a
cut frame for ever.

Nonces are really hashed, at a low difficulty.

## How it is tested

- **Every write fails once.** For every chip, `bm13xx/tests/faults.rs` runs the bring-up as often as it
  has writes, and each time another one fails, with a varying number of bytes sent. In the end every
  register must hold what the engine says it does. The same during a ramp with work.
- **Chaos.** Random commands, failures, damaged replies and resets for as long as you like
  (`CHAOS=1000 CHAOS_SEED=1 cargo test --release -p bm13xx --test robust chaos`).
- **Any input.** `bm13xx/tests/properties.rs` tries statements that hold for all of it: the parser gets
  back in step after noise, a ramp reaches every clock, every nonce belongs to one chip, nonsense from the
  caller is refused.
- **Captures.** The bring-up of a full board is compared, write by write, with what stock firmware sends.
  Every difference is listed with a reason.
- **Second opinions.** Frames are also decoded by a declarative description and by the older crate
  `bm13xx-protocol`.

What this cannot show is that the facts about the chips are right. That takes chips.

## Decisions

**No async in the core.** It can be used from a bare loop, an RTOS task, embassy or tokio, and tests run
hours of chain time in milliseconds.

**No typed register for everything.** A layout is typed where code works on its fields. The rest of a
bring-up is numbers from captures, and numbers in a table can be compared with the capture.

**Bring-ups follow the captures, except where they would move a chip's clock by a jump.** On the BM1397
the PLL is set before the divider behind it, because the other way round the cores go from 50 to 400 MHz
for a moment.

**Bring-up asks for the clocks before it ramps** instead of assuming the values after a reset.

**Optional parts stay outside.** Checking shares, statistics, tuning and known nonces are modules behind
features. They use the public API of the engine like anybody else.

**Not included**: a task that runs the engine for you, a pool client, control of power supplies or fans.
