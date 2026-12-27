//! Statements that hold for every input, tried on many of them.
mod common;
use bm13xx::protocol::{Parsed, Reply, ReplyLength, crc5, parse};
use bm13xx::spec::{ChainCx, Setting};
use bm13xx::*;
use common::*;

/// xorshift, so that a failure can be repeated.
struct Dice(u64);

impl Dice {
    fn roll(&mut self, sides: u64) -> u64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 >> 20) % sides
    }

    /// Any number, but small, large and round ones more often than chance would have it.
    fn number(&mut self) -> u32 {
        let any = (self.roll(1 << 32)) as u32;
        match self.roll(5) {
            0 => any,
            1 => any >> self.roll(32),
            2 => u32::MAX - (any >> self.roll(32)),
            3 => 1 << self.roll(32),
            _ => self.roll(4) as u32,
        }
    }

    fn bytes(&mut self, most: u64) -> Vec<u8> {
        (0..self.roll(most + 1))
            .map(|_| match self.roll(4) {
                0 => 0xaa,
                1 => 0x55,
                _ => self.roll(256) as u8,
            })
            .collect()
    }
}

/// An intact register reply with this value.
fn reply(value: u32, long: bool) -> Vec<u8> {
    let mut frame = vec![0xaa, 0x55];
    frame.extend(value.to_be_bytes());
    frame.extend([0x04, 0x14]);
    if long {
        frame.extend([0, 0]);
    }
    let last = (0..0x20).find(|&crc| {
        let covered: Vec<u8> = frame[2..].iter().copied().chain([crc]).collect();
        crc5(&covered) == 0
    });
    frame.push(last.expect("one of them fits"));
    frame
}

/// Whatever the bytes are, the parser takes some of them or asks for more, never more than it was
/// given, and after noise it is back in step within a frame.
#[test]
fn the_parser_gets_back_in_step() {
    let mut dice = Dice(0x9e37_79b9_7f4a_7c15);
    for long in [false, true] {
        let length = if long {
            ReplyLength::Long
        } else {
            ReplyLength::Short
        };
        let (mut sent, mut heard) = (0u32, 0u32);
        for run in 0..20_000 {
            // Noise, or a reply that lost its end, and then three intact ones.
            let mut line = dice.bytes(30);
            if run % 2 == 0 {
                line = reply(dice.number(), long);
                line.truncate(dice.roll(line.len() as u64) as usize);
            }
            let values: [u32; 3] = std::array::from_fn(|i| 0x0101_0100 * (i as u32 + 1));
            for value in values {
                line.extend(reply(value, long));
            }
            let mut rest = &line[..];
            let mut found = Vec::new();
            loop {
                match parse(rest, length) {
                    Parsed::Incomplete => break,
                    Parsed::Garbage { len, .. } => {
                        assert!(len > 0 && len <= rest.len());
                        rest = &rest[len..];
                    }
                    Parsed::Frame { len, reply } => {
                        rest = &rest[len..];
                        if let Reply::Register { value, .. } = reply {
                            found.push(value);
                        }
                    }
                }
            }
            assert!(rest.is_empty(), "the last reply was whole");
            assert!(found.ends_with(&values[1..]), "{found:x?}");
            sent += 1;
            heard += found.contains(&values[0]) as u32;
        }
        // Noise passes for the beginning of a reply once in 32 times at most.
        assert!(heard >= sent - sent / 32, "{heard} of {sent}");
    }
}

/// From any clock to any other: no step is too large, none leads away from the goal, and it is
/// reached. (Far above every known board, clocks lie more than a step apart: from 833 MHz on in the
/// BM1397, from 979 MHz on in the others.)
#[test]
fn a_ramp_reaches_every_clock() {
    let mut dice = Dice(7);
    let crystal = Hertz::mhz(25);
    for kit in ALL {
        let pll = &kit.chip.pll;
        let limits = (Hertz(1), Hertz::mhz(833));
        for _ in 0..400 {
            let mut any = || {
                let hz = Hertz(50_000_000 + dice.roll(780_000_000) as u32);
                let code = pll.solve(hz, limits, crystal).expect("a code");
                (code, pll.frequency(code, crystal).expect("a clock").0)
            };
            let ((mut code, mut now), (goal, end)) = (any(), any());
            let mut steps = 0;
            while code != goal {
                let next = pll.next_code(code, goal, crystal).expect("a way");
                let hz = pll.frequency(next, crystal).expect("a clock").0;
                assert!(hz.abs_diff(now) <= pll.max_step.0, "{now} to {hz}");
                assert!(
                    hz.abs_diff(end) < now.abs_diff(end) || next == goal,
                    "{}: {now} to {hz} on the way to {end}",
                    kit.chip.name
                );
                (code, now) = (next, hz);
                steps += 1;
                assert!(steps < 2_000);
            }
        }
    }
}

/// Every nonce of a chip's share is credited to it, whatever the length of the chain.
#[test]
fn every_nonce_belongs_to_the_chip_that_starts_before_it() {
    for chips in 1..=256u16 {
        let cx = ChainCx { chips, stride: 1 };
        let start = |chip: u32| (chip << 16).div_ceil(chips as u32) << 9;
        for chip in 0..chips as u32 {
            let (first, next) = (start(chip), start(chip + 1));
            assert!(next > first);
            for (low, core) in [(first, 0), (next - 1, 5), ((first + next) / 2, 127)] {
                let origin = Chip::decode_nonce(&chips::BM1370, core << 25 | low, &cx);
                assert_eq!(origin.chip, Some(chip as u16), "chip {chip} of {chips}");
                assert_eq!(origin.core, Some(core as u16));
                assert_eq!(origin.offset, Some(low - first));
            }
        }
    }
}

/// A caller can ask for nonsense and is refused, or gets what can be had. Nothing panics, and no
/// engine is built that would send what the chip cannot do.
#[test]
fn nonsense_from_the_caller() {
    let mut dice = Dice(99);
    let mut built = 0;
    for _ in 0..30_000 {
        let kit = ALL[dice.roll(7) as usize];
        let mut config = kit.config(1 + dice.roll(5) as u16);
        for _ in 0..1 + dice.roll(3) {
            let number = dice.number();
            let board = &mut config.board;
            let operating = &mut config.operating;
            match dice.roll(12) {
                0 => board.chips = number as u16,
                1 => board.domains = number as u16,
                2 => board.crystal = Hertz(number),
                3 => board.reset_baud = number,
                4 => board.baud = number,
                5 => board.frequency.0 = Hertz(number),
                6 => board.frequency.1 = Hertz(number),
                7 => operating.start = Hertz(number),
                8 => operating.target = Hertz(number),
                9 => operating.version_mask = number,
                10 => operating.ticket_difficulty = number,
                _ => board.reset.low_us = number,
            }
        }
        let Ok(mut engine) = Engine::<256>::new(config) else {
            continue;
        };
        built += 1;
        engine.bring_up().unwrap();
        let mut now = dice.number() as u64;
        for _ in 0..40 {
            let at = Instant::from_micros(now);
            engine.receive(at, &dice.bytes(20));
            let value = match dice.roll(7) {
                0 => SettingValue::HashFrequency(Hertz(dice.number())),
                1 => SettingValue::ClockDelay(dice.number() as u8),
                2 => SettingValue::IoDrive(dice.number()),
                3 => SettingValue::TicketDifficulty(dice.number()),
                4 => SettingValue::VersionMask(dice.number()),
                5 => SettingValue::HashCountingNumber(dice.number()),
                _ => SettingValue::Raw(dice.number()),
            };
            let _ = engine.set_default(value);
            let chip = ChipIndex(dice.number() as u16);
            let _ = engine.set_override(chip, value);
            let _ = engine.wanted(chip, Setting::ALL[dice.roll(7) as usize]);
            let _ = engine.known(chip, Setting::ALL[dice.roll(7) as usize]);
            let _ = engine.origin_of(dice.number());
            let _ = engine.searched_by(dice.number());
            let _ = engine.expected_nonce_rate(chip);
            let _ = engine.core_clock(dice.number() as u16);
            engine.job_duration_us();
            match engine.poll_output(at) {
                Output::Transmit(_) | Output::SetBaud(_) | Output::SetReset(_) => {
                    if dice.roll(20) > 0 {
                        engine.action_done(at);
                    } else {
                        engine.action_failed(at);
                    }
                }
                Output::WaitUntil(until) => now = until.as_micros(),
                Output::Event(Event::BringUpFailed(_)) => engine.bring_up().unwrap(),
                Output::Event(_) | Output::Idle => now += 1,
            }
        }
    }
    assert!(built > 1_000, "{built}");
}
