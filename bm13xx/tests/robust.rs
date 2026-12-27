//! Noise, chance, limits and memory.
mod common;
use bm13xx::*;
use bm13xx_sim::ReplyFault;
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
}

/// Every baud rate a chip accepts is the one its registers then stand for, up to 12.5 Mbaud where
/// the chip can do it.
#[test]
fn baud_rates() {
    for kit in ALL {
        let mut fastest = 0;
        for baud in [
            115_200, 230_400, 460_800, 1_000_000, 1_500_000, 1_562_500, 3_000_000, 3_125_000,
            5_000_000, 6_250_000, 12_500_000,
        ] {
            let mut config = kit.config(3);
            config.board.baud = baud;
            if Engine::<8>::new(config).is_err() {
                continue;
            }
            fastest = baud;
            let mut rig = Rig::new(kit, config);
            rig.bring_up();
            let off = rig.sim.chip_baud(1) / baud as f64 - 1.0;
            assert!(
                off.abs() < 0.046,
                "{}: {baud} is off by {off}",
                kit.chip.name
            );
            assert_eq!(rig.verify(), 0);
        }
        let expected = match kit.chip.name {
            "BM1372" => 3_125_000,
            _ => 12_500_000,
        };
        assert_eq!(fastest, expected, "{}", kit.chip.name);
    }
}

/// A write to one chip leaves the others alone: change each setting of each chip in turn and compare
/// all registers of all chips.
#[test]
fn writing_to_one_chip_changes_no_other() {
    for kit in ALL {
        let mut rig = kit.running(5);
        for chip in rig.chips() {
            let before: Vec<_> = (0..5).map(|i| registers(&rig, i)).collect();
            rig.engine.set_override(chip, mhz(68.75)).unwrap();
            let _ = rig
                .engine
                .set_override(chip, SettingValue::NonceReporting(false));
            rig.apply();
            for (i, before) in before.iter().enumerate() {
                let same = registers(&rig, i) == *before;
                assert_eq!(same, i != chip.0 as usize, "{} chip {i}", kit.chip.name);
            }
        }
    }
}

/// All registers but the hash counting number, which follows the fastest chip.
fn registers(rig: &Rig, chip: usize) -> Vec<u32> {
    (0..=255)
        .filter(|&r| r != 0x10)
        .map(|r| rig.sim.register(chip, r))
        .collect()
}

/// Says which run it was if a test fails.
struct Seed(u64, &'static str);

impl Drop for Seed {
    fn drop(&mut self) {
        if std::thread::panicking() {
            eprintln!("CHAOS_SEED={} on the {}", self.0, self.1);
        }
    }
}

/// Commands, failed and unreported writes, bad replies, bus noise and dying chips in any order. The
/// engine must never claim to know something that is not so, never move a clock too fast, and must
/// come to rest with every chip that still answers set as wanted.
#[test]
fn chaos() {
    let number = |name, or| std::env::var(name).map_or(or, |n| n.parse().unwrap());
    let first = number("CHAOS_SEED", 0);
    for seed in first..first + number("CHAOS", 60) {
        for kit in ALL {
            let _seed = Seed(seed, kit.chip.name);
            let mut dice = Dice(0x1234_5678_9abc_def1 ^ (seed * 7919 + 1));
            let chips = 1 + dice.roll(6) as u16;
            let mut rig = kit.running(chips);
            rig.sim.set_nonces(Some(1));
            if dice.roll(2) == 0 {
                rig.sim.set_patience(None);
            }
            for _ in 0..60 {
                one_disturbance(&mut rig, &mut dice);
                rig.run_ms(dice.roll(400));
                if rig.engine.phase() == Phase::Down {
                    // Only a caller's shutdown or a silent chain gets here.
                    rig.run_ms(1);
                    assert!(rig.sim.in_reset());
                    rig.fault = None;
                    // Pending bad replies may spoil the first try.
                    let up = (0..4).any(|_| {
                        rig.engine.bring_up().unwrap();
                        rig.until(|e| match e {
                            Event::Running { .. } => Some(true),
                            Event::BringUpFailed(_) => Some(false),
                            _ => None,
                        })
                    });
                    assert!(up);
                }
            }
            rig.fault = None;
            rig.sim.clear_faults();
            rig.run_ms(60_000);
            if rig.engine.phase() == Phase::Running {
                rig.apply();
                rig.verify();
                rig.apply();
                rig.assert_as_wanted();
            }
            rig.assert_gentle();
        }
    }
}

fn one_disturbance(rig: &mut Rig, dice: &mut Dice) {
    let chip = ChipIndex(dice.roll(rig.engine.chip_count() as u64) as u16);
    let clock = mhz(50.0 + 6.25 * dice.roll(12) as f64);
    match dice.roll(16) {
        0 => rig.engine.set_default(clock).unwrap(),
        1 | 2 => rig.engine.set_override(chip, clock).unwrap(),
        3 => rig
            .engine
            .clear_override(chip, Setting::HashFrequency)
            .unwrap(),
        4 | 5 => {
            let _ = rig.engine.apply();
        }
        6 => {
            let _ = rig.engine.verify();
        }
        7 => {
            let _ = rig.engine.read_telemetry(chip, Measurement::HashCounter);
        }
        8 => {
            let _ = rig.engine.send_job(&job(dice.roll(200) as u8));
        }
        9 | 10 => {
            rig.fault = Some(Fault {
                after: dice.roll(4) as usize,
                sent: Sent::Bytes(dice.roll(90) as usize),
                reported: dice.roll(3) > 0,
            });
        }
        11 => {
            let fault = match dice.roll(5) {
                0 => ReplyFault::Lose,
                1 => ReplyFault::LoseByte(dice.roll(9) as usize),
                2 => ReplyFault::Damage(dice.roll(9) as usize, 1 << dice.roll(8)),
                3 => ReplyFault::Damage(2 + dice.roll(6) as usize, UNSEEN[dice.roll(3) as usize]),
                _ => ReplyFault::Insert(dice.roll(9) as usize, dice.roll(256) as u8),
            };
            rig.sim.fault_reply(dice.roll(3) as u32, fault);
        }
        12 => {
            let noise: Vec<u8> = (0..dice.roll(40)).map(|_| dice.roll(256) as u8).collect();
            rig.engine.receive(rig.at(), &noise);
        }
        13 => {
            let _ = rig.engine.restart_cores(Chips::One(chip));
        }
        14 => {
            let _ = rig.engine.pause();
        }
        _ if dice.roll(6) == 0 => rig.engine.shutdown(),
        _ => {
            let _ = rig.engine.check_link();
        }
    }
}

/// Bytes from anywhere at any time: no panic, no answer made up.
#[test]
fn random_bytes_are_dropped() {
    let mut dice = Dice(42);
    for kit in ALL {
        let mut rig = kit.running(2);
        let known = |rig: &Rig| -> Vec<_> {
            let chips = rig.chips();
            chips
                .flat_map(|chip| Setting::ALL.map(|setting| rig.engine.known(chip, setting)))
                .collect()
        };
        let before = known(&rig);
        let mut handed_over = 0u32;
        for _ in 0..3000 {
            let noise: Vec<u8> = (0..dice.roll(300)).map(|_| dice.roll(256) as u8).collect();
            let mut rest = &noise[..];
            while !rest.is_empty() {
                let taken = rig.engine.receive(rig.at(), rest);
                rest = &rest[taken..];
                rig.run_ms(1);
            }
            handed_over += noise.len() as u32;
        }
        assert_eq!(known(&rig), before);
        let nonces = rig.count(|e| matches!(e, Event::Nonce(_))) as u32;
        let dropped = rig.engine.counters().dropped_bytes;
        // One in 2^21 places looks like a reply.
        assert!(nonces <= 5, "{nonces} nonces");
        assert!(
            dropped + 11 * 8 >= handed_over,
            "{dropped} of {handed_over}"
        );
    }
}

/// Chips are counted again if an answer got lost on the way.
#[test]
fn a_lost_answer_does_not_fail_the_bring_up() {
    let mut rig = BM1370.rig(4);
    for skip in [1, 5] {
        rig.sim.fault_reply(skip, ReplyFault::Lose);
    }
    rig.bring_up();
    assert_eq!(rig.engine.chip_count(), 4);
}

/// Bits that the checksum of a reply does not notice when they flip together: its polynomial, and
/// the same shifted.
const UNSEEN: [u8; 3] = [0x25, 0x4a, 0x94];

/// The checksum has five bits, so some damage goes unseen. One such reply must not make a good
/// chain a wrong one.
#[test]
fn a_damaged_id_does_not_fail_the_bring_up() {
    for kit in ALL {
        for (chip, byte) in [(0, 2), (3, 2), (3, 3), (3, 7)] {
            for bits in UNSEEN {
                let mut rig = kit.rig(4);
                rig.sim.fault_reply(chip, ReplyFault::Damage(byte, bits));
                rig.bring_up();
                assert_eq!(rig.engine.chip_count(), 4);
                rig.assert_as_wanted();
            }
        }
    }
}

/// A chip whose clock is not known is asked for it. If its reply is damaged unseen, the next step
/// would start from a clock the chip does not have.
#[test]
fn a_damaged_clock_is_not_believed() {
    for kit in ALL {
        for byte in 2..6 {
            for bits in UNSEEN {
                // During bring-up.
                let mut rig = kit.rig(3);
                rig.sim.fault_reply(4, ReplyFault::Damage(byte, bits));
                rig.bring_up();
                rig.assert_as_wanted();
                rig.assert_gentle();
                // After a write that failed.
                for skip in [3, 4] {
                    let mut rig = kit.running(3);
                    rig.sim.clear_history();
                    rig.engine.set_default(mhz(100.0)).unwrap();
                    rig.fault = Some(Fault {
                        after: 2,
                        sent: Sent::AllBut(0),
                        reported: true,
                    });
                    rig.sim.fault_reply(skip, ReplyFault::Damage(byte, bits));
                    rig.apply();
                    rig.assert_as_wanted();
                    rig.assert_gentle();
                    let silent = |e: &Event| matches!(e, Event::ChipSilent { .. });
                    assert_eq!(rig.count(silent), 0, "{}", kit.chip.name);
                }
            }
        }
    }
}

/// The same for a register that the caller reads from all chips.
#[test]
fn a_damaged_clock_among_many_is_not_believed() {
    for bits in UNSEEN {
        let mut rig = BM1370.running(3);
        rig.sim.clear_history();
        rig.sim.fault_reply(1, ReplyFault::Damage(3, bits));
        rig.engine.read_register(Chips::All, 0x08).unwrap();
        rig.until(|e| matches!(e, Event::ReadDone { .. }).then_some(()));
        rig.check_known();
        rig.engine.set_default(mhz(100.0)).unwrap();
        rig.apply();
        rig.assert_as_wanted();
        rig.assert_gentle();
    }
}

/// The caller may ask who is there as often as it likes, also right after a job.
#[test]
fn the_link_can_be_checked_again_and_again() {
    for kit in ALL {
        let mut rig = kit.running(2);
        rig.engine.send_job(&job(0)).unwrap();
        rig.run_ms(5);
        for _ in 0..3 {
            rig.engine.check_link().unwrap();
            rig.run_ms(100);
        }
        assert_eq!(rig.count(|e| matches!(e, Event::ChipSilent { .. })), 0);
        assert!(rig.sim.is_hashing(1));
    }
}

/// The answers of a long chain take their time. As long as they keep coming, nobody is late.
#[test]
fn slow_answers_of_a_long_chain_are_waited_for() {
    let mut rig = BM1370.rig(256);
    rig.check = false;
    rig.sim.set_reply_gap(500);
    rig.bring_up();
    rig.engine.check_link().unwrap();
    rig.run_ms(1000);
    assert_eq!(rig.count(|e| matches!(e, Event::ChipSilent { .. })), 0);
    rig.engine.read_register(Chips::All, 0x14).unwrap();
    let answers = rig.until(|e| match e {
        Event::ReadDone { answers } => Some(*answers),
        Event::ReadFailed => Some(0),
        _ => None,
    });
    assert_eq!(answers, 256);
    // Answers of before are not taken for answers to a later question.
    rig.engine.set_default(mhz(81.25)).unwrap();
    rig.fault = Some(Fault {
        after: 0,
        sent: Sent::AllBut(0),
        reported: true,
    });
    rig.apply();
    assert_eq!(rig.count(|e| matches!(e, Event::ChipSilent { .. })), 0);
    rig.assert_as_wanted();
    rig.assert_gentle();
}

/// More than the engine has room for: it takes what fits, and says so.
#[test]
fn a_full_buffer_is_refused_not_lost() {
    let mut rig = BM1370.running(1);
    let noise = [0x55; 1000];
    let mut taken = 0;
    while taken < noise.len() {
        let n = rig.engine.receive(rig.at(), &noise[taken..]);
        assert!(n > 0 && n <= 256);
        taken += n;
        rig.engine.poll_output(rig.at());
    }
}

/// Small enough for a microcontroller.
#[test]
fn memory() {
    let one = size_of::<Engine<1>>();
    let full = size_of::<Engine<256>>();
    println!(
        "Engine<1>: {one} bytes, Engine<256>: {full} bytes, {} per chip",
        (full - one) / 255
    );
    assert!(one <= 1536, "{one}");
    assert!(full <= 8192, "{full}");
}
