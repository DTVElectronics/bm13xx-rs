//! Writes that fail, at every position, whole and in part, for every chip.
mod common;
use bm13xx::*;
use common::*;

/// How much of a frame got out before the write failed.
const CUTS: [Sent; 5] = [
    Sent::Bytes(0),
    Sent::Bytes(3),
    Sent::Bytes(5),
    Sent::AllBut(1),
    Sent::AllBut(0),
];

/// Lengths that keep the number of runs bearable; the full board has its own test.
const LENGTHS: [u16; 3] = [1, 2, 5];

fn transmits(kit: &'static Kit, chips: u16) -> usize {
    kit.running(chips).transmits
}

/// Fail one write of a bring-up. It must be reported, must leave the chips in reset, and the next
/// try must end like one that was never disturbed.
fn fail_bring_up(kit: &'static Kit, chips: u16, after: usize, sent: Sent, reported: bool) {
    let mut rig = kit.rig(chips);
    rig.fault = Some(Fault {
        after,
        sent,
        reported,
    });
    rig.engine.bring_up().unwrap();
    let error = rig.until(|event| match event {
        Event::BringUpFailed(error) => Some(*error),
        Event::Running { .. } => panic!("{} went on after write {after}", kit.chip.name),
        _ => None,
    });
    assert_eq!(error, BringUpError::Transmit);
    rig.run_ms(1);
    assert!(rig.sim.in_reset());
    assert_eq!(rig.engine.phase(), Phase::Down);
    rig.bring_up();
    rig.assert_as_wanted();
    rig.assert_gentle();
}

#[test]
fn bring_up_survives_a_failure_of_every_write() {
    let mut runs = 0;
    for kit in ALL {
        for chips in LENGTHS {
            for after in 0..transmits(kit, chips) {
                // All ways to fail take turns, so that each position sees several over the lengths.
                for turn in [0, 2] {
                    let sent = CUTS[(after + turn + chips as usize) % CUTS.len()];
                    fail_bring_up(kit, chips, after, sent, true);
                    runs += 1;
                }
            }
        }
    }
    println!("{runs} bring-ups with a failed write");
}

/// The caller never says what became of the write, as if its task had been dropped.
#[test]
fn bring_up_survives_a_write_nobody_reports_on() {
    for kit in ALL {
        for after in 0..transmits(kit, 2) {
            fail_bring_up(kit, 2, after, CUTS[after % CUTS.len()], false);
        }
    }
}

/// What the running tests change: every setting that can change while running, on the chain and
/// on one chip.
fn change_everything(rig: &mut Rig) {
    let last = ChipIndex(rig.engine.chip_count() - 1);
    rig.engine.set_default(mhz(87.5)).unwrap();
    rig.engine.set_override(last, mhz(62.5)).unwrap();
    rig.engine
        .set_default(SettingValue::TicketDifficulty(1024))
        .unwrap();
    if rig.kit.chip.rolling.is_some() {
        rig.engine
            .set_default(SettingValue::VersionMask(0x0fff_e000))
            .unwrap();
        rig.engine
            .set_override(ChipIndex(0), SettingValue::NonceReporting(false))
            .unwrap();
    }
}

fn fail_apply(kit: &'static Kit, chips: u16, after: usize, sent: Sent, patience: Option<u64>) {
    let mut rig = kit.running(chips);
    rig.sim.set_patience(patience);
    change_everything(&mut rig);
    rig.sim.clear_history();
    rig.fault = Some(Fault {
        after,
        sent,
        reported: true,
    });
    // One call. The engine sorts out the failure by itself.
    rig.apply();
    assert!(rig.fault.is_none(), "the write was never reached");
    assert_eq!(rig.count(|e| matches!(e, Event::ChipSilent { .. })), 0);
    rig.assert_as_wanted();
    rig.assert_gentle();
    assert_eq!(rig.verify(), 0);
    // Nothing is left to do, and the engine knows it.
    let quiet = rig.transmits;
    rig.apply();
    assert_eq!(rig.transmits, quiet, "{} is not done", kit.chip.name);
}

fn apply_transmits(kit: &'static Kit, chips: u16) -> usize {
    let mut rig = kit.running(chips);
    let before = rig.transmits;
    change_everything(&mut rig);
    rig.apply();
    rig.transmits - before
}

#[test]
fn applying_survives_a_failure_of_every_write() {
    let mut runs = 0;
    for kit in ALL {
        for chips in LENGTHS {
            for after in 0..apply_transmits(kit, chips) {
                for turn in [0, 2] {
                    let sent = CUTS[(after + turn + chips as usize) % CUTS.len()];
                    fail_apply(kit, chips, after, sent, Some(5_000));
                    runs += 1;
                }
            }
        }
    }
    println!("{runs} ramps with a failed write");
}

/// Chips that never give up on half a frame take whatever comes next as the rest of it, and look
/// at five bits of the checksum only. For every write and every place to cut it, no chip may obey a
/// command nobody gave.
#[test]
fn half_a_frame_is_never_completed_into_a_command() {
    for kit in [&BM1370, &BM1397] {
        for after in 0..apply_transmits(kit, 2) {
            for cut in 1..11 {
                fail_apply(kit, 2, after, Sent::Bytes(cut), None);
            }
        }
    }
}

/// The check above can fail: with plain zeros behind the cut, some frames do become commands.
#[test]
fn zero_padding_would_complete_some_frames() {
    use bm13xx::protocol::{Destination, Frame, crc5};
    let mut frame = Frame::EMPTY;
    let mut completed = 0;
    for value in 0..64 {
        frame.write_register(Destination::All, 0x08, 0x40a0_0241 + (value << 16));
        for cut in 5..10 {
            let mut bytes = [0; 11];
            bytes[..cut].copy_from_slice(&frame.bytes()[..cut]);
            completed += (crc5(&bytes[2..10]) == 0) as u32;
        }
    }
    assert!(completed > 0);
}

#[test]
fn a_failed_job_is_reported_and_asked_for_again() {
    for kit in ALL {
        for cut in [Sent::Bytes(0), Sent::Bytes(40), Sent::AllBut(1)] {
            // Not even chips that wait for the rest of the job for ever fall silent.
            for patience in [None, Some(5_000)] {
                let mut rig = kit.running(2);
                rig.sim.set_patience(patience);
                rig.until(|e| (*e == Event::WorkWanted).then_some(()));
                let queued = rig.engine.send_job(&job(1)).unwrap();
                rig.fault = Some(Fault {
                    after: 0,
                    sent: cut,
                    reported: true,
                });
                rig.until(|e| (*e == Event::JobDropped(queued.token)).then_some(()));
                rig.until(|e| (*e == Event::WorkWanted).then_some(()));
                rig.engine.send_job(&job(2)).unwrap();
                rig.run_ms(20);
                assert!(rig.sim.is_hashing(0) && rig.sim.is_hashing(1));
                assert_eq!(rig.count(|e| matches!(e, Event::ChipSilent { .. })), 0);
            }
        }
    }
}

#[test]
fn restarting_cores_survives_a_failure_of_every_write() {
    for kit in ALL {
        if kit.chip.core_restart.is_empty() {
            continue;
        }
        let run = |fault: Option<Fault>| {
            let mut rig = kit.running(3);
            let chip = ChipIndex(1);
            rig.engine
                .set_override(chip, SettingValue::ClockDelay(0x33))
                .unwrap();
            let pending = rig.apply();
            assert_eq!((pending.need_restart, pending.need_bring_up), (1, 0));
            rig.sim.clear_history();
            let before = rig.transmits;
            rig.fault = fault;
            rig.engine.restart_cores(Chips::One(chip)).unwrap();
            rig.until(|e| (*e == Event::CoresRestarted(Chips::One(chip))).then_some(()));
            assert!(rig.fault.is_none());
            rig.assert_as_wanted();
            rig.assert_gentle();
            // The others were left alone.
            assert!(rig.sim.clock_changes().iter().all(|c| c.chip == 1));
            assert_eq!(rig.apply(), Pending::default());
            rig.transmits - before
        };
        for after in 0..run(None) {
            for sent in [CUTS[after % 5], CUTS[(after + 2) % 5]] {
                run(Some(Fault {
                    after,
                    sent,
                    reported: true,
                }));
            }
        }
    }
}

/// A full board has too many writes to fail each of them in the time a test may take.
#[test]
fn full_boards_survive_failures_all_over_the_place() {
    for kit in ALL {
        let chips = kit.full.0;
        let all = transmits(kit, chips);
        for after in (0..all).step_by(all / 9 + 1) {
            fail_bring_up(kit, chips, after, CUTS[after % CUTS.len()], true);
        }
        let all = apply_transmits(kit, chips);
        for after in (0..all).step_by(all / 9 + 1) {
            fail_apply(kit, chips, after, CUTS[after % CUTS.len()], Some(5_000));
        }
    }
}

/// Losses the host cannot see: found by reading back, and put right without touching the others.
#[test]
fn verification_finds_what_the_host_cannot_see() {
    for kit in ALL {
        let mut rig = kit.running(5);
        rig.engine.set_default(mhz(81.25)).unwrap();
        rig.engine
            .set_default(SettingValue::TicketDifficulty(64))
            .unwrap();
        rig.check = false;
        rig.sim.miss_frames(3, 100);
        rig.apply();
        rig.sim.miss_frames(3, 0);
        // The engine cannot know yet.
        let believed = rig.engine.known(ChipIndex(3), Setting::HashFrequency);
        assert_eq!(believed, Known::Assumed(mhz(81.25)));
        let wrong = rig.verify();
        assert!(wrong >= 2, "{}: {wrong}", kit.chip.name);
        assert_eq!(
            rig.count(|e| matches!(e, Event::Mismatch { .. })),
            wrong as usize
        );
        assert!(rig.events.iter().all(|(_, e)| match e {
            Event::Mismatch { chip, .. } => *chip == ChipIndex(3),
            _ => true,
        }));
        rig.check = true;
        rig.check_known();
        let reported = rig.engine.known(ChipIndex(3), Setting::HashFrequency);
        assert_eq!(reported, Known::Verified(mhz(75.0)));
        rig.sim.clear_history();
        rig.apply();
        rig.assert_as_wanted();
        assert!(rig.sim.clock_changes().iter().all(|c| c.chip == 3));
        assert_eq!(rig.verify(), 0);
    }
}

/// A chip that resets itself has lost its address and does not answer to it.
#[test]
fn a_chip_that_resets_itself_is_left_out_and_the_rest_go_on() {
    for kit in ALL {
        let mut rig = kit.running(5);
        rig.sim.reset_chip(2);
        rig.check = false;
        rig.verify();
        let silent = Event::ChipSilent {
            chip: ChipIndex(2),
            reason: SilentReason::NoAnswer,
        };
        assert_eq!(rig.count(|e| *e == silent), 1);
        assert!(rig.engine.is_silent(ChipIndex(2)));
        assert_eq!(
            rig.engine.known(ChipIndex(2), Setting::HashFrequency),
            Known::Unknown
        );
        rig.engine.set_default(mhz(81.25)).unwrap();
        rig.apply();
        for i in [0, 1, 3, 4] {
            assert!((rig.sim.clock(i) - 81.25e6).abs() < 1.0);
        }
        assert_eq!(
            rig.engine.read_register(Chips::One(ChipIndex(2)), 0),
            Err(Error::ChipSilent)
        );
    }
}

#[test]
fn a_chain_that_stops_answering_goes_down() {
    for kit in ALL {
        let mut rig = kit.running(2);
        rig.sim.cut_before(Some(0));
        rig.engine.check_link().unwrap();
        rig.until(|e| (*e == Event::LinkLost).then_some(()));
        rig.run_ms(1);
        assert!(rig.sim.in_reset());
        assert_eq!(rig.engine.phase(), Phase::Down);
        rig.sim.cut_before(None);
        rig.bring_up();
        rig.assert_as_wanted();
    }
}

/// Cut in the middle: the near half goes on, and the far half comes back when it answers again.
#[test]
fn half_a_chain_goes_on_and_the_other_half_can_return() {
    for kit in ALL {
        let mut rig = kit.running(4);
        rig.sim.cut_before(Some(2));
        rig.engine.set_default(mhz(81.25)).unwrap();
        rig.fault = Some(Fault {
            after: 0,
            sent: Sent::Bytes(0),
            reported: true,
        });
        rig.apply();
        assert_eq!(rig.count(|e| matches!(e, Event::ChipSilent { .. })), 2);
        assert!((rig.sim.clock(0) - 81.25e6).abs() < 1.0);
        assert!((rig.sim.clock(3) - 75e6).abs() < 1.0);
        rig.sim.cut_before(None);
        rig.engine.check_link().unwrap();
        rig.run_ms(100);
        assert!(!rig.engine.is_silent(ChipIndex(3)));
        rig.apply();
        rig.assert_as_wanted();
        rig.assert_gentle();
    }
}

/// All chips at once: slow down together, restart one after the other, speed up together.
#[test]
fn restarting_the_cores_of_all_chips() {
    for kit in ALL {
        let mut rig = kit.running(5);
        rig.engine
            .set_default(SettingValue::ClockDelay(0x2a))
            .unwrap();
        let restart = rig.engine.restart_cores(Chips::All);
        if kit.chip.core_restart.is_empty() {
            assert_eq!(restart, Err(Error::Unsupported));
            continue;
        }
        rig.until(|e| (*e == Event::CoresRestarted(Chips::All)).then_some(()));
        rig.assert_as_wanted();
        rig.assert_gentle();
        assert_eq!(rig.apply(), Pending::default());
    }
}
