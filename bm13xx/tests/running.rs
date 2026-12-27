//! A chain at work: jobs, nonces, ramps, overrides and measurements at the same time.
mod common;
use std::collections::HashMap;

use bm13xx::protocol::Header;
use bm13xx::share::check;
use bm13xx::stats::NonceStats;
use bm13xx::*;
use common::*;

/// Give the chain a new job whenever it asks for one, and every 300 ms like a pool that does not
/// wait, until `done` has an answer.
fn work<T>(
    rig: &mut Rig,
    jobs: &mut HashMap<JobToken, Header>,
    mut done: impl FnMut(&Event) -> Option<T>,
) -> T {
    let limit = rig.now + 600_000_000;
    let mut next_job = rig.now;
    while rig.now < limit {
        let event = rig.step(limit.min(next_job.max(rig.now + 1)));
        if event == Some(Event::WorkWanted) || rig.now >= next_job {
            let job = job(jobs.len() as u8);
            let queued = rig.engine.send_job(&job).unwrap();
            jobs.insert(queued.token, job.header);
            next_job = rig.now + 300_000;
        }
        let Some(event) = event else {
            continue;
        };
        if let Some(answer) = done(&event) {
            return answer;
        }
    }
    panic!("{}: never done", rig.kit.chip.name);
}

const EASY_BITS: u32 = 6;

/// Difficulty of a hash with that many zero bits.
fn easy() -> f64 {
    f64::from(1 << EASY_BITS) / 4_294_967_296.0
}

#[test]
fn work_goes_on_during_a_ramp_and_every_nonce_is_right() {
    for kit in ALL {
        let mut rig = kit.running(3);
        rig.sim.set_nonces(Some(EASY_BITS));
        rig.engine
            .set_default(SettingValue::TicketDifficulty(1))
            .unwrap();
        rig.apply();
        let mut jobs = HashMap::new();
        rig.engine.set_default(mhz(200.0)).unwrap();
        rig.engine.set_override(ChipIndex(1), mhz(150.0)).unwrap();
        rig.engine.apply().unwrap();
        let begin = rig.events.len();
        work(&mut rig, &mut jobs, |e| {
            matches!(e, Event::Applied(_)).then_some(())
        });
        rig.assert_as_wanted();
        rig.assert_gentle();
        let mask = 0x1fff_e000;
        let mut good = 0;
        for (_, event) in &rig.events[begin..] {
            let Event::Nonce(nonce) = event else {
                continue;
            };
            let share = check(nonce, |job| jobs.get(&job).copied(), mask, easy());
            assert!(share.is_some(), "{}: {nonce:?}", kit.chip.name);
            good += 1;
        }
        assert!(
            jobs.len() > 3 && good > 50,
            "{}: {good} nonces, {} jobs",
            kit.chip.name,
            jobs.len()
        );
    }
}

/// The longest chain mines: every nonce solves its job and names the chip that found it.
#[test]
fn chain_of_256_mines() {
    for kit in [&BM1366, &BM1368, &BM1370] {
        let mut rig = kit.rig(256);
        rig.check = false;
        rig.bring_up();
        rig.engine
            .set_default(SettingValue::TicketDifficulty(1))
            .unwrap();
        rig.apply();
        let mut jobs = HashMap::new();
        let mut sent = rig.now;
        for chip in 0..256 {
            if chip == 0 || rig.now > sent + 100_000 {
                let work = job(chip as u8);
                let queued = rig.engine.send_job(&work).unwrap();
                jobs.insert(queued.token, work.header);
                rig.run_ms(20);
                sent = rig.now;
            }
            let begin = rig.events.len();
            assert!(rig.sim.mine(chip, EASY_BITS));
            rig.run_ms(5);
            let found: Vec<_> = rig.events[begin..]
                .iter()
                .filter_map(|(_, event)| match event {
                    Event::Nonce(nonce) => Some(*nonce),
                    _ => None,
                })
                .collect();
            assert_eq!(found.len(), 1, "{} chip {chip}", kit.chip.name);
            assert_eq!(found[0].chip, Some(ChipIndex(chip as u16)));
            let share = check(
                &found[0],
                |job| jobs.get(&job).copied(),
                0x1fff_e000,
                easy(),
            );
            assert!(share.is_some(), "{} chip {chip}", kit.chip.name);
        }
    }
}

/// Nonces are credited to the chip that found them: chips found as many as their clocks say.
#[test]
fn nonces_are_credited_to_the_right_chip() {
    for kit in ALL {
        let mut rig = kit.running(5);
        rig.sim.set_nonces(Some(1));
        rig.engine
            .set_default(SettingValue::TicketDifficulty(1))
            .unwrap();
        rig.engine.set_default(mhz(150.0)).unwrap();
        rig.engine.set_override(ChipIndex(3), mhz(50.0)).unwrap();
        rig.apply();
        if kit.chip.rolling.is_some() {
            rig.engine
                .set_override(ChipIndex(4), SettingValue::NonceReporting(false))
                .unwrap();
            rig.apply();
        }
        rig.sim.set_error_rate(1, 1.0);
        let mut stats = NonceStats::<5>::new();
        let mut jobs = HashMap::new();
        rig.engine.send_job(&job(0)).unwrap();
        rig.run_ms(50);
        stats.advance(rig.at(), &rig.engine);
        let mut nonces = 0;
        work(&mut rig, &mut jobs, |e| {
            if let Event::Nonce(nonce) = e {
                stats.record(nonce, nonce.chip != Some(ChipIndex(1)));
                nonces += 1;
            }
            (nonces == 4000).then_some(())
        });
        stats.advance(rig.at(), &rig.engine);
        if kit.chip.nonce == spec::NonceLayout::Undetermined {
            assert_eq!(stats.unassigned(), 4000);
            continue;
        }
        assert_eq!(stats.unassigned(), 0, "{}", kit.chip.name);
        assert_eq!((stats.good()[1], stats.errors()[0]), (0, 0));
        for i in 0..5 {
            let found = stats.good()[i] + stats.errors()[i];
            let expected = stats.expected()[i];
            let deviation = (found as f32 - expected).abs();
            assert!(
                deviation <= 5.0 * expected.sqrt() + 0.1,
                "{} chip {i}: {found} nonces, {expected} expected",
                kit.chip.name
            );
        }
        assert!(stats.idle(1.0).next().is_none());
    }
}

#[test]
fn a_chip_that_finds_nothing_is_noticed() {
    let mut rig = BM1370.running(4);
    rig.sim.set_nonces(Some(1));
    rig.sim.set_alive(2, false);
    let mut stats = NonceStats::<4>::new();
    let mut jobs = HashMap::new();
    stats.advance(rig.at(), &rig.engine);
    let mut nonces = 0;
    work(&mut rig, &mut jobs, |e| {
        if let Event::Nonce(nonce) = e {
            stats.record(nonce, true);
            nonces += 1;
        }
        (nonces == 100).then_some(())
    });
    stats.advance(rig.at(), &rig.engine);
    assert_eq!(stats.idle(10.0).collect::<Vec<_>>(), [ChipIndex(2)]);
}

/// Upstream's ramp of the whole chain moved a chip with its own clock by 206 MHz.
#[test]
fn changing_the_chain_never_moves_a_chip_with_a_clock_of_its_own() {
    for kit in ALL {
        let mut rig = kit.running(4);
        let own = ChipIndex(2);
        rig.engine.set_override(own, mhz(100.0)).unwrap();
        rig.apply();
        rig.sim.clear_history();
        rig.engine.set_default(mhz(300.0)).unwrap();
        rig.apply();
        assert!(rig.sim.clock_changes().iter().all(|c| c.chip != 2));
        assert!((rig.sim.clock(2) - 100e6).abs() < 1.0);
        rig.assert_gentle();
        rig.engine
            .clear_override(own, Setting::HashFrequency)
            .unwrap();
        rig.apply();
        assert!((rig.sim.clock(2) - 300e6).abs() < 1.0);
        rig.assert_gentle();
        rig.assert_as_wanted();
    }
}

/// Changing the goal while the chain moves: up, then down again, then pausing.
#[test]
fn a_ramp_can_be_redirected_and_paused() {
    for kit in ALL {
        let mut rig = kit.running(2);
        rig.engine.set_default(mhz(400.0)).unwrap();
        rig.engine.apply().unwrap();
        rig.run_ms(500);
        rig.engine.set_default(mhz(62.5)).unwrap();
        rig.run_ms(20);
        rig.engine.pause().unwrap();
        let here = rig.sim.clock(0);
        assert!(here > 62.5e6);
        rig.run_ms(5_000);
        assert_eq!(rig.sim.clock(0), here);
        rig.apply();
        rig.assert_as_wanted();
        rig.assert_gentle();
        let top = rig
            .sim
            .clock_changes()
            .iter()
            .map(|c| c.to)
            .fold(0.0, f64::max);
        assert!(top < 200e6);
    }
}

/// While clocks differ and move, the hash counting number never exceeds what the fastest chip can
/// take: no chip searches into its neighbour's share.
#[test]
fn a_board_can_have_waits_of_its_own() {
    let mut rig = BM1370.running(3);
    let steps = |rig: &mut Rig, to: f64| {
        rig.sim.clear_history();
        rig.engine.set_default(mhz(to)).unwrap();
        rig.apply();
        let changes = rig.sim.clock_changes().iter().filter(|c| c.chip == 1);
        let times: Vec<u64> = changes.map(|c| c.at).collect();
        let gaps = times.windows(2).map(|pair| pair[1] - pair[0]);
        (times.len(), gaps.clone().min(), gaps.max())
    };
    // The chip's table: 400 ms up. A command takes less than 2 ms.
    let (count, least, most) = steps(&mut rig, 100.0);
    assert_eq!(count, 4);
    assert!(least >= Some(400_000) && most < Some(402_000), "{most:?}");
    rig.engine.set_settle(SettleTable::constant(20_000));
    let (count, least, most) = steps(&mut rig, 75.0);
    assert_eq!(count, 4);
    assert!(least >= Some(20_000) && most < Some(22_000), "{most:?}");
    rig.assert_as_wanted();
}

#[test]
fn chips_never_search_each_others_nonces() {
    for kit in ALL.into_iter().filter(|kit| kit.chip.rolling.is_some()) {
        let mut rig = kit.running(4);
        rig.engine.set_default(mhz(200.0)).unwrap();
        rig.engine.set_override(ChipIndex(1), mhz(400.0)).unwrap();
        rig.engine.apply().unwrap();
        let mut down = false;
        loop {
            let event = rig.step(u64::MAX);
            let bits_per_core = 25;
            let mut starts: Vec<_> = (0..4).map(|i| rig.sim.nonce_range(i)).collect();
            starts.sort_unstable();
            starts.push((1 << bits_per_core, 0));
            for pair in starts
                .windows(2)
                .filter(|_| kit.chip.nonce != spec::NonceLayout::Undetermined)
            {
                let (start, swept) = pair[0];
                assert!(start + swept <= pair[1].0, "{}: {starts:x?}", kit.chip.name);
            }
            if matches!(event, Some(Event::Applied(_))) {
                if down {
                    break;
                }
                down = true;
                rig.engine.set_override(ChipIndex(1), mhz(100.0)).unwrap();
                rig.engine.apply().unwrap();
            }
        }
        rig.assert_as_wanted();
    }
}

/// Upstream ignored a second version mask and returned `Ok`.
#[test]
fn the_version_mask_can_be_changed_later() {
    for kit in ALL {
        let mut rig = kit.running(3);
        let mask = SettingValue::VersionMask(0x001f_e000);
        if kit.chip.rolling.is_none() {
            assert_eq!(rig.engine.set_default(mask), Err(Error::Unsupported));
            continue;
        }
        let before = rig.engine.job_duration_us().unwrap();
        rig.engine.set_default(mask).unwrap();
        rig.engine
            .set_default(SettingValue::TicketDifficulty(1))
            .unwrap();
        rig.apply();
        for i in 0..3 {
            assert_eq!(rig.sim.register(i, 0xa4) & 0xffff, 0x00ff);
        }
        // 8 bits less, 256 times sooner.
        assert_eq!(rig.engine.job_duration_us().unwrap(), before / 256);
        rig.sim.set_nonces(Some(1));
        let mut jobs = HashMap::new();
        let mut nonces = 0;
        work(&mut rig, &mut jobs, |e| {
            if let Event::Nonce(nonce) = e {
                let Rolled::VersionBits(bits) = nonce.rolled else {
                    panic!("no version");
                };
                assert_eq!(bits & !0x001f_e000, 0);
                nonces += 1;
            }
            (nonces == 200).then_some(())
        });
        assert_eq!(
            rig.engine.set_default(SettingValue::VersionMask(0)),
            Err(Error::OutOfRange)
        );
        assert_eq!(
            rig.engine
                .set_default(SettingValue::VersionMask(0x3fff_e000)),
            Err(Error::OutOfRange)
        );
    }
}

/// A temperature is measured while the chain ramps. The measurement waits for conversions on its
/// own time: the ramp takes no longer than without it.
#[test]
fn sensors_can_be_read_during_a_ramp() {
    for kit in [&BM1368, &BM1370, &BM1372] {
        let ramp = |measure: bool| {
            let mut rig = kit.running(2);
            rig.sim.set_temperature(1, 61.0);
            rig.engine.set_default(mhz(300.0)).unwrap();
            rig.engine.apply().unwrap();
            let begin = rig.now;
            let mut readings = 0;
            let mut jobs = HashMap::new();
            loop {
                if measure && rig.engine.read_lane_free() {
                    rig.engine
                        .read_telemetry(ChipIndex(1), Measurement::DieTemperature)
                        .unwrap();
                }
                match rig.step(u64::MAX) {
                    Some(Event::Reading {
                        chip,
                        reading: Reading::DieTemperature(milli),
                    }) => {
                        assert_eq!(chip, ChipIndex(1));
                        assert!((milli - 61_000).abs() < 200, "{}: {milli}", kit.chip.name);
                        readings += 1;
                    }
                    Some(Event::WorkWanted) => {
                        let job = job(3);
                        let queued = rig.engine.send_job(&job).unwrap();
                        jobs.insert(queued.token, job.header);
                    }
                    Some(Event::ReadFailed) => panic!("{}", kit.chip.name),
                    Some(Event::Applied(_)) => break,
                    _ => {}
                }
            }
            rig.assert_as_wanted();
            rig.assert_gentle();
            assert!(!jobs.is_empty());
            (rig.now - begin, readings)
        };
        let (alone, _) = ramp(false);
        let (together, readings) = ramp(true);
        assert!(readings >= 3, "{}: {readings} readings", kit.chip.name);
        // The difference is at most a few frames on the wire for each of the 36 steps.
        let late = together.saturating_sub(alone);
        assert!(late < 100_000, "{}: {late} us later", kit.chip.name);
    }
}

#[test]
fn nonces_during_a_change_of_reply_length_are_not_lost() {
    // Nonces of 9 and 11 bytes side by side: a chip resets itself and answers in the short form
    // again. Its replies are noise, but those of the others are understood.
    let mut rig = BM1370.running(3);
    rig.sim.set_nonces(Some(1));
    let mut jobs = HashMap::new();
    work(&mut rig, &mut jobs, |e| {
        matches!(e, Event::Nonce(_)).then_some(())
    });
    rig.sim.fault_reply(2, bm13xx_sim::ReplyFault::LoseByte(4));
    rig.sim
        .fault_reply(4, bm13xx_sim::ReplyFault::Damage(7, 0x10));
    rig.sim
        .fault_reply(6, bm13xx_sim::ReplyFault::Insert(3, 0xaa));
    let mut nonces = 0;
    work(&mut rig, &mut jobs, |e| {
        nonces += matches!(e, Event::Nonce(_)) as u32;
        (nonces == 40).then_some(())
    });
    let counters = rig.engine.counters();
    assert!((3..=6).contains(&counters.bad_checksums), "{counters:?}");
}

#[test]
fn a_reused_slot_names_both_jobs() {
    let mut rig = BM1370.running(1);
    let mut tokens = Vec::new();
    for i in 0..17 {
        let queued = rig.engine.send_job(&job(i)).unwrap();
        assert_eq!(queued.replaced, None);
        tokens.push(queued.token);
        rig.run_ms(20);
    }
    rig.sim.mine(0, 1);
    let nonce = rig.until(|e| match e {
        Event::Nonce(nonce) => Some(*nonce),
        _ => None,
    });
    assert_eq!(
        (nonce.job, nonce.previous_job),
        (Some(tokens[16]), Some(tokens[0]))
    );
    // An unsent job gives way to a newer one.
    let first = rig.engine.send_job(&job(1)).unwrap();
    let second = rig.engine.send_job(&job(2)).unwrap();
    assert_eq!(second.replaced, Some(first.token));
}

/// Work is asked for before it runs out, and right after bring-up.
#[test]
fn a_job_is_unsent_until_its_last_byte_is_out() {
    let mut rig = BM1370.running(2);
    assert_eq!(rig.engine.unsent_job(), None);
    let first = rig.engine.send_job(&job(1)).unwrap().token;
    assert_eq!(rig.engine.unsent_job(), Some(first));
    // Another one takes its place.
    let second = rig.engine.send_job(&job(2)).unwrap();
    assert_eq!(second.replaced, Some(first));
    assert_eq!(rig.engine.unsent_job(), Some(second.token));
    let now = rig.at();
    while !matches!(rig.engine.poll_output(now), Output::Transmit(_)) {}
    assert_eq!(rig.engine.unsent_job(), Some(second.token), "on its way");
    rig.engine.action_done(now);
    assert_eq!(rig.engine.unsent_job(), None);
    // One that could not be sent is dropped, not unsent.
    let third = rig.engine.send_job(&job(3)).unwrap().token;
    while !matches!(rig.engine.poll_output(now), Output::Transmit(_)) {}
    rig.engine.action_failed(now);
    assert_eq!(rig.engine.unsent_job(), None);
    let dropped = Event::JobDropped(third);
    rig.until(|event| (*event == dropped).then_some(()));
}

#[test]
fn work_is_wanted_in_time() {
    for kit in ALL {
        let mut rig = kit.running(2);
        if kit.chip.rolling.is_some() {
            rig.engine
                .set_default(SettingValue::VersionMask(0x001f_e000))
                .unwrap();
            rig.apply();
        }
        for i in 0..3 {
            rig.engine.send_job(&job(i)).unwrap();
            rig.until(|e| (*e == Event::WorkWanted).then_some(()));
        }
        let times: Vec<u64> = rig
            .events
            .iter()
            .filter(|(_, e)| *e == Event::WorkWanted)
            .map(|(at, _)| *at)
            .collect();
        let duration = rig.engine.job_duration_us().unwrap();
        let gap = times[times.len() - 1] - times[times.len() - 2];
        assert!(
            gap < duration + 20_000 && gap > duration / 2,
            "{}: {gap} {duration}",
            kit.chip.name
        );
    }
}

/// The same request again changes nothing, and nothing is sent for it.
#[test]
fn a_chain_that_is_as_wanted_is_left_in_peace() {
    for kit in ALL {
        let mut rig = kit.running(3);
        rig.verify();
        let before = rig.transmits;
        assert_eq!(rig.apply(), Pending::default());
        assert_eq!(rig.transmits, before);
    }
}

#[test]
fn refusals() {
    let mut rig = BM1370.rig(2);
    let e = &mut rig.engine;
    assert_eq!(e.apply(), Err(Error::WrongPhase));
    assert_eq!(e.send_job(&job(0)), Err(Error::WrongPhase));
    assert_eq!(e.verify(), Err(Error::WrongPhase));
    assert_eq!(e.set_default(mhz(801.0)), Err(Error::OutOfRange));
    assert_eq!(e.set_default(mhz(49.0)), Err(Error::OutOfRange));
    assert_eq!(
        e.set_override(ChipIndex(2), mhz(100.0)),
        Err(Error::NoSuchChip)
    );
    assert_eq!(
        e.set_override(ChipIndex(0), SettingValue::TicketDifficulty(2)),
        Err(Error::Unsupported)
    );
    assert_eq!(
        e.set_default(SettingValue::HashCountingNumber(0)),
        Err(Error::OutOfRange)
    );
    rig.bring_up();
    let e = &mut rig.engine;
    assert_eq!(e.bring_up(), Err(Error::WrongPhase));
    e.verify().unwrap();
    assert_eq!(e.verify(), Err(Error::Busy));
    e.apply().unwrap();
    assert_eq!(e.restart_cores(Chips::One(ChipIndex(0))), Err(Error::Busy));

    let config = |change: fn(&mut Config)| {
        let mut config = BM1370.config(4);
        change(&mut config);
        Engine::<8>::new(config).err()
    };
    assert_eq!(config(|_| {}), None);
    assert_eq!(
        config(|c| c.accept_experimental = false),
        Some(ConfigError::Experimental)
    );
    assert_eq!(config(|c| c.board.chips = 9), Some(ConfigError::ChipCount));
    assert_eq!(config(|c| c.board.chips = 0), Some(ConfigError::ChipCount));
    assert_eq!(config(|c| c.board.domains = 3), Some(ConfigError::Domains));
    assert_eq!(
        config(|c| c.board.baud = 15_000_000),
        Some(ConfigError::Baud)
    );
    assert_eq!(
        config(|c| c.operating.version_mask = 0),
        Some(ConfigError::VersionMask)
    );
    assert_eq!(
        config(|c| c.operating.ticket_difficulty = 0),
        Some(ConfigError::TicketDifficulty)
    );
    assert_eq!(
        config(|c| c.operating.start = Hertz::mhz(400)),
        Some(ConfigError::Frequency)
    );
    assert_eq!(
        config(|c| c.operating.target = Hertz::mhz(900)),
        Some(ConfigError::Frequency)
    );
}

/// Shutdown does not wait for a write that is stuck.
#[test]
fn shutdown_is_the_next_thing_that_happens() {
    let mut rig = BM1370.running(2);
    rig.engine.send_job(&job(0)).unwrap();
    assert!(matches!(
        rig.engine.poll_output(rig.at()),
        Output::Transmit(_)
    ));
    rig.engine.shutdown();
    assert_eq!(
        rig.engine.poll_output(rig.at()),
        Output::SetReset(Level::Low)
    );
    assert_eq!(
        rig.engine.known(ChipIndex(0), Setting::HashFrequency),
        Known::Unknown
    );
}

/// 91 chips with 9 different clocks: every chip gets its own.
#[test]
fn a_full_board_with_different_clocks() {
    for kit in ALL {
        let mut rig = kit.running(kit.full.0);
        for chip in rig.chips() {
            let clock = 100.0 + 6.25 * (chip.0 % 9) as f64;
            rig.engine.set_override(chip, mhz(clock)).unwrap();
        }
        rig.apply();
        rig.assert_as_wanted();
        rig.assert_gentle();
        assert_eq!(rig.verify(), 0);
    }
}
