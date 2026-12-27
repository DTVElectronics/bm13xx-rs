//! The optional modules on a simulated chain: known nonces, tuning, wrong hashes.
mod common;
use bm13xx::pattern::{BITCOIN_BLOCKS_0_TO_2, PatternTest};
use bm13xx::protocol::Header;
use bm13xx::share::check;
use bm13xx::stats::NonceStats;
use bm13xx::tuning::*;
use bm13xx::*;
use common::*;

/// The 80 bytes that are hashed.
fn bytes(header: &Header, nonce: u32) -> [u8; 80] {
    let mut out = [0; 80];
    out[..4].copy_from_slice(&header.version.to_le_bytes());
    out[4..36].copy_from_slice(&header.prev_hash);
    out[36..68].copy_from_slice(&header.merkle_root);
    out[68..72].copy_from_slice(&header.time.to_le_bytes());
    out[72..76].copy_from_slice(&header.bits.to_le_bytes());
    out[76..].copy_from_slice(&nonce.to_le_bytes());
    out
}

/// The first Bitcoin blocks as jobs: the chip that covers a nonce finds it, and the hash that comes
/// out is the hash of that block.
#[test]
fn chips_find_the_first_bitcoin_blocks() {
    for kit in ALL {
        for count in [1, 5, kit.full.0] {
            if kit.chip.nonce == spec::NonceLayout::Undetermined {
                continue;
            }
            let mut rig = kit.running(count);
            for known in &BITCOIN_BLOCKS_0_TO_2 {
                rig.sim.add_solution(bytes(&known.header, known.nonce));
            }
            rig.engine
                .set_default(SettingValue::TicketDifficulty(1))
                .unwrap();
            rig.apply();
            let mut test = PatternTest::<128>::new(&BITCOIN_BLOCKS_0_TO_2);
            let mut shares = 0;
            let mut jobs = 0;
            while let Some(job) = test.next_job(&rig.engine) {
                jobs += 1;
                rig.engine.send_job(&job).unwrap();
                let until = rig.now + 100_000;
                while rig.now < until {
                    let Some(Event::Nonce(nonce)) = rig.step(until) else {
                        continue;
                    };
                    test.on_nonce(&nonce);
                    let mask = 0x1fff_e000;
                    let share = check(&nonce, |_| Some(job.header), mask, 1.0);
                    shares += share.is_some() as u32;
                    // The chip says how good a nonce is; the hash agrees.
                    let hash = share.unwrap().hash;
                    let mut bits = 0;
                    for byte in hash.iter().rev() {
                        bits += byte.leading_zeros();
                        if *byte != 0 {
                            break;
                        }
                    }
                    let reported = rig.engine.reported_zero_bits(&nonce);
                    match nonce.rolled {
                        Rolled::VersionBits(_) => assert_eq!(reported, bits),
                        Rolled::Midstate(_) => assert_eq!(reported, 32),
                    }
                }
            }
            assert_eq!(test.failing().count(), 0, "{} x {count}", kit.chip.name);
            assert_eq!(shares, jobs, "{} x {count}", kit.chip.name);
            assert_eq!(jobs + test.skipped() as u32, 3);
            // Chips stop 80 % into their part of the nonces. For a single chip two of the three are
            // beyond that; where a part ends with the last address, all are, and one is with five.
            let by_address = matches!(kit.chip.name, "BM1362" | "BM1366");
            let skipped = match count {
                _ if kit.chip.name == "BM1397" => 0,
                1 => 2 + by_address as u16,
                5 => by_address as u16,
                _ => test.skipped(),
            };
            assert_eq!(test.skipped(), skipped, "{} x {count}", kit.chip.name);
        }
    }
}

#[test]
fn a_chip_that_misses_its_nonce_is_found() {
    let mut rig = BM1370.running(1);
    let mut test = PatternTest::<1>::new(&BITCOIN_BLOCKS_0_TO_2);
    // Without the solution, the chip stays quiet.
    while let Some(job) = test.next_job(&rig.engine) {
        rig.engine.send_job(&job).unwrap();
        rig.run_ms(100);
    }
    assert_eq!(test.failing().collect::<Vec<_>>(), [0]);
}

/// Wrong hashes are found by hashing again, and counted for the chip that made them.
#[test]
fn hardware_errors() {
    for kit in [&BM1370, &BM1397] {
        let mut rig = kit.running(3);
        rig.sim.set_nonces(Some(8));
        rig.sim.set_error_rate(2, 0.5);
        rig.engine
            .set_default(SettingValue::TicketDifficulty(1))
            .unwrap();
        rig.apply();
        let job = job(9);
        rig.engine.send_job(&job).unwrap();
        rig.run_ms(5);
        let mut stats = NonceStats::<3>::new();
        let mut nonces = 0;
        while nonces < 600 {
            let Some(Event::Nonce(nonce)) = rig.step(u64::MAX) else {
                continue;
            };
            let share = check(&nonce, |_| Some(job.header), 0x1fff_e000, 2f64.powi(-24));
            if let Some(share) = share {
                assert!(share.difficulty() >= 2f64.powi(-24));
            }
            stats.record(&nonce, share.is_some());
            nonces += 1;
        }
        let errors = stats.errors();
        assert_eq!(errors[..2], [0, 0]);
        assert!((60..140).contains(&errors[2]), "{errors:?}");
    }
}

/// The whole tuning loop: chips that make errors above a clock of their own end up below it, and
/// the chain works all the time.
#[test]
fn tuning_finds_what_each_chip_can_do() {
    const LIMITS: [f64; 4] = [130e6, 112e6, 1000e6, 119e6];
    let mut rig = BM1362.running(4);
    rig.check = false;
    rig.sim.set_nonces(Some(1));
    rig.engine
        .set_default(SettingValue::TicketDifficulty(1))
        .unwrap();
    rig.engine.set_default(mhz(100.0)).unwrap();
    rig.apply();
    let clocks: Vec<_> = rig
        .chips()
        .map(|chip| rig.engine.frequency(chip).unwrap())
        .collect();
    let mut sweep = FreqSweep::<4>::new(
        SweepConfig {
            // The counts of a test are small, so chance needs more room.
            chip_margin: 10.0,
            chain_margin: 40.0,
            domain_spread: 100.0,
            max_flat_rounds: 10,
            ..SweepConfig::new(Hertz::mhz(150))
        },
        &clocks,
        1,
    );
    while !sweep.is_done() {
        for (chip, &clock) in rig.chips().zip(sweep.targets()) {
            rig.engine
                .set_override(chip, SettingValue::HashFrequency(clock))
                .unwrap();
        }
        rig.apply();
        for (i, limit) in LIMITS.into_iter().enumerate() {
            let rate = if rig.sim.clock(i) > limit { 0.5 } else { 0.0 };
            rig.sim.set_error_rate(i, rate);
        }
        let job = job(1);
        rig.engine.send_job(&job).unwrap();
        rig.run_ms(5);
        let mut stats = NonceStats::<4>::new();
        stats.advance(rig.at(), &rig.engine);
        let until = rig.now + 30_000_000;
        while rig.now < until {
            if let Some(Event::Nonce(nonce)) = rig.step(until) {
                // One zero bit is what the simulated chips look for here.
                let share = check(&nonce, |_| Some(job.header), 0x1fff_e000, 2f64.powi(-31));
                stats.record(&nonce, share.is_some());
            }
        }
        stats.advance(rig.at(), &rig.engine);
        // Half of the wrong hashes pass a check for a single bit; that is enough to tell.
        sweep
            .round(&stats.good()[..4], &stats.expected()[..4])
            .unwrap();
    }
    let result: Vec<f64> = sweep.targets().iter().map(|f| f.0 as f64).collect();
    for (i, limit) in LIMITS.into_iter().enumerate() {
        assert!(result[i] < limit, "{result:?}");
    }
    assert!(result[2] > result[0] && result[0] > result[1], "{result:?}");
}

/// A register written behind the engine's back can hold anything.
#[test]
fn absurd_hash_counting_number() {
    for kit in ALL {
        let mut rig = kit.running(1);
        rig.engine
            .write_register(Chips::All, 0x10, u32::MAX)
            .unwrap();
        rig.until(|e| matches!(e, Event::ReadDone { .. }).then_some(()));
        rig.verify();
        rig.verify();
        assert!(rig.engine.job_duration_us().is_some());
        rig.engine.send_job(&job(0)).unwrap();
        rig.run_ms(10);
        rig.apply();
        rig.assert_as_wanted();
    }
}
