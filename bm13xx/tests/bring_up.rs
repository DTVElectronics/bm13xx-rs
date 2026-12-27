//! From reset to hashing, for every chip at several chain lengths.
mod common;
use bm13xx::*;
use common::*;

#[test]
fn every_chip_comes_up_as_wanted() {
    for kit in ALL {
        for chips in kit.lengths() {
            let rig = kit.running(chips);
            assert_eq!(rig.engine.phase(), Phase::Running);
            rig.assert_as_wanted();
            for i in 0..chips as usize {
                assert!((rig.sim.chip_baud(i) / kit.baud as f64 - 1.0).abs() < 0.05);
                assert!(rig.sim.address(i).is_some());
            }
        }
    }
}

/// Chips with 8 address bits fill all 256 addresses. Beyond 128 chips no even spacing is left.
#[test]
fn long_chains() {
    for kit in [&BM1362, &BM1366, &BM1368, &BM1370, &BM1397] {
        for chips in [127, 128, 129, 200, 255, 256] {
            let mut rig = kit.rig(chips);
            rig.check = false; // Slow, and done above.
            rig.bring_up();
            rig.assert_as_wanted();
            let addresses: std::collections::BTreeSet<_> = (0..chips as usize)
                .map(|i| rig.sim.address(i).unwrap())
                .collect();
            assert_eq!(
                addresses.len(),
                chips as usize,
                "every chip its own address"
            );
        }
        assert!(matches!(
            Engine::<512>::new(kit.config(257)),
            Err(ConfigError::ChipCount)
        ));
    }
}

/// Every known board comes up with its preset and reaches the clock it was captured at.
#[test]
fn known_boards() {
    let known = [
        (&BM1362, boards::S19J_PRO),
        (&BM1366, boards::S19_XP),
        (&BM1366, boards::S19K_PRO),
        (&BM1368, boards::S21),
        (&BM1370, boards::S21_PRO),
        (&BM1370, boards::S21_XP),
        (&BM1372, boards::NAJA_DUO),
        (&BM1373, boards::NAJA_DUO),
    ];
    for (kit, board) in known {
        let config = Config {
            board,
            operating: Operating {
                target: board.frequency.1,
                ..kit.config(1).operating
            },
            ..kit.config(1)
        };
        let mut rig = Rig::new(kit, config);
        rig.check = false; // Slow, and done above.
        rig.bring_up();
        rig.assert_as_wanted();
        rig.assert_gentle();
        assert_eq!(rig.verify(), 0);
    }
}

/// 91 chips with 2040 small cores at 490 MHz.
#[test]
fn hashrate() {
    let mut config = BM1370.config(1);
    config.board = boards::S21_XP;
    config.operating.target = Hertz::mhz(490);
    config.operating.ticket_difficulty = 256;
    let mut rig = Rig::new(&BM1370, config);
    rig.check = false;
    rig.bring_up();
    let near = |a: f32, b: f64| (a as f64 / b - 1.0).abs() < 1e-3;
    assert!(near(rig.engine.nominal_hashrate(), 90.96e12));
    let nonces = rig.engine.expected_nonce_rate(ChipIndex(7));
    assert!(near(nonces, 999.6e9 / 256.0 / 2f64.powi(32)));
}

/// One command gets lost on its way to all chips, and the host cannot know. Afterwards either the
/// bring-up has failed, or there is a chip at each address and it understands the host. (It may be
/// another one than it should: if the first address is lost, each chip takes that of the next, and
/// the last one answers as chip 0. No reply can tell.)
#[test]
fn a_lost_command_leaves_no_chip_deaf() {
    for kit in ALL {
        for chips in [1, 3] {
            for lost in 0..kit.running(chips).transmits {
                let mut rig = kit.rig(chips);
                rig.check = false;
                rig.engine.bring_up().unwrap();
                let up = loop {
                    if rig.transmits == lost {
                        rig.sim.lose_frames(1);
                    }
                    match rig.step(u64::MAX) {
                        Some(Event::Running { .. }) => break true,
                        Some(Event::BringUpFailed(_)) => break false,
                        _ if rig.transmits > lost => rig.sim.lose_frames(0),
                        _ => {}
                    }
                };
                if !up {
                    continue;
                }
                let stride = kit.chip.geometry.stride(chips).unwrap();
                let address = |i| rig.sim.address(i as usize).unwrap_or(0) as u16;
                for i in 0..chips {
                    let what = format!("{} without command {lost}, chip {i}", kit.chip.name);
                    assert!((0..chips).any(|j| address(j) == i * stride), "{what}");
                    let baud = rig.sim.chip_baud(i as usize) / kit.baud as f64;
                    assert!((baud - 1.0).abs() < 0.05, "{what}: {baud}");
                }
            }
        }
    }
}
