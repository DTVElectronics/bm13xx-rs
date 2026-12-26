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
