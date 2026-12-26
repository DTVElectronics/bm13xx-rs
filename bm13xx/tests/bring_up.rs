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
