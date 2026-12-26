//! The bring-up of a full board, compared with what the stock firmware sends.
//!
//! The files in `captures/` hold every register write of our bring-up, in order. They were put
//! together from the captures in the documentation tests of bm13xx-rs at commit 69e5eb8 (by Georges
//! Palauqui and contributors, MIT OR Apache-2.0). Each line has the chip address (`*` for all), the
//! register, the value, and the least wait in milliseconds. `+` in front: we send this and the
//! captures do not show it. `-` in front: the captures have it and we do not. A reason follows in
//! both cases. Captured lines for other boards and other baud rates are left out.
mod common;
use bm13xx_sim::Command;
use common::*;

/// Our writes in the format of the files. Of the settings made chip by chip, only those of the
/// first chip are listed, unless they are about voltage domains or a share of the nonces. The ramp
/// is tested elsewhere.
fn ours(kit: &'static Kit) -> Vec<(String, u64)> {
    let rig = kit.running(kit.full.0);
    let commands = rig.sim.commands();
    let mut out = Vec::new();
    for (i, (at, command)) in commands.iter().enumerate() {
        let (who, register, value) = match *command {
            Command::Write {
                to,
                register,
                value,
            } => (to, register, value),
            _ => continue,
        };
        let listed = match who {
            None | Some(0) => register != 0x08,
            Some(chip) => matches!(register, 0x58 | 0x2c) || register == 0x0c && chip <= 0x0a,
        };
        if !listed {
            continue;
        }
        let who = who.map_or("*".into(), |chip| format!("{chip:02x}"));
        let next = commands.get(i + 1).map_or(u64::MAX, |(at, _)| *at);
        out.push((format!("{who} {register:02x}={value:08x}"), next - at));
    }
    out
}

fn compare(kit: &'static Kit, file: &str) {
    let ours = ours(kit);
    let mut at = 0;
    for line in file.lines() {
        let line = line.split('#').next().unwrap().trim();
        if line.is_empty() || line.starts_with('-') {
            continue;
        }
        let line = line.trim_start_matches('+').trim();
        let (write, wait_ms) = line.rsplit_once(' ').unwrap();
        let (sent, wait) = ours.get(at).unwrap_or_else(|| panic!("{line}: missing"));
        assert_eq!(sent, write, "{} write {at}", kit.chip.name);
        let wait_ms: u64 = wait_ms.parse().unwrap();
        assert!(*wait >= wait_ms * 1000, "{line}: only {wait} us");
        at += 1;
    }
    assert_eq!(ours.len(), at, "{}: {:?}", kit.chip.name, &ours[at..]);
}

#[test]
fn bring_up_follows_the_captures() {
    if std::env::var("PRINT_BRING_UP").is_ok() {
        for kit in ALL {
            println!("{}", kit.chip.name);
            for (write, wait) in ours(kit) {
                println!("{write} {}", wait / 1000);
            }
        }
    }
    compare(&BM1362, include_str!("captures/bm1362.txt"));
    compare(&BM1366, include_str!("captures/bm1366.txt"));
    compare(&BM1368, include_str!("captures/bm1368.txt"));
    compare(&BM1370, include_str!("captures/bm1370.txt"));
    compare(&BM1372, include_str!("captures/bm1372.txt"));
    compare(&BM1397, include_str!("captures/bm1397.txt"));
}
