//! Measurements, core registers, I2C and register reads, against values set in the simulation.
mod common;
use std::collections::HashMap;

use bm13xx::*;
use bm13xx_sim::ReplyFault;
use common::*;

/// Wait for the end of a read and return what it reported.
fn answers(rig: &mut Rig) -> Result<Vec<Event>, ()> {
    let begin = rig.events.len();
    let good = rig.until(|e| match e {
        Event::ReadDone { .. } => Some(true),
        Event::ReadFailed => Some(false),
        _ => None,
    });
    let events = rig.events[begin..rig.events.len() - 1].iter();
    let events = events
        .map(|(_, event)| *event)
        .filter(|event| *event != Event::WorkWanted)
        .collect();
    if good { Ok(events) } else { Err(()) }
}

fn measure(rig: &mut Rig, chip: u16, what: Measurement) -> Vec<Reading> {
    rig.engine.read_telemetry(ChipIndex(chip), what).unwrap();
    let events = answers(rig).unwrap_or_else(|()| panic!("{}: {what:?}", rig.kit.chip.name));
    let mut readings = Vec::new();
    for event in events {
        if let Event::Reading {
            chip: from,
            reading,
        } = event
        {
            assert_eq!(from, ChipIndex(chip));
            readings.push(reading);
        }
    }
    readings
}

/// Each measurement either agrees with the simulated chip, or is refused by a chip without it.
#[test]
fn every_measurement_of_every_chip() {
    let mut supported = Vec::new();
    for kit in ALL {
        let mut rig = kit.running(3);
        let chip = ChipIndex(1);
        rig.engine.set_override(chip, mhz(100.0)).unwrap();
        rig.apply();
        rig.sim.set_temperature(1, 67.0);
        for (channel, mv) in [295.0, 305.0, 750.0, 1180.0].into_iter().enumerate() {
            rig.sim.set_supply(1, channel, mv);
        }
        let mut names = Vec::new();
        let mut can = |rig: &mut Rig, what| match rig.engine.read_telemetry(chip, what) {
            Err(Error::Unsupported) => false,
            Err(error) => panic!("{error}"),
            Ok(()) => {
                answers(rig).unwrap();
                names.push(what);
                true
            }
        };
        if can(&mut rig, Measurement::DieTemperature) {
            let [Reading::DieTemperature(milli)] =
                measure(&mut rig, 1, Measurement::DieTemperature)[..]
            else {
                panic!("one temperature");
            };
            assert!((milli - 67_000).abs() < 200, "{}: {milli}", kit.chip.name);
        }
        for channel in 0..4 {
            let what = Measurement::SupplyVoltage(channel);
            if can(&mut rig, what) {
                let [
                    Reading::SupplyVoltage {
                        channel: from,
                        microvolts,
                    },
                ] = measure(&mut rig, 1, what)[..]
                else {
                    panic!("one voltage");
                };
                let expected = [295_000, 305_000, 750_000, 1_180_000][channel as usize];
                assert_eq!(from, channel);
                assert!((microvolts - expected).abs() < 200, "{microvolts}");
            }
        }
        if can(&mut rig, Measurement::HashClock) {
            let hz = |chip, rig: &mut Rig| match measure(rig, chip, Measurement::HashClock)[..] {
                [Reading::HashClock(hz)] => hz.0,
                _ => panic!("one clock"),
            };
            assert!(hz(1, &mut rig).abs_diff(100_000_000) < 100_000);
            assert!(hz(2, &mut rig).abs_diff(75_000_000) < 100_000);
        }
        assert!(can(&mut rig, Measurement::PllLock));
        assert_eq!(
            measure(&mut rig, 1, Measurement::PllLock),
            [Reading::PllLock(true)]
        );
        // The counters: hash rate from two readings ten seconds apart.
        if can(&mut rig, Measurement::HashCounter) {
            rig.engine.send_job(&job(1)).unwrap();
            let count = |rig: &mut Rig| {
                let [Reading::HashCounter(count)] = measure(rig, 1, Measurement::HashCounter)[..]
                else {
                    panic!("one counter");
                };
                (rig.now, count)
            };
            let (from, before) = count(&mut rig);
            rig.run_ms(10_000);
            let (to, after) = count(&mut rig);
            let rate = (after - before) as f64 * 4_294_967_296.0 / ((to - from) as f64 / 1e6);
            let expected = 100e6 * kit.chip.geometry.small_cores() as f64;
            assert!((rate / expected - 1.0).abs() < 0.01, "{rate} {expected}");
        }
        if can(&mut rig, Measurement::DomainCounters) {
            let [Reading::HashCounter(all)] = measure(&mut rig, 1, Measurement::HashCounter)[..]
            else {
                panic!("one counter");
            };
            let readings = measure(&mut rig, 1, Measurement::DomainCounters);
            assert_eq!(readings.len(), kit.chip.telemetry.domain_counters.len());
            let mut sum = 0;
            for (i, reading) in readings.into_iter().enumerate() {
                let Reading::DomainCounter { domain, count } = reading else {
                    panic!("domain counters");
                };
                assert_eq!(domain as usize, i);
                sum += count;
            }
            assert!(sum.abs_diff(all) <= 40, "{sum} {all}");
        }
        // Nothing of all this has changed a setting.
        rig.assert_as_wanted();
        assert_eq!(rig.verify(), 0);
        supported.push((kit.chip.name, names.len()));
    }
    assert_eq!(
        supported,
        [
            ("BM1362", 3),
            ("BM1366", 4),
            ("BM1368", 5),
            ("BM1370", 9),
            ("BM1372", 9),
            ("BM1372", 9),
            ("BM1397", 1)
        ]
    );
}

#[test]
fn core_registers() {
    for kit in [&BM1362, &BM1366, &BM1368, &BM1370] {
        let cores = kit.chip.geometry.cores;
        let mut rig = kit.running(2);
        rig.engine.send_job(&job(1)).unwrap();
        rig.run_ms(100_000);
        let gate = rig.sim.register(1, 0x18);
        let chip = ChipIndex(1);
        let ask = |rig: &mut Rig, core, probe| {
            rig.engine.read_cores(chip, core, probe).unwrap();
            let mut values = HashMap::new();
            for event in answers(rig).expect("an answer") {
                if let Event::Core {
                    chip: from,
                    core,
                    value,
                } = event
                {
                    assert_eq!(from, chip);
                    assert_eq!(values.insert(core, value), None);
                }
            }
            values
        };
        let access = kit.chip.telemetry.cores.unwrap();
        let clocks = ask(&mut rig, None, CoreProbe::HashClock);
        assert_eq!(clocks.len(), cores as usize);
        for &value in clocks.values() {
            assert_eq!(access.hash_clock(value, Hertz::mhz(25)), Hertz::mhz(75));
        }
        let mut seen = Vec::new();
        for which in 0..4 {
            let values = ask(&mut rig, None, CoreProbe::ProcessMonitor(which));
            assert_eq!(values.len(), cores as usize);
            for (&core, &value) in &values {
                assert_eq!(value, rig.sim.process_monitor(1, core, which));
            }
            seen.push(values[&3]);
        }
        seen.sort_unstable();
        seen.dedup();
        assert!(seen.len() > 1, "the four monitors differ");
        assert!(ask(&mut rig, None, CoreProbe::GoldTickets)[&5] > 0);
        let one = ask(&mut rig, Some(7), CoreProbe::Register(0));
        assert_eq!(one, HashMap::from([(7, kit.clock_delay as u16)]));
        assert_eq!(rig.sim.register(1, 0x18), gate, "the gate is as before");
        rig.assert_as_wanted();

        let e = &mut rig.engine;
        assert_eq!(
            e.read_cores(chip, Some(cores), CoreProbe::GoldTickets),
            Err(Error::OutOfRange)
        );
        assert_eq!(
            e.read_cores(chip, None, CoreProbe::ProcessMonitor(4)),
            Err(Error::OutOfRange)
        );
    }
    for kit in [&BM1372, &BM1397] {
        let e = &mut kit.running(1).engine;
        assert_eq!(
            e.read_cores(ChipIndex(0), None, CoreProbe::HashClock),
            Err(Error::Unsupported)
        );
    }
}

/// Nonce reporting is switched in the same register that lets the cores answer. The setting wins:
/// the read fails, and does not undo it.
#[test]
fn reading_cores_does_not_undo_a_setting() {
    let mut rig = BM1370.running(2);
    rig.engine
        .read_cores(ChipIndex(0), None, CoreProbe::HashClock)
        .unwrap();
    rig.run_ms(12);
    rig.engine
        .set_override(ChipIndex(0), SettingValue::NonceReporting(false))
        .unwrap();
    rig.engine.apply().unwrap();
    assert_eq!(answers(&mut rig), Err(()));
    rig.assert_as_wanted();
    assert_eq!(rig.sim.register(0, 0x18) & 0xffff_0000, 0);
}

/// A sensor behind the chip, reached through the chip's I2C master.
#[test]
fn i2c_through_the_chip() {
    let mut rig = BM1397.running(3);
    let mut registers = [0; 256];
    registers[1] = 58;
    rig.sim.attach_i2c(2, 0x4c, registers);
    let transfer = |device, register, write| I2cTransfer {
        device,
        register,
        write,
    };
    let mut run = |chip, transfer| {
        rig.engine.i2c_transfer(ChipIndex(chip), transfer).unwrap();
        answers(&mut rig).unwrap()
    };
    let value = |chip, value| Event::I2c {
        chip: ChipIndex(chip),
        value,
    };
    assert_eq!(run(2, transfer(0x4c, 1, None)), [value(2, 58)]);
    run(2, transfer(0x4c, 0x11, Some(0xfd)));
    assert_eq!(run(2, transfer(0x4c, 0x11, None)), [value(2, 0xfd)]);
    // Nobody there.
    assert_eq!(run(0, transfer(0x4c, 1, None)), [value(0, 0xff)]);
    assert_eq!(rig.sim.i2c_register(2, 0x11), Some(0xfd));
    rig.assert_as_wanted();
    let e = &mut BM1370.running(1).engine;
    assert_eq!(
        e.i2c_transfer(ChipIndex(0), transfer(0x4c, 1, None)),
        Err(Error::Unsupported)
    );
}

#[test]
fn registers_of_one_chip_and_of_all() {
    let mut rig = BM1368.running(5);
    rig.engine
        .read_register(Chips::One(ChipIndex(3)), 0x14)
        .unwrap();
    let register = |chip, register, value| Event::Register {
        chip: Some(ChipIndex(chip)),
        register,
        value,
    };
    let mask = rig.sim.register(3, 0x14);
    assert_eq!(answers(&mut rig).unwrap(), [register(3, 0x14, mask)]);
    rig.engine.read_register(Chips::All, 0x10).unwrap();
    let expected: Vec<_> = (0..5)
        .map(|i| register(i, 0x10, rig.sim.register(i as usize, 0x10)))
        .collect();
    assert_eq!(answers(&mut rig).unwrap(), expected);
}

/// Lost and damaged answers: the read is repeated, and fails after three tries.
#[test]
fn reads_survive_bad_replies() {
    let faults = [
        ReplyFault::Lose,
        ReplyFault::LoseByte(3),
        ReplyFault::Damage(5, 1),
        ReplyFault::Insert(2, 0x55),
    ];
    for fault in faults {
        for kit in ALL {
            let mut rig = kit.running(2);
            for bad in 1..=2 {
                for skip in 0..bad {
                    rig.sim.fault_reply(skip, fault);
                }
                rig.engine
                    .read_register(Chips::One(ChipIndex(1)), 0x10)
                    .unwrap();
                let got = answers(&mut rig).unwrap();
                let value = rig.sim.register(1, 0x10);
                assert!(
                    matches!(got[..], [Event::Register { value: v, .. }] if v == value),
                    "{}: {fault:?} {got:?}",
                    kit.chip.name
                );
            }
        }
    }
    let mut rig = BM1370.running(2);
    for skip in 0..3 {
        rig.sim.fault_reply(skip, ReplyFault::Lose);
    }
    rig.engine
        .read_register(Chips::One(ChipIndex(1)), 0x10)
        .unwrap();
    assert_eq!(answers(&mut rig), Err(()));
}

/// A chip that dies during a measurement ends it, and the lane is free again.
#[test]
fn a_dying_chip_ends_a_measurement() {
    let mut rig = BM1370.running(2);
    rig.engine
        .read_telemetry(ChipIndex(1), Measurement::DieTemperature)
        .unwrap();
    assert_eq!(
        rig.engine
            .read_telemetry(ChipIndex(0), Measurement::PllLock),
        Err(Error::Busy)
    );
    rig.run_ms(300);
    rig.sim.set_alive(1, false);
    assert_eq!(answers(&mut rig), Err(()));
    assert!(rig.engine.read_lane_free());
    assert_eq!(
        measure(&mut rig, 0, Measurement::PllLock),
        [Reading::PllLock(true)]
    );
}

/// The PLL register is written while its answer is on the way: the old value is not taken for the
/// new one.
#[test]
fn verifying_during_a_ramp_reports_no_mismatch() {
    for kit in ALL {
        let mut rig = kit.running(4);
        rig.engine.set_default(mhz(200.0)).unwrap();
        rig.engine.apply().unwrap();
        let mut verified = 0;
        loop {
            if rig.engine.read_lane_free() {
                rig.engine.verify().unwrap();
            }
            match rig.step(u64::MAX) {
                Some(Event::VerifyDone { mismatches }) => {
                    assert_eq!(mismatches, 0);
                    verified += 1;
                }
                Some(Event::Applied(_)) => break,
                Some(event @ (Event::Mismatch { .. } | Event::ChipSilent { .. })) => {
                    panic!("{}: {event:?}", kit.chip.name)
                }
                _ => {}
            }
        }
        assert!(verified > 3);
        rig.assert_as_wanted();
    }
}

/// Writing behind the engine's back makes the setting unknown, not wrong.
#[test]
fn raw_writes() {
    let mut rig = BM1370.running(2);
    let chip = ChipIndex(1);
    rig.engine
        .write_core_register(Chips::One(chip), Some(7), 0, 0x99)
        .unwrap();
    answers(&mut rig).unwrap();
    assert_eq!(rig.sim.core_register(1, 7, 0), 0x99);
    assert_eq!(rig.sim.core_register(1, 8, 0), 0x10);
    assert_eq!(rig.engine.known(chip, Setting::ClockDelay), Known::Unknown);
    rig.engine
        .write_register(Chips::One(chip), 0x18, 0x1234)
        .unwrap();
    answers(&mut rig).unwrap();
    rig.apply();
    assert_eq!(rig.sim.register(1, 0x18), 0xf000_c100);
}
