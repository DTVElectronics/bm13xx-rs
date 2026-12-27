//! Finding out what is on the chain, and chips that are defined outside the crate.
mod common;
use bm13xx::chips;
use bm13xx::spec::*;
use bm13xx::*;
use bm13xx_sim::{Chain, Model, ReplyFault};
use common::*;

/// Run a detector on a simulated chain.
fn detect(
    list: &'static [&'static dyn Chip],
    sim: &mut Chain,
    mut fail_at: Option<usize>,
) -> Detected {
    let mut detector = Detector::new(list, 115_200, ResetTiming::default());
    let mut now = 1;
    let mut actions = 0;
    loop {
        let mut buf = [0; 32];
        let n = sim.receive(now, &mut buf);
        let mut rest = &buf[..n];
        while !rest.is_empty() {
            let taken = detector.receive(Instant::from_micros(now), rest);
            rest = &rest[taken..];
        }
        let at = Instant::from_micros(now);
        match detector.poll_output(at) {
            Output::Event(found) => {
                assert!(sim.in_reset() || fail_at.is_some());
                return found;
            }
            Output::WaitUntil(until) => {
                now = sim
                    .next_byte_at()
                    .unwrap_or(u64::MAX)
                    .max(now + 1)
                    .min(until.as_micros());
            }
            Output::Idle => panic!("idle without a result"),
            action => {
                if fail_at == Some(actions) {
                    fail_at = Some(usize::MAX);
                    detector.action_failed(at);
                } else {
                    match action {
                        Output::Transmit(bytes) => sim.transmit(now, bytes),
                        Output::SetBaud(baud) => sim.set_baud(baud),
                        Output::SetReset(level) => sim.set_reset(now, level == Level::High),
                        _ => unreachable!(),
                    }
                    detector.action_done(at);
                }
                actions += 1;
            }
        }
    }
}

/// The chip is not known when the program is built: detect it, then run it.
#[test]
fn every_chip_is_detected_and_then_runs() {
    for kit in ALL {
        for count in kit.lengths() {
            let mut sim = Chain::new(kit.model, count as usize);
            let found = detect(chips::ALL, &mut sim, None);
            let Detected::Chain { chip, count: n, .. } = found else {
                panic!("{}: {found:?}", kit.chip.name);
            };
            assert_eq!((chip.spec().name, n), (kit.chip.name, count));
            if count == 5 {
                let mut rig = Rig::new(
                    kit,
                    Config {
                        chip,
                        ..kit.config(count)
                    },
                );
                rig.sim = sim;
                rig.now = 10_000_000;
                rig.bring_up();
                rig.assert_as_wanted();
            }
        }
    }
}

#[test]
fn other_chains() {
    let detect = |models: &[Model], fail| detect(chips::ALL, &mut Chain::mixed(models), fail);
    assert!(matches!(detect(&[], None), Detected::Nothing));
    assert!(matches!(
        detect(&[Model::Bm1370, Model::Bm1370, Model::Bm1368], None),
        Detected::Mixed(0x1370, 0x1368)
    ));
    for action in 0..6 {
        assert!(matches!(
            detect(&[Model::Bm1370], Some(action)),
            Detected::Failed
        ));
    }
    let mut sim = Chain::new(Model::Bm1397, 2);
    static OTHERS: &[&dyn Chip] = &[&chips::BM1370];
    assert!(matches!(
        run_detector(OTHERS, &mut sim),
        Detected::Unknown(0x1397)
    ));
}

/// One lost or damaged reply does not make another chain of it.
#[test]
fn a_bad_reply_does_not_change_what_is_detected() {
    use ReplyFault::*;
    for kit in ALL {
        // 0x25 is the polynomial of the checksum: it does not notice.
        for fault in [Lose, LoseByte(3), Damage(4, 1), Damage(3, 0x25)] {
            for chips in [1, 4] {
                for skip in 0..chips {
                    let mut sim = Chain::new(kit.model, chips as usize);
                    sim.fault_reply(skip, fault);
                    let found = detect(chips::ALL, &mut sim, None);
                    let Detected::Chain { chip, count, .. } = found else {
                        panic!("{}: {fault:?} gives {found:?}", kit.chip.name);
                    };
                    assert_eq!((chip.spec().name, count), (kit.chip.name, chips as u16));
                }
            }
        }
    }
}

fn run_detector(list: &'static [&'static dyn Chip], sim: &mut Chain) -> Detected {
    detect(list, sim, None)
}

/// A chain of another chip than the engine was built for is not brought up.
#[test]
fn the_wrong_chip_is_refused() {
    let mut rig = BM1370.rig(2);
    rig.sim = Chain::new(Model::Bm1368, 2);
    rig.engine.bring_up().unwrap();
    let error = rig.until(|e| match e {
        Event::BringUpFailed(error) => Some(*error),
        _ => None,
    });
    assert_eq!(error, BringUpError::WrongChip(0x1368));
    rig.run_ms(1);
    assert!(rig.sim.in_reset());
}

#[test]
fn missing_chips() {
    for kit in ALL {
        let mut rig = kit.rig(6);
        rig.sim = Chain::new(kit.model, 4);
        rig.engine.bring_up().unwrap();
        let error = rig.until(|e| match e {
            Event::BringUpFailed(error) => Some(*error),
            _ => None,
        });
        assert_eq!(
            error,
            BringUpError::ChipCount {
                expected: 6,
                found: 4
            }
        );
        // The board says that is fine.
        let mut config = kit.config(6);
        config.board.count = CountPolicy::AcceptFewer;
        let mut rig = Rig::new(kit, config);
        rig.sim = Chain::new(kit.model, 4);
        rig.bring_up();
        assert_eq!(rig.engine.chip_count(), 4);
        rig.assert_as_wanted();
        // Addresses are those of the full chain.
        let stride = rig.sim.address(1).unwrap();
        assert_eq!(kit.chip.geometry.stride(6), Some(stride as u16));
    }
}

/// A chip this crate does not have, the way another crate would add it: other name, another way to
/// set the nonce offsets, its own idea of who found a nonce. It answers with the ID of a BM1370,
/// which is what the simulation is.
struct Custom;

const RESTART: &[Step] = &[
    to_this(0xa8, Value::Const(0x0007_01f0)),
    to_this(0x18, Value::NonceReporting),
    Step::WriteCore {
        to: Target::This,
        register: 0,
        value: CoreInput::ClockDelay,
        settle_us: 1000,
    },
    Step::WriteCore {
        to: Target::This,
        register: 2,
        value: CoreInput::Const(0xaa),
        settle_us: 1000,
    },
];

const fn to_this(register: u8, value: Value) -> Step {
    Step::Write {
        to: Target::This,
        register,
        value,
        settle_us: 1000,
    }
}

const fn to_all(register: u8, value: Value) -> Step {
    Step::Write {
        to: Target::All,
        register,
        value,
        settle_us: 1000,
    }
}

const fn setting(setting: Setting, register: u8, scope: Scope, compare: u32) -> SettingRule {
    SettingRule {
        setting,
        place: Place::Register(register),
        scope,
        effect: Effect::Running,
        compare,
    }
}

static CUSTOM: ChipSpec = ChipSpec {
    name: "from outside",
    ids: &[0x1370],
    maturity: Maturity::Experimental,
    geometry: Geometry {
        cores: 128,
        small_cores_per_core: 16,
        short_cores: &[],
        address_bits: 8,
        max_stride: 64,
        even_addresses: true,
    },
    pll: PllRules {
        register: 0x08,
        feedback: (160, 239),
        vco: (Hertz::mhz(2000), Hertz::mhz(3200)),
        post: PostDivider::MinusOne,
        max_step: Hertz::mhz(5),
        settle: SettleTable {
            down_us: 100_000,
            up_us: 100_000,
            high: Hertz::mhz(550),
            up_high_us: 500_000,
        },
    },
    uart: UartClock::FastUartCrystal { base: 0x0130_0000 },
    rolling: Some(RollingRules {
        register: 0xa4,
        enable: 0x9000_0000,
        mask: 0x1fff_e000,
    }),
    jobs: JobRules {
        format: JobFormat::Header { length: 0x36 },
        slots: 8,
        shift: 3,
        low_bits: 4,
    },
    nonce: NonceLayout::Undetermined,
    sweep: SweepRules::HashCounting {
        slice: Slice::EqualShare,
        core_slots: 128,
        percent: 80,
        trim: 100,
        subtract: 800,
        min: 2800,
        overrun: 134,
    },
    soft_reset: Some(0xa8),
    report_gate: Some(ReportGate {
        open: 0xf000_c100,
        closed: 0x0000_c100,
    }),
    settings: &[
        setting(Setting::HashFrequency, 0x08, Scope::Chip, 0x7fff_ffff),
        setting(Setting::NonceReporting, 0x18, Scope::Chip, 0xf000_0000),
        setting(Setting::TicketMask, 0x14, Scope::Chain, u32::MAX),
        setting(Setting::VersionMask, 0xa4, Scope::Chain, 0xffff),
        setting(Setting::HashCountingNumber, 0x10, Scope::Chain, u32::MAX),
        SettingRule {
            setting: Setting::ClockDelay,
            place: Place::Core(0),
            scope: Scope::Chip,
            effect: Effect::CoreRestart,
            compare: 0xff,
        },
    ],
    bring_up: &[
        Step::CountChips,
        Step::ChainInactive { settle_us: 1000 },
        Step::AssignAddresses { settle_us: 1000 },
        to_all(0x14, Value::TicketMask),
        Step::ChangeBaud { settle_us: 1000 },
        Step::PerChip(RESTART),
        Step::Ramp,
        Step::Custom {
            to: Target::Each,
            id: 7,
            settle_us: 500,
        },
        to_all(0x10, Value::HashCountingNumber),
        to_all(0xa4, Value::VersionRolling),
    ],
    core_restart: RESTART,
    telemetry: Telemetry::NONE,
}
.checked();

impl Chip for Custom {
    fn spec(&self) -> &'static ChipSpec {
        &CUSTOM
    }

    /// Equal shares, but in reverse: the chip next to the host gets the last one.
    fn custom_step(&self, id: u8, cx: &StepCx) -> Option<RegisterWrite> {
        assert_eq!(id, 7);
        let place = (cx.chips - 1 - cx.chip?) as u32;
        Some(RegisterWrite {
            register: 0x0c,
            value: 1 << 31 | (place * 0x1_0000).div_ceil(cx.chips as u32),
        })
    }

    fn decode_nonce(&self, nonce: u32, cx: &ChainCx) -> NonceOrigin {
        let mut origin = NonceLayout::EqualShare.decode(nonce, 128, cx);
        origin.chip = origin.chip.map(|chip| cx.chips - 1 - chip);
        origin
    }
}

#[test]
fn a_chip_from_another_crate() {
    static LIST: &[&dyn Chip] = &[&Custom, &chips::BM1370];
    let mut sim = Chain::new(Model::Bm1370, 4);
    let Detected::Chain { chip, .. } = detect(LIST, &mut sim, None) else {
        panic!("not detected");
    };
    assert_eq!(chip.spec().name, "from outside");
    let mut config = Config {
        chip,
        ..BM1370.config(4)
    };
    config.board.baud = 1_562_500;
    let mut rig = Rig::new(&BM1370, config);
    rig.bring_up();
    rig.engine.set_default(mhz(120.0)).unwrap();
    rig.engine.set_override(ChipIndex(2), mhz(90.0)).unwrap();
    rig.apply();
    rig.assert_as_wanted();
    rig.engine.send_job(&job(0)).unwrap();
    rig.run_ms(10);
    for i in 0..4 {
        rig.sim.mine(i, 1);
        let chip = rig.until(|e| match e {
            Event::Nonce(nonce) => Some(nonce.chip),
            _ => None,
        });
        assert_eq!(chip, Some(ChipIndex(i as u16)));
    }
    assert_eq!(rig.verify(), 0);
}
