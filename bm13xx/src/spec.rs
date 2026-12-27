//! How a chip is described: constant data, plus the [`Chip`] trait for what data cannot say.

use crate::pll::PllRules;
use crate::sweep::SweepRules;
use crate::telemetry::{ProgramStep, Telemetry};
use crate::uart::UartClock;
use crate::units::Hertz;

/// How far a chip's description can be trusted.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Maturity {
    /// Built from captures, other drivers and emulation. Never seen working with this library.
    Experimental,
    /// Run on hardware with this library, with the run recorded in the repository.
    Proven,
}

/// Cores and addresses.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Geometry {
    /// Cores.
    pub cores: u16,
    /// Small cores in a full core. A power of two.
    pub small_cores_per_core: u8,
    /// Cores that have fewer: core number and what it has.
    pub short_cores: &'static [(u16, u8)],
    /// Bits of a chip address.
    pub address_bits: u8,
    /// Largest spacing of chip addresses.
    pub max_stride: u8,
    /// Whether the spacing must be even as soon as there is room for it.
    pub even_addresses: bool,
}

impl Geometry {
    /// Small cores of the whole chip.
    pub const fn small_cores(&self) -> u32 {
        let full = self.small_cores_per_core as u32;
        let mut total = self.cores as u32 * full;
        let mut i = 0;
        while i < self.short_cores.len() {
            total -= full - self.short_cores[i].1 as u32;
            i += 1;
        }
        total
    }

    /// Address spacing for a chain of `chips`. `None` if they do not fit.
    pub const fn stride(&self, chips: u16) -> Option<u16> {
        if chips == 0 {
            return None;
        }
        let mut stride = (1u16 << self.address_bits) / chips;
        if stride > self.max_stride as u16 {
            stride = self.max_stride as u16;
        }
        if self.even_addresses && stride > 1 {
            stride &= !1;
        }
        if stride == 0 { None } else { Some(stride) }
    }
}

/// How a job is sent.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum JobFormat {
    /// The full header. The chip rolls the version.
    Header {
        /// The length byte of the frame.
        length: u8,
    },
    /// One or four midstates.
    Midstates,
}

/// How jobs are numbered.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct JobRules {
    /// What a job looks like.
    pub format: JobFormat,
    /// Jobs a chip can tell apart, at most 32.
    pub slots: u8,
    /// Where the slot sits in the job byte sent to the chip.
    pub shift: u8,
    /// Low bits of the reply's job field that hold the small core, or the midstate.
    pub low_bits: u8,
}

/// Version rolling in the chip.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct RollingRules {
    /// The register.
    pub register: u8,
    /// Bits set besides the mask.
    pub enable: u32,
    /// Version bits the chip can roll.
    pub mask: u32,
}

impl RollingRules {
    /// Register value for a mask.
    pub(crate) const fn encode(&self, mask: u32) -> u32 {
        self.enable | ((mask >> 13) & 0xffff)
    }

    /// Mask of a register value.
    pub(crate) const fn decode(value: u32) -> u32 {
        (value & 0xffff) << 13
    }
}

/// Where a nonce shows which core and which chip found it.
///
/// Bits are those of the nonce as the chip sees it, first byte on the wire on top.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum NonceLayout {
    /// Core in bits 30:23, chip address in bits 21:14.
    AddressLow,
    /// Core in bits 31:25, chip address in bits 24:17.
    AddressHigh,
    /// Core in bits 31:25; chips have equal shares of bits 24:9, set up through their nonce offsets.
    EqualShare,
    /// Nobody has shown how to tell.
    Undetermined,
}

/// Who found a nonce. `None` where the chip does not say.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct NonceOrigin {
    /// Place of the chip in the chain, 0 next to the host.
    pub chip: Option<u16>,
    /// Core.
    pub core: Option<u16>,
    /// How many nonces the core tries before this one, if the chip goes through them once for each
    /// version.
    pub offset: Option<u32>,
}

/// The chain as [`Chip::decode_nonce`] sees it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct ChainCx {
    /// Chips that answered.
    pub chips: u16,
    /// Address spacing.
    pub stride: u16,
}

impl NonceLayout {
    /// Work out who found `nonce` (as the chip sees it).
    pub fn decode(&self, nonce: u32, cores: u16, cx: &ChainCx) -> NonceOrigin {
        let stride = cx.stride.max(1) as u32;
        let (core, chip, start) = match self {
            Self::AddressLow => {
                let address = (nonce >> 14) & 0xff;
                ((nonce >> 23) & 0xff, address / stride, None)
            }
            Self::AddressHigh => {
                let chip = ((nonce >> 17) & 0xff) / stride;
                (nonce >> 25, chip, Some((chip * stride) << 17))
            }
            Self::EqualShare => {
                let chip = (((nonce >> 9) & 0xffff) * cx.chips as u32) >> 16;
                let start = (chip << 16).div_ceil(cx.chips.max(1) as u32);
                (nonce >> 25, chip, Some(start << 9))
            }
            Self::Undetermined => return NonceOrigin::default(),
        };
        NonceOrigin {
            chip: Some(chip as u16).filter(|&chip| chip < cx.chips),
            core: Some(core as u16).filter(|&core| core < cores),
            offset: start.map(|start| (nonce & 0x01ff_ffff) - start),
        }
    }
}

/// Something that can be set on the chain or on one chip.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum Setting {
    /// Clock of the cores.
    HashFrequency = 0,
    /// Whether the cores report nonces.
    NonceReporting = 1,
    /// Clock delay of the cores.
    ClockDelay = 2,
    /// Drive strength of the chip's outputs.
    IoDrive = 3,
    /// Which nonces are worth reporting.
    TicketMask = 4,
    /// Which version bits the chip rolls.
    VersionMask = 5,
    /// How long each version is searched.
    HashCountingNumber = 6,
}

impl Setting {
    /// All settings.
    pub const ALL: [Self; 7] = [
        Self::HashFrequency,
        Self::NonceReporting,
        Self::ClockDelay,
        Self::IoDrive,
        Self::TicketMask,
        Self::VersionMask,
        Self::HashCountingNumber,
    ];
}

/// Where a setting lives.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Place {
    /// A chip register, which can be read back.
    Register(u8),
    /// A register of every core, written through [`crate::registers::CoreControl`]. Not read back.
    Core(u8),
}

/// Whether a setting can differ between chips.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Scope {
    /// Each chip has its own value.
    Chip,
    /// All chips have the same value.
    Chain,
}

/// When a changed setting reaches the chips.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Effect {
    /// While it hashes.
    Running,
    /// When the chip's cores are restarted.
    CoreRestart,
    /// At the next bring-up.
    BringUp,
}

/// One line of a chip's settings table.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct SettingRule {
    /// The setting.
    pub setting: Setting,
    /// Where it lives.
    pub place: Place,
    /// Chain or chip.
    pub scope: Scope,
    /// When it can change.
    pub effect: Effect,
    /// The bits that must read back as written. The others belong to something else, or never read
    /// back.
    pub compare: u32,
}

/// The register that lets the cores report nonces.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct ReportGate {
    /// Value while nonces are reported.
    pub open: u32,
    /// Value while they are not.
    pub closed: u32,
}

/// Which chips a step writes to.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Target {
    /// All chips at once.
    All,
    /// The chip next to the host.
    First,
    /// Every chip, one after the other.
    Each,
    /// Every chip for which the value is not the one all chips would get, farthest chip first.
    /// Follows a write to [`Target::All`].
    Exceptions,
    /// The first and the last chip of each voltage domain, farthest domain first.
    DomainEdges,
    /// The chip being worked on, in [`Step::PerChip`] and in a core restart.
    This,
}

/// What a step writes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Value {
    /// Always the same.
    Const(u32),
    /// The board's analog multiplexer setting.
    AnalogMux,
    /// Drive strength, which can differ for the last chip of a voltage domain.
    IoDrive,
    /// Relay with the gap that belongs to the domain; nothing is written if the board has no relays.
    UartRelay,
    /// Ticket mask.
    TicketMask,
    /// Nonce reporting on or off.
    NonceReporting,
    /// Hash counting number for the fastest chip.
    HashCountingNumber,
    /// Version rolling with the wanted mask.
    VersionRolling,
    /// Start of the chip's share of the nonces.
    NonceOffset,
}

/// What a step writes to a register of every core.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum CoreInput {
    /// Always the same.
    Const(u8),
    /// The wanted clock delay.
    ClockDelay,
}

/// One step of a bring-up or a core restart. Waits are in microseconds.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Step {
    /// Ask all chips for their ID and count the answers.
    CountChips,
    /// Stop chips from passing commands on until they have an address.
    ChainInactive {
        /// Wait.
        settle_us: u32,
    },
    /// Give every chip its address.
    AssignAddresses {
        /// Wait after each.
        settle_us: u32,
    },
    /// Ask all chips for their ID and fail unless there is an answer from every address, as often as
    /// it takes to rule out a lost one.
    ///
    /// Nothing else notices a lost address or a lost change of the baud rate in a list that sets the
    /// frequency with [`PresetFrequency`](Self::PresetFrequency): then the ramp has nothing to ask.
    /// Belongs after [`AssignAddresses`](Self::AssignAddresses), best after
    /// [`ChangeBaud`](Self::ChangeBaud).
    CheckAddresses,
    /// Write a register.
    Write {
        /// To whom.
        to: Target,
        /// The register.
        register: u8,
        /// What.
        value: Value,
        /// Wait after each write.
        settle_us: u32,
    },
    /// Write a register of every core.
    WriteCore {
        /// To whom.
        to: Target,
        /// The core register.
        register: u8,
        /// What.
        value: CoreInput,
        /// Wait after each write.
        settle_us: u32,
    },
    /// Change the chips to the board's baud rate, then the host.
    ChangeBaud {
        /// Wait between the two, and after.
        settle_us: u32,
    },
    /// Set the start frequency at once, whatever the chip runs at after its reset.
    PresetFrequency,
    /// Move every chip to its wanted frequency, step by step, starting from what it reports.
    Ramp,
    /// Only wait.
    Wait {
        /// How long.
        settle_us: u32,
    },
    /// Whatever [`Chip::custom_step`] says.
    Custom {
        /// To whom.
        to: Target,
        /// Passed to the hook.
        id: u8,
        /// Wait after each write.
        settle_us: u32,
    },
    /// Run these steps on each chip in turn. They address [`Target::This`] and cannot nest.
    PerChip(#[cfg_attr(feature = "defmt", defmt(Debug2Format))] &'static [Step]),
}

/// A register and what to write to it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct RegisterWrite {
    /// The register.
    pub register: u8,
    /// The value.
    pub value: u32,
}

/// What [`Chip::custom_step`] can base its answer on.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct StepCx {
    /// Chips that answered.
    pub chips: u16,
    /// Address spacing.
    pub stride: u16,
    /// The chip written to, `None` for all.
    pub chip: Option<u16>,
    /// The board's crystal.
    pub crystal: Hertz,
    /// The board's baud rate.
    pub baud: u32,
}

/// Everything the engine needs to know about a chip.
#[derive(Debug)]
pub struct ChipSpec {
    /// Name.
    pub name: &'static str,
    /// Values of the top half of register 0x00.
    pub ids: &'static [u16],
    /// How far to trust all this.
    pub maturity: Maturity,
    /// Cores and addresses.
    pub geometry: Geometry,
    /// Core clock.
    pub pll: PllRules,
    /// Baud rate clock.
    pub uart: UartClock,
    /// Version rolling, if the chip can.
    pub rolling: Option<RollingRules>,
    /// Jobs.
    pub jobs: JobRules,
    /// Where a nonce comes from.
    pub nonce: NonceLayout,
    /// How long a job lasts.
    pub sweep: SweepRules,
    /// Register that resets cores. Whatever is written to it, the registers inside the cores are
    /// unknown afterwards.
    pub soft_reset: Option<u8>,
    /// How nonce reporting is switched, if it can be.
    pub report_gate: Option<ReportGate>,
    /// What can be set, and how.
    pub settings: &'static [SettingRule],
    /// From reset to hashing.
    pub bring_up: &'static [Step],
    /// Restart the cores of one chip that runs at the start frequency.
    pub core_restart: &'static [Step],
    /// What can be measured.
    pub telemetry: Telemetry,
}

impl ChipSpec {
    /// Check that the parts fit together. In a `const`, a mistake is a compile error.
    ///
    /// # Panics
    /// If they do not.
    #[must_use]
    pub const fn checked(self) -> Self {
        let g = &self.geometry;
        assert!(!self.ids.is_empty(), "a chip needs an ID");
        assert!(
            g.cores > 0 && g.small_cores_per_core.is_power_of_two(),
            "cores"
        );
        assert!(g.address_bits >= 1 && g.address_bits <= 8, "address bits");
        assert!(
            g.max_stride > 0 && (g.max_stride as u16) < (1 << g.address_bits),
            "stride against address bits"
        );
        assert!(
            !g.even_addresses || g.max_stride >= 2,
            "even addresses need a stride of 2"
        );
        assert!(
            self.pll.feedback.0 < self.pll.feedback.1,
            "feedback divider limits"
        );
        assert!(
            self.pll.feedback.1 <= 0xfff,
            "the feedback divider has 12 bits"
        );
        assert!(self.pll.vco.0.0 < self.pll.vco.1.0, "oscillator limits");
        assert!(self.pll.max_step.0 > 0, "frequency step");
        if let Some(rolling) = &self.rolling {
            assert!(
                rolling.mask != 0 && rolling.mask & !0x1fff_e000 == 0,
                "version bits the register has room for"
            );
        }
        let jobs = &self.jobs;
        assert!(
            jobs.slots.is_power_of_two() && jobs.slots <= 32,
            "job slots"
        );
        assert!(
            ((jobs.slots as u32 - 1) << jobs.shift) <= 0xff,
            "job slots against shift"
        );
        assert!(
            matches!(jobs.format, JobFormat::Header { .. }) == self.rolling.is_some(),
            "a full header goes with version rolling"
        );
        let mut i = 0;
        while i < self.settings.len() {
            let rule = &self.settings[i];
            assert!(rule.compare != 0, "a setting needs bits to compare");
            let mut j = 0;
            while j < i {
                assert!(
                    self.settings[j].setting as u8 != rule.setting as u8,
                    "a setting is listed twice"
                );
                j += 1;
            }
            if matches!(rule.setting, Setting::NonceReporting) {
                assert!(self.report_gate.is_some(), "nonce reporting needs a gate");
            }
            i += 1;
        }
        assert!(
            count_steps(self.bring_up) == 1 && count_steps(self.core_restart) == 0,
            "bring-up counts the chips exactly once"
        );
        assert!(
            steps_nest_once(self.bring_up) && steps_nest_once(self.core_restart),
            "nesting"
        );
        let mut i = 0;
        while i < self.telemetry.programs.len() {
            assert!(
                samples_fit(self.telemetry.programs[i].steps),
                "a sample has 1 to 32 bits"
            );
            i += 1;
        }
        assert!(
            chain_steps_fit(self.bring_up, self.core_restart),
            "addresses are checked after they are given, and during bring-up only"
        );
        self
    }

    /// The rule for a setting, if the chip has it.
    pub fn rule(&self, setting: Setting) -> Option<&'static SettingRule> {
        self.settings.iter().find(|rule| rule.setting == setting)
    }
}

const fn count_steps(steps: &[Step]) -> usize {
    let (mut n, mut i) = (0, 0);
    while i < steps.len() {
        if matches!(steps[i], Step::CountChips) {
            n += 1;
        }
        i += 1;
    }
    n
}

const fn steps_nest_once(steps: &[Step]) -> bool {
    let mut i = 0;
    while i < steps.len() {
        if let Step::PerChip(inner) = steps[i] {
            let mut j = 0;
            while j < inner.len() {
                let ok = match inner[j] {
                    Step::Write { to, .. }
                    | Step::WriteCore { to, .. }
                    | Step::Custom { to, .. } => matches!(to, Target::This),
                    Step::Wait { .. } => true,
                    _ => false,
                };
                if !ok {
                    return false;
                }
                j += 1;
            }
        }
        i += 1;
    }
    true
}

const fn samples_fit(steps: &[ProgramStep]) -> bool {
    let mut i = 0;
    while i < steps.len() {
        let ok = match steps[i] {
            ProgramStep::Sample { shift, bits, .. } => {
                bits > 0 && shift < 32 && shift as u32 + bits as u32 <= 32
            }
            ProgramStep::Repeat { steps, .. } => samples_fit(steps),
            ProgramStep::Write { .. } => true,
        };
        if !ok {
            return false;
        }
        i += 1;
    }
    true
}

/// Whether steps that only make sense for the whole chain are where they can work.
const fn chain_steps_fit(bring_up: &[Step], core_restart: &[Step]) -> bool {
    let (mut addressed, mut i) = (false, 0);
    while i < bring_up.len() {
        match bring_up[i] {
            Step::AssignAddresses { .. } => addressed = true,
            Step::CheckAddresses if !addressed => return false,
            _ => {}
        }
        i += 1;
    }
    i = 0;
    while i < core_restart.len() {
        if matches!(core_restart[i], Step::CheckAddresses) {
            return false;
        }
        i += 1;
    }
    true
}

/// A chip model. Most are nothing but a [`ChipSpec`].
///
/// Implementations hold no state: everything that changes lives in the engine.
pub trait Chip: Sync {
    /// The description.
    fn spec(&self) -> &'static ChipSpec;

    /// The write behind a [`Step::Custom`]. `None` skips the step.
    fn custom_step(&self, _id: u8, _cx: &StepCx) -> Option<RegisterWrite> {
        None
    }

    /// Who found `nonce` (as the chip sees it, first byte on the wire on top).
    fn decode_nonce(&self, nonce: u32, cx: &ChainCx) -> NonceOrigin {
        let spec = self.spec();
        spec.nonce.decode(nonce, spec.geometry.cores, cx)
    }
}

/// A [`ChipSpec`] is a chip by itself.
impl Chip for &'static ChipSpec {
    fn spec(&self) -> &'static ChipSpec {
        self
    }
}
