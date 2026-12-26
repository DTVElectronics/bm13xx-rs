//! What the driver knows of the settings of each chip.

use bm13xx_asic::register::{
    HashCountingNumber, MidstateCalc, PLL0Divider, PLL0Parameter, TicketMask,
};
use heapless::Vec;

/// ## What is known of a setting of a chip
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Known {
    /// Never written since the reset, being written, or the write failed or was given up.
    #[default]
    Unknown,
    /// This value was written, and not read back since.
    Assumed(u32),
    /// This value was written, and the chip returned it.
    Verified(u32),
}

/// ## A setting of a chip that the driver follows
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Setting {
    /// The hash frequency (`PLL0Parameter`).
    HashPll,
    /// The output dividers of the hash frequency (`PLL0Divider`).
    HashPllDivider,
    /// How long the cores work on their share of the nonces (`HashCountingNumber`).
    HashCounting,
    /// The difficulty of the nonces returned (`TicketMask`).
    TicketMask,
    /// The version bits the chip rolls (`MidstateCalc`).
    VersionMask,
}

impl Setting {
    pub const ALL: [Self; 5] = [
        Self::HashPll,
        Self::HashPllDivider,
        Self::HashCounting,
        Self::TicketMask,
        Self::VersionMask,
    ];

    /// The register that holds the setting.
    pub const fn reg_addr(self) -> u8 {
        match self {
            Self::HashPll => PLL0Parameter::ADDR,
            Self::HashPllDivider => PLL0Divider::ADDR,
            Self::HashCounting => HashCountingNumber::ADDR,
            Self::TicketMask => TicketMask::ADDR,
            Self::VersionMask => MidstateCalc::ADDR,
        }
    }

    /// The bits a chip returns as they were written.
    const fn kept_bits(self) -> u32 {
        match self {
            // LOCKED, which the chip sets
            Self::HashPll => !(1 << 31),
            // bit 28, which some chips do not store
            Self::VersionMask => !(1 << 28),
            Self::HashPllDivider | Self::HashCounting | Self::TicketMask => u32::MAX,
        }
    }

    /// Whether `read` is what a chip returns once `written` was written.
    pub(crate) const fn is_kept(self, written: u32, read: u32) -> bool {
        (written ^ read) & self.kept_bits() == 0
    }

    const fn shift(self) -> u32 {
        2 * self as u32
    }
}

/// State of a setting, on two bits.
const NOT_WRITTEN: u16 = 0;
const ASSUMED: u16 = 1;
const VERIFIED: u16 = 2;
/// Being written, or left so by a broken write, or not what the chip returned.
const LOST: u16 = 3;

fn state_of(states: u16, setting: Setting) -> u16 {
    (states >> setting.shift()) & 3
}

/// The settings of the chips of a chain. All the chips get the same ones but for their frequency:
/// each value is kept once, that of `PLL0Parameter` for each chip.
#[derive(Debug, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub(crate) struct Settings<const N: usize> {
    values: [u32; Setting::ALL.len()],
    plls: Vec<u32, N>,
    /// Two bits for each setting of each chip.
    states: Vec<u16, N>,
}

/// A write of a setting to one chip, or to all.
#[derive(Clone, Copy)]
pub(crate) struct SettingWrite {
    setting: Setting,
    chip_addr: Option<u8>,
    value: u32,
}

impl SettingWrite {
    /// The setting `cmd` writes.
    pub(crate) fn of(cmd: &[u8]) -> Option<Self> {
        let &[0x55, 0xAA, header @ (0x41 | 0x51), _, chip_addr, reg_addr, a, b, c, d, _] = cmd
        else {
            return None;
        };
        let setting = Setting::ALL
            .into_iter()
            .find(|setting| setting.reg_addr() == reg_addr)?;
        Some(Self {
            setting,
            chip_addr: (header == 0x41).then_some(chip_addr),
            value: u32::from_be_bytes([a, b, c, d]),
        })
    }
}

impl<const N: usize> Settings<N> {
    /// The settings of `asic_cnt` chips, all unknown.
    pub(crate) fn new(asic_cnt: usize) -> Self {
        Self {
            values: [0; Setting::ALL.len()],
            plls: (0..asic_cnt).map(|_| 0).collect(),
            states: (0..asic_cnt).map(|_| NOT_WRITTEN).collect(),
        }
    }

    pub(crate) fn get(&self, asic_index: usize, setting: Setting) -> Known {
        let (Some(states), Some(&pll)) = (self.states.get(asic_index), self.plls.get(asic_index))
        else {
            return Known::Unknown;
        };
        let value = match setting {
            Setting::HashPll => pll,
            _ => self.values[setting as usize],
        };
        match state_of(*states, setting) {
            ASSUMED => Known::Assumed(value),
            VERIFIED => Known::Verified(value),
            _ => Known::Unknown,
        }
    }

    fn set_state(&mut self, asic_index: usize, setting: Setting, state: u16) {
        if let Some(states) = self.states.get_mut(asic_index) {
            *states = *states & !(3 << setting.shift()) | state << setting.shift();
        }
    }

    /// Whether a setting that was written is no longer known.
    pub(crate) fn is_lost(&self, asic_index: usize, setting: Setting) -> bool {
        self.states
            .get(asic_index)
            .is_some_and(|&states| state_of(states, setting) == LOST)
    }

    /// A chip was read: it returned the value written, or another one.
    pub(crate) fn read_back(&mut self, asic_index: usize, setting: Setting, kept: bool) {
        self.set_state(asic_index, setting, if kept { VERIFIED } else { LOST });
    }

    fn written_chips(
        &self,
        write: SettingWrite,
        asic_addr_interval: usize,
    ) -> impl Iterator<Item = usize> {
        (0..self.states.len()).filter(move |&i| {
            write
                .chip_addr
                .is_none_or(|addr| usize::from(addr) == i * asic_addr_interval)
        })
    }

    /// The write of a setting starts.
    pub(crate) fn write_starts(&mut self, write: SettingWrite, asic_addr_interval: usize) {
        for i in self.written_chips(write, asic_addr_interval) {
            self.set_state(i, write.setting, LOST);
        }
    }

    /// The write of a setting is over.
    pub(crate) fn write_ends(&mut self, write: SettingWrite, asic_addr_interval: usize) {
        let SettingWrite { setting, value, .. } = write;
        let shared = &mut self.values[setting as usize];
        if setting != Setting::HashPll && *shared != value {
            let known = |&states: &u16| matches!(state_of(states, setting), ASSUMED | VERIFIED);
            if self.states.iter().any(known) {
                // other chips keep another value
                return;
            }
            *shared = value;
        }
        for i in self.written_chips(write, asic_addr_interval) {
            if setting == Setting::HashPll {
                self.plls[i] = value;
            }
            self.set_state(i, setting, ASSUMED);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use bm13xx_protocol::command::{Command, Destination};

    fn write(settings: &mut Settings<4>, setting: Setting, value: u32, dest: Destination) {
        let cmd = Command::write_reg(setting.reg_addr(), value, dest);
        let write = SettingWrite::of(&cmd).unwrap();
        settings.write_starts(write, 64);
        settings.write_ends(write, 64);
    }

    #[test]
    fn a_write_sets_the_chips_it_goes_to() {
        let mut settings = Settings::<4>::new(3);
        for setting in Setting::ALL {
            assert_eq!(settings.get(1, setting), Known::Unknown);
            write(&mut settings, setting, 5, Destination::All);
            assert_eq!(settings.get(1, setting), Known::Assumed(5));
        }
        settings.read_back(1, Setting::TicketMask, true);
        assert_eq!(settings.get(1, Setting::TicketMask), Known::Verified(5));
        assert_eq!(settings.get(1, Setting::VersionMask), Known::Assumed(5));
        write(&mut settings, Setting::HashPll, 6, Destination::Chip(128));
        assert_eq!(settings.get(2, Setting::HashPll), Known::Assumed(6));
        assert_eq!(settings.get(1, Setting::HashPll), Known::Assumed(5));
        assert_eq!(settings.get(3, Setting::HashPll), Known::Unknown);
    }

    #[test]
    fn a_shared_value_never_stands_for_another() {
        let mut settings = Settings::<4>::new(2);
        write(&mut settings, Setting::TicketMask, 5, Destination::Chip(0));
        assert_eq!(settings.get(0, Setting::TicketMask), Known::Assumed(5));
        assert_eq!(settings.get(1, Setting::TicketMask), Known::Unknown);
        write(&mut settings, Setting::TicketMask, 6, Destination::Chip(64));
        assert_eq!(settings.get(0, Setting::TicketMask), Known::Assumed(5));
        assert_eq!(settings.get(1, Setting::TicketMask), Known::Unknown);
    }

    #[test]
    fn only_register_writes_set_something() {
        let read = Command::read_reg(TicketMask::ADDR, Destination::All);
        assert!(SettingWrite::of(&read).is_none());
        let other = Command::write_reg(0x54, 0, Destination::All);
        assert!(SettingWrite::of(&other).is_none());
        let job = Command::job_header(0, 0, 0, [0; 32], [0; 32], 0);
        assert!(SettingWrite::of(&job).is_none());
    }
}
