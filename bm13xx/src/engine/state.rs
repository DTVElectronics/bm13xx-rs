//! What is wanted from each chip, and what is known about it.

use crate::registers::{CoreControl, address};
use crate::spec::{ChipSpec, Place, RollingRules, Setting, SettingRule};
use crate::units::Hertz;

/// The value of a setting.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum SettingValue {
    /// Clock of the cores.
    HashFrequency(Hertz),
    /// Whether the cores report nonces.
    NonceReporting(bool),
    /// Clock delay of the cores.
    ClockDelay(u8),
    /// Drive strength of the chip's outputs, as register 0x58 takes it.
    IoDrive(u32),
    /// Difficulty from which on a nonce is reported. Rounded down to a power of two.
    TicketDifficulty(u32),
    /// Version bits to roll.
    VersionMask(u32),
    /// Hash counting number.
    HashCountingNumber(u32),
    /// A chip reported a register value that stands for none of the above.
    Raw(u32),
}

/// What is known about a setting of a chip.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Known {
    /// It could be anything: never written since the reset, or a write may have been lost.
    Unknown,
    /// Written without an error.
    Assumed(SettingValue),
    /// Reported by the chip.
    Verified(SettingValue),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub(crate) enum State {
    Unknown = 0,
    Assumed = 1,
    Verified = 2,
}

/// Does not answer; left out.
pub(crate) const SILENT: u8 = 1 << 0;
/// Has had its frequency step of this round.
pub(crate) const MOVED: u8 = 1 << 1;
/// Answered the link check.
pub(crate) const ANSWERED: u8 = 1 << 2;
/// The caller has not been told yet that it is silent.
pub(crate) const REPORT_SILENT: u8 = 1 << 3;
/// Known: reports nonces.
pub(crate) const REPORTING: u8 = 1 << 4;
const WANT_REPORTING_SET: u8 = 1 << 5;
const WANT_REPORTING_ON: u8 = 1 << 6;
const WANT_DELAY_SET: u8 = 1 << 7;

/// One chip, in 24 bytes.
#[derive(Debug, Clone, Copy)]
pub(crate) struct ChipState {
    /// Known PLL code.
    pub pll: u32,
    /// Known drive strength.
    pub io_drive: u32,
    /// Wanted PLL code, 0 for the chain's default.
    pub want_pll: u32,
    /// Wanted drive strength, 0 for the board's.
    pub want_io_drive: u32,
    /// Two bits per setting.
    states: u16,
    /// Known clock delay.
    pub clock_delay: u8,
    want_clock_delay: u8,
    pub flags: u8,
}

impl ChipState {
    pub const NEW: Self = Self {
        pll: 0,
        io_drive: 0,
        want_pll: 0,
        want_io_drive: 0,
        states: 0,
        clock_delay: 0,
        want_clock_delay: 0,
        flags: 0,
    };

    pub fn state(&self, setting: Setting) -> State {
        match (self.states >> (2 * setting as u16)) & 3 {
            0 => State::Unknown,
            1 => State::Assumed,
            _ => State::Verified,
        }
    }

    pub fn set_state(&mut self, setting: Setting, state: State) {
        let shift = 2 * setting as u16;
        self.states = (self.states & !(3 << shift)) | ((state as u16) << shift);
    }

    /// Forget everything known, keep what is wanted.
    pub fn forget(&mut self) {
        self.states = 0;
        self.flags &= WANT_REPORTING_SET | WANT_REPORTING_ON | WANT_DELAY_SET;
    }

    pub const fn is(&self, flag: u8) -> bool {
        self.flags & flag != 0
    }

    pub fn set(&mut self, flag: u8, on: bool) {
        if on {
            self.flags |= flag;
        } else {
            self.flags &= !flag;
        }
    }

    pub fn want_reporting(&self) -> Option<bool> {
        self.is(WANT_REPORTING_SET)
            .then_some(self.is(WANT_REPORTING_ON))
    }

    pub fn set_want_reporting(&mut self, want: Option<bool>) {
        self.set(WANT_REPORTING_SET, want.is_some());
        self.set(WANT_REPORTING_ON, want == Some(true));
    }

    pub fn want_clock_delay(&self) -> Option<u8> {
        self.is(WANT_DELAY_SET).then_some(self.want_clock_delay)
    }

    pub fn set_want_clock_delay(&mut self, want: Option<u8>) {
        self.set(WANT_DELAY_SET, want.is_some());
        self.want_clock_delay = want.unwrap_or(0);
    }
}

/// Settings all chips share, as register values, and the few chips that hold something else.
#[derive(Debug, Clone, Copy)]
pub(crate) struct ChainValues {
    pub ticket_mask: u32,
    pub version_rolling: u32,
    pub hash_counting: u32,
    /// Chips that reported another value than the chain's. If there is no room, the value counts as
    /// unknown.
    odd: [Option<(u8, Setting, u32)>; 4],
}

impl ChainValues {
    pub const NEW: Self = Self {
        ticket_mask: 0,
        version_rolling: 0,
        hash_counting: 0,
        odd: [None; 4],
    };

    fn slot(&mut self, setting: Setting) -> Option<&mut u32> {
        match setting {
            Setting::TicketMask => Some(&mut self.ticket_mask),
            Setting::VersionMask => Some(&mut self.version_rolling),
            Setting::HashCountingNumber => Some(&mut self.hash_counting),
            Setting::HashFrequency
            | Setting::NonceReporting
            | Setting::ClockDelay
            | Setting::IoDrive => None,
        }
    }

    pub fn get(&self, chip: usize, setting: Setting) -> u32 {
        let odd = self
            .odd
            .iter()
            .flatten()
            .find(|o| (o.0 as usize, o.1) == (chip, setting));
        match (odd, setting) {
            (Some(odd), _) => odd.2,
            (None, Setting::TicketMask) => self.ticket_mask,
            (None, Setting::VersionMask) => self.version_rolling,
            (None, _) => self.hash_counting,
        }
    }

    pub fn set_all(&mut self, setting: Setting, value: u32) {
        for odd in &mut self.odd {
            if odd.is_some_and(|o| o.1 == setting) {
                *odd = None;
            }
        }
        if let Some(slot) = self.slot(setting) {
            *slot = value;
        }
    }

    /// Whether the value could be recorded.
    pub fn set_one(&mut self, chip: usize, setting: Setting, value: u32) -> bool {
        for odd in &mut self.odd {
            if odd.is_some_and(|o| (o.0 as usize, o.1) == (chip, setting)) {
                *odd = None;
            }
        }
        if self.slot(setting).is_some_and(|common| *common == value) {
            return true;
        }
        match self.odd.iter_mut().find(|odd| odd.is_none()) {
            Some(free) => {
                *free = Some((chip as u8, setting, value));
                true
            }
            None => false,
        }
    }
}

impl ChipSpec {
    /// Which setting a register write touches, and the value it gives it. `None` as the value if
    /// the write reaches only a part of the chip.
    pub(crate) fn touched(
        &self,
        register: u8,
        value: u32,
    ) -> Option<(&'static SettingRule, Option<u32>)> {
        self.settings.iter().find_map(|rule| match rule.place {
            Place::Register(place) => (place == register).then_some((rule, Some(value))),
            Place::Core(place) => {
                let core = CoreControl::from_bits(value);
                let hit =
                    register == address::CORE_CONTROL && core.write() && core.register() == place;
                hit.then_some((rule, core.all_cores().then_some(core.value() as u32)))
            }
        })
    }

    /// What a register value means.
    pub(crate) fn value_of(&self, setting: Setting, raw: u32, crystal: Hertz) -> SettingValue {
        let known = match setting {
            Setting::HashFrequency => self
                .pll
                .frequency(raw, crystal)
                .map(SettingValue::HashFrequency),
            Setting::NonceReporting => self.report_gate.and_then(|gate| {
                let compare = self.rule(setting)?.compare;
                if raw & compare == gate.open & compare {
                    Some(SettingValue::NonceReporting(true))
                } else if raw & compare == gate.closed & compare {
                    Some(SettingValue::NonceReporting(false))
                } else {
                    None
                }
            }),
            Setting::ClockDelay => Some(SettingValue::ClockDelay(raw as u8)),
            Setting::IoDrive => Some(SettingValue::IoDrive(raw)),
            Setting::TicketMask => {
                crate::registers::ticket_difficulty(raw).map(SettingValue::TicketDifficulty)
            }
            Setting::VersionMask => Some(SettingValue::VersionMask(RollingRules::decode(raw))),
            Setting::HashCountingNumber => Some(SettingValue::HashCountingNumber(raw)),
        };
        known.unwrap_or(SettingValue::Raw(raw))
    }
}
