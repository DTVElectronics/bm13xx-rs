//! What sets the chips apart. Facts only, and none shared with `bm13xx`: where the two disagree, a
//! test fails and somebody has to look it up.

/// Which chip to simulate.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Model {
    /// BM1362.
    Bm1362,
    /// BM1366.
    Bm1366,
    /// BM1368.
    Bm1368,
    /// BM1370.
    Bm1370,
    /// BM1372.
    Bm1372,
    /// BM1373: a BM1372 with another ID.
    Bm1373,
    /// BM1397.
    Bm1397,
}

/// How a chip's nonces show where they come from.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Search {
    /// Core in 30:23, address in 21:14.
    AddressAt14,
    /// Core in 31:25, search starts at the address in 24:17.
    AddressAt17,
    /// Core in 31:25, search starts at the nonce offset register in 24:9.
    Offset,
    /// Nobody knows: anywhere.
    Anywhere,
}

/// How the die temperature is measured.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Thermometer {
    None,
    /// Control and result register.
    Sensor(u8, u8),
    Adc,
}

pub(crate) struct Traits {
    pub id: u16,
    pub cores: u16,
    pub small_per_core: u8,
    pub small_total: u32,
    pub address_bits: u8,
    pub search: Search,
    /// The version is rolled in the chip, and jobs are full headers.
    pub rolls: bool,
    pub thermometer: Thermometer,
    /// Millivolts of the ADC's range, if supplies can be measured.
    pub adc_range: Option<f64>,
    /// Counters of the hash domains.
    pub domains: &'static [u8],
    pub has_hash_counter: bool,
    /// Bits of register 0x18 without which cores do not answer.
    pub core_gate: u32,
    /// Bits of register 0x18 that let nonces out.
    pub nonce_gate: u32,
    /// Registers after a reset.
    pub reset: &'static [(u8, u32)],
    /// Core registers after a reset.
    pub core_reset: &'static [(u8, u16)],
}

/// After a reset on every chip of the newer kind.
const CORE_RESET: &[(u8, u16)] = &[(0, 0x52), (2, 0x55), (4, 0x0808), (8, 0x08), (11, 0)];

impl Model {
    /// Every model.
    pub const ALL: [Self; 7] = [
        Self::Bm1362,
        Self::Bm1366,
        Self::Bm1368,
        Self::Bm1370,
        Self::Bm1372,
        Self::Bm1373,
        Self::Bm1397,
    ];

    pub(crate) const fn traits(self) -> &'static Traits {
        match self {
            Self::Bm1362 => &BM1362,
            Self::Bm1366 => &BM1366,
            Self::Bm1368 => &BM1368,
            Self::Bm1370 => &BM1370,
            Self::Bm1372 => &BM1372,
            Self::Bm1373 => &BM1373,
            Self::Bm1397 => &BM1397,
        }
    }

    /// Core clock for the present register values, in hertz, with a crystal of `crystal` hertz.
    pub(crate) fn core_clock(self, crystal: f64, read: impl Fn(u8) -> u32) -> f64 {
        let code = read(0x08);
        if code & (1 << 30) == 0 {
            return 0.0;
        }
        let field = |shift: u32, mask: u32| ((code >> shift) & mask) as f64;
        let plus = if self == Self::Bm1397 { 0.0 } else { 1.0 };
        let divider = field(8, 0x3f) * (field(4, 7) + plus) * (field(0, 7) + plus);
        if divider == 0.0 {
            return 0.0;
        }
        // The BM1397 has another divider behind the PLL.
        let behind = if self == Self::Bm1397 {
            (read(0x70) & 0x0f) as f64 + 1.0
        } else {
            1.0
        };
        crystal * field(16, 0xfff) / divider / behind
    }

    /// Baud rate for the present register values.
    pub(crate) fn baud(self, crystal: f64, read: impl Fn(u8) -> u32) -> f64 {
        let pll = |code: u32| {
            if code & (1 << 30) == 0 {
                0.0
            } else {
                crystal * ((code >> 16) & 0xfff) as f64 / ((code >> 8) & 0x3f).max(1) as f64
            }
        };
        let uart = read(0x28);
        if self == Self::Bm1397 {
            let misc = read(0x18);
            let divider = ((misc >> 8) & 0x1f) + (((misc >> 24) & 0xf) << 5);
            let clock = if misc & (1 << 16) != 0 {
                pll(read(0x68)) / (((uart >> 24) & 0xf) + 1) as f64
            } else {
                crystal
            };
            return clock / 8.0 / (divider + 1) as f64;
        }
        let divider = ((uart >> 8) & 0xff) + 1;
        let from_pll = match self {
            Self::Bm1372 | Self::Bm1373 => false,
            // Bit 26 with bit 24: the clock select field.
            _ => uart & (1 << 26) != 0,
        };
        let clock = if from_pll {
            pll(read(0x60)) / (((uart >> 20) & 0xf) + 1) as f64
        } else {
            crystal
        };
        clock / 8.0 / divider as f64
    }
}

const NONCE_GATE: u32 = 0xf000_0000;
const CORE_GATE: u32 = 0x0f0f_0000;

static BM1362: Traits = Traits {
    id: 0x1362,
    cores: 65,
    small_per_core: 8,
    small_total: 514,
    address_bits: 8,
    search: Search::AddressAt17,
    rolls: true,
    thermometer: Thermometer::None,
    adc_range: None,
    domains: &[],
    has_hash_counter: true,
    core_gate: 0,
    nonce_gate: 0xb000_0000,
    reset: &[
        (0x08, 0xc054_0165),
        (0x18, 0x0000_c100),
        (0x20, 0x0000_0007),
        (0x24, 0x0010_0000),
        (0x28, 0x0130_1a00),
        (0x2c, 0x000f_0000),
        (0x30, 0x0000_0041),
        (0x58, 0x0001_2111),
        (0x5c, 0x0000_ffff),
        (0x60, 0x2050_0174),
        (0xa4, 0x0000_ffff),
    ],
    core_reset: &[(0, 0x70), (2, 0x55), (4, 0x0808), (5, 0x40)],
};

static BM1366: Traits = Traits {
    id: 0x1366,
    cores: 112,
    small_per_core: 8,
    small_total: 894,
    address_bits: 8,
    search: Search::AddressAt17,
    rolls: true,
    thermometer: Thermometer::None,
    adc_range: None,
    domains: &[0x88, 0x89, 0x8a, 0x8b],
    has_hash_counter: true,
    core_gate: CORE_GATE,
    nonce_gate: NONCE_GATE,
    reset: &[
        (0x08, 0xc054_0165),
        (0x18, 0x0000_c100),
        (0x28, 0x0130_1a00),
        (0x2c, 0x000f_0000),
        (0x58, 0x0001_2111),
        (0x60, 0x2050_0174),
        (0xa4, 0x0000_ffff),
        (0xa8, 0x0007_0000),
    ],
    core_reset: CORE_RESET,
};

static BM1368: Traits = Traits {
    id: 0x1368,
    cores: 80,
    small_per_core: 16,
    small_total: 1276,
    search: Search::Offset,
    thermometer: Thermometer::Sensor(0xb0, 0xb4),
    ..BM1370_LIKE
};

static BM1370: Traits = Traits {
    adc_range: Some(1000.0),
    ..BM1370_LIKE
};

const BM1370_LIKE: Traits = Traits {
    id: 0x1370,
    cores: 128,
    small_per_core: 16,
    small_total: 2040,
    address_bits: 8,
    search: Search::Offset,
    rolls: true,
    thermometer: Thermometer::Adc,
    adc_range: None,
    domains: &[0x88, 0x89, 0x8a, 0x8b],
    has_hash_counter: true,
    core_gate: CORE_GATE,
    nonce_gate: NONCE_GATE,
    reset: &[
        (0x08, 0xc054_0165),
        (0x18, 0x0000_c100),
        (0x20, 0x0000_0007),
        (0x24, 0x0010_0000),
        (0x28, 0x0130_1a00),
        (0x2c, 0x000f_0000),
        (0x30, 0x0000_0080),
        (0x58, 0x0001_2111),
        (0x5c, 0x0000_ffff),
        (0x60, 0x2050_0174),
        (0x64, 0x2050_0174),
        (0xa4, 0x0000_ffff),
        (0xa8, 0x0007_0000),
        (0xb8, 0x2000_0000),
        (0xb9, 0x0000_4480),
        (0xc4, 0x0000_b850),
    ],
    core_reset: CORE_RESET,
};

static BM1372: Traits = BM1372_LIKE;

static BM1373: Traits = Traits {
    id: 0x1373,
    ..BM1372_LIKE
};

const BM1372_LIKE: Traits = Traits {
    id: 0x1372,
    cores: 432,
    small_per_core: 16,
    small_total: 6904,
    address_bits: 7,
    search: Search::Anywhere,
    rolls: true,
    thermometer: Thermometer::Sensor(0xb2, 0xb3),
    adc_range: Some(600.0),
    domains: &[0x88, 0x89, 0x8a, 0x8b, 0xac, 0xad, 0xae, 0xaf],
    has_hash_counter: true,
    core_gate: 0,
    nonce_gate: 0xff00_0000,
    reset: &[
        (0x08, 0xc054_0165),
        (0x18, 0x0000_c100),
        (0x20, 0x0000_000f),
        (0x24, 0x0010_0000),
        (0x28, 0x0000_1a00),
        (0x2c, 0x000f_0000),
        (0x30, 0x0000_01b0),
        (0x54, 0x0000_0002),
        (0x58, 0x0001_2111),
        (0x5c, 0x0000_ffff),
        (0x60, 0x2050_0174),
        (0xa4, 0x0000_ffff),
        (0xa8, 0x0007_0000),
        (0xb2, 0x8000_0000),
        (0xb8, 0x2000_0000),
        (0xb9, 0x0000_4480),
        (0xc4, 0x0000_b850),
    ],
    core_reset: &[(0, 0x52), (2, 0x00), (8, 0x08), (13, 0x05)],
};

static BM1397: Traits = Traits {
    id: 0x1397,
    cores: 168,
    small_per_core: 4,
    small_total: 672,
    address_bits: 8,
    search: Search::AddressAt14,
    rolls: false,
    thermometer: Thermometer::None,
    adc_range: None,
    domains: &[],
    has_hash_counter: false,
    core_gate: u32::MAX,
    nonce_gate: 0,
    reset: &[
        (0x04, 0x8000_0000),
        (0x08, 0xc060_0161),
        (0x18, 0x0000_3a01),
        (0x1c, 0x0100_0000),
        (0x20, 0x0000_ffff),
        (0x28, 0x0600_000f),
        (0x2c, 0x000f_0000),
        (0x3c, 0x0000_4000),
        (0x44, 0x0000_0100),
        (0x48, 0xff00_0000),
        (0x58, 0x0211_2111),
        (0x5c, 0x0000_ffff),
        (0x60, 0x0064_0111),
        (0x64, 0x0068_0111),
        (0x68, 0x0070_0111),
        (0x70, 0x0304_0607),
        (0x74, 0x0304_0506),
        (0x78, 0x0304_0506),
        (0x7c, 0x0304_0506),
        (0x80, 0xd95c_8410),
        (0x84, 0xfb73_ea62),
    ],
    core_reset: &[],
};
