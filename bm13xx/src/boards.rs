//! Hash boards known from captures of their stock firmware.
//!
//! Drive strengths, relays, clock delays and baud rates are what that firmware sets, as recorded in
//! `bm13xx-rs` at commit 69e5eb8; 3.125 Mbaud where no rate is recorded. The upper frequency limit is the clock it was captured at. Reset
//! timing is the cautious default. None of them has been run with this library.

use crate::board::{Board, CountPolicy, IoDrive, RelayRule, ResetTiming};
use crate::units::{Hertz, MS};

const fn board(chips: u16, domains: u16, baud: u32, clock_delay: u8, max: Hertz) -> Board {
    Board {
        chips,
        domains,
        crystal: Hertz::mhz(25),
        reset_baud: 115_200,
        baud,
        io_drive: IoDrive {
            normal: 0x0001_1111,
            domain_end: None,
        },
        relay: RelayRule::None,
        clock_delay,
        analog_mux: 3,
        frequency: (Hertz::mhz(50), max),
        count: CountPolicy::Exact,
        reset: ResetTiming {
            low_us: 250 * MS,
            high_us: 250 * MS,
        },
    }
}

const fn drive(normal: u32, domain_end: Option<u32>) -> IoDrive {
    IoDrive { normal, domain_end }
}

/// Antminer S19j Pro: 126 BM1362.
pub const S19J_PRO: Board = board(126, 42, 3_125_000, 0x08, Hertz::mhz(675));

/// Antminer S19 XP: 110 BM1366.
pub const S19_XP: Board = Board {
    io_drive: drive(0x0211_1111, Some(0x0211_f111)),
    relay: RelayRule::DomainEdges,
    ..board(110, 11, 1_000_000, 0x20, Hertz::mhz(485))
};

/// Antminer S19k Pro: 77 BM1366.
pub const S19K_PRO: Board = Board {
    io_drive: drive(0x0211_4111, None),
    relay: RelayRule::DomainEdges,
    ..board(77, 11, 1_000_000, 0x20, Hertz::mhz(590))
};

/// Antminer S21: 108 BM1368.
pub const S21: Board = Board {
    io_drive: drive(0x0211_1111, Some(0x0211_f111)),
    relay: RelayRule::DomainEdges,
    ..board(108, 12, 3_125_000, 0x18, Hertz::mhz(490))
};

/// Antminer S21 Pro: 65 BM1370.
pub const S21_PRO: Board = Board {
    io_drive: drive(0x0001_1111, Some(0x0001_f111)),
    relay: RelayRule::DomainEdges,
    analog_mux: 2,
    ..board(65, 13, 3_125_000, 0x0c, Hertz::mhz(596))
};

/// Antminer S21 XP: 91 BM1370.
pub const S21_XP: Board = Board {
    io_drive: drive(0x0001_1111, Some(0x0001_3111)),
    relay: RelayRule::DomainEdges,
    analog_mux: 2,
    ..board(91, 13, 3_125_000, 0x10, Hertz::mhz(490))
};

/// NajaDuo: 2 BM1372 or BM1373.
pub const NAJA_DUO: Board = Board {
    io_drive: drive(0x0001_1111, Some(0x0001_f111)),
    relay: RelayRule::DomainEdges,
    analog_mux: 2,
    ..board(2, 2, 3_125_000, 0x5a, Hertz::mhz(490))
};
