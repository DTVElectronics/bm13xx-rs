//! Vectors from captured traffic, taken from the documentation tests of `bm13xx-protocol` at
//! commit 69e5eb8 (MIT OR Apache-2.0).

extern crate std;
use super::*;
use std::vec::Vec;

fn frame(build: impl FnOnce(&mut Frame)) -> Vec<u8> {
    let mut f = Frame::EMPTY;
    build(&mut f);
    f.bytes().to_vec()
}

#[test]
fn commands_match_captures() {
    use Destination::{All, Chip};
    assert_eq!(frame(Frame::chain_inactive), [0x55, 0xaa, 0x53, 5, 0, 0, 3]);
    assert_eq!(
        frame(|f| f.set_address(0)),
        [0x55, 0xaa, 0x40, 5, 0, 0, 0x1c]
    );
    assert_eq!(frame(|f| f.set_address(8)), [0x55, 0xaa, 0x40, 5, 8, 0, 7]);
    assert_eq!(
        frame(|f| f.read_register(All, 0)),
        [0x55, 0xaa, 0x52, 5, 0, 0, 0x0a]
    );
    assert_eq!(
        frame(|f| f.read_register(Chip(0x40), 0x1c)),
        [0x55, 0xaa, 0x42, 5, 0x40, 0x1c, 0x0b]
    );
    assert_eq!(
        frame(|f| f.write_register(All, 0x80, 0)),
        [0x55, 0xaa, 0x51, 9, 0, 0x80, 0, 0, 0, 0, 0x1c]
    );
    assert_eq!(
        frame(|f| f.write_register(Chip(0x40), 0x18, 0x7a31)),
        [0x55, 0xaa, 0x41, 9, 0x40, 0x18, 0, 0, 0x7a, 0x31, 0x11]
    );
}

fn hex<const N: usize>(s: &str) -> [u8; N] {
    let s: Vec<u8> = s.bytes().filter(|b| !b.is_ascii_whitespace()).collect();
    assert_eq!(s.len(), 2 * N);
    core::array::from_fn(|i| {
        u8::from_str_radix(core::str::from_utf8(&s[2 * i..2 * i + 2]).unwrap(), 16).unwrap()
    })
}

#[test]
fn header_job_matches_capture() {
    let mut merkle_root: [u8; 32] =
        hex("7475192d 46216366 7e7a71b8 35ec83fe a4f396c0 da86d8c0 2e700ea8 7196e9ed");
    let mut prev_hash: [u8; 32] =
        hex("00000000 00000000 000286ff 0ea5a45b fc00d355 56d50eae 1ad876d7 1f99e138");
    merkle_root.reverse();
    prev_hash.reverse();
    let header = Header {
        version: 0x2000_0000,
        prev_hash,
        merkle_root,
        time: 0x6570_de83,
        bits: 0x1704_2450,
    };
    let want: [u8; 88] = hex(
        "55aa2136a801000000005024041783de70652d19757466632146b8717a7efe83
         ec35c096f3a4c0d886daa80e702eede996710000000000000000ff8602005ba4
         a50e55d300fcae0ed556d776d81a38e1991f0000002030b9",
    );
    assert_eq!(frame(|f| f.header_job(21 << 3, 0x36, &header)), want);
    // Renumbering a frame gives the same bytes as building it with that number.
    let renumbered = frame(|f| {
        f.header_job(0, 0x36, &header);
        f.set_job_id(21 << 3);
    });
    assert_eq!(renumbered, want);
}

#[test]
fn midstate_job_matches_capture() {
    let wire: [u8; 32] = hex("DE604A09E9301DE1256D7EB80EA1E64382DF61141503966C185F502F5574D4BA");
    let state = core::array::from_fn(|i| {
        let at = 28 - 4 * i;
        u32::from_be_bytes([wire[at], wire[at + 1], wire[at + 2], wire[at + 3]])
    });
    let mut merkle_root = [0; 32];
    merkle_root[28..].copy_from_slice(&0x706a_b3a2u32.to_le_bytes());
    let header = Header {
        version: 0,
        prev_hash: [0; 32],
        merkle_root,
        time: 0x638e_3275,
        bits: 0x1707_9e15,
    };
    let want: [u8; 56] = hex(
        "55AA21360001000000001 59E071775328E63A2B36A70DE604A09E9301DE1256D7EB8
         0EA1E64382DF61141503966C185F502F5574D4BAD3DC",
    );
    let one = Midstates::new(&[state]).unwrap();
    assert_eq!(frame(|f| f.midstate_job(0, &header, &one)), want);
    let four = Midstates::new(&[state; 4]).unwrap();
    let long = frame(|f| f.midstate_job(4, &header, &four));
    assert_eq!((long.len(), long[3], long[5]), (152, 0x96, 4));
    assert!(Midstates::new(&[state; 2]).is_none());
}

#[test]
fn replies_match_captures() {
    let short = |b: &[u8]| parse(b, ReplyLength::Short);
    let long = |b: &[u8]| parse(b, ReplyLength::Long);
    assert_eq!(
        short(&[0xaa, 0x55, 0x13, 0x97, 0x18, 0, 0, 0, 6]),
        Parsed::Frame {
            len: 9,
            reply: Reply::Register {
                chip: 0,
                register: 0,
                value: 0x1397_1800
            }
        }
    );
    assert_eq!(
        long(&[0xaa, 0x55, 0x13, 0x62, 0x03, 0, 0, 0, 0, 0, 0x1e]),
        Parsed::Frame {
            len: 11,
            reply: Reply::Register {
                chip: 0,
                register: 0,
                value: 0x1362_0300
            }
        }
    );
    assert_eq!(
        short(&[0xaa, 0x55, 0x97, 0xc3, 0x28, 0xb6, 1, 0x63, 0x9c]),
        Parsed::Frame {
            len: 9,
            reply: Reply::Nonce(RawNonce {
                nonce: 0xb628_c397,
                extra: 1,
                job: 0x63,
                version_bits: None
            })
        }
    );
    assert_eq!(
        long(&[
            0xaa, 0x55, 0x2f, 0xd5, 0x96, 0xce, 2, 0x93, 0x94, 0xfb, 0x86
        ]),
        Parsed::Frame {
            len: 11,
            reply: Reply::Nonce(RawNonce {
                nonce: 0xce96_d52f,
                extra: 2,
                job: 0x93,
                version_bits: Some(0x129f_6000)
            })
        }
    );
}

/// Every damaged byte of the middle one of three frames costs that frame only.
#[test]
fn one_damaged_frame_costs_one_frame() {
    let good = [
        0xaa, 0x55, 0x07, 0x35, 0xcd, 0xcf, 0x02, 0x5e, 0x00, 0x2e, 0x96,
    ];
    for at in 0..good.len() {
        for bit in 0..8 {
            let mut bytes = Vec::new();
            bytes.extend(good);
            bytes.extend(good);
            bytes[11 + at] ^= 1 << bit;
            bytes.extend(good);
            let mut frames = 0;
            let mut rest = &bytes[..];
            loop {
                match parse(rest, ReplyLength::Long) {
                    Parsed::Incomplete => break,
                    Parsed::Frame { len, .. } => {
                        frames += 1;
                        rest = &rest[len..];
                    }
                    Parsed::Garbage { len, .. } => rest = &rest[len..],
                }
            }
            assert_eq!(frames, 2, "byte {at} bit {bit}");
            assert!(rest.is_empty());
        }
    }
}

#[test]
fn either_length_is_told_apart() {
    let short = [0xaa, 0x55, 0x13, 0x97, 0x18, 0, 0, 0, 6];
    let long = [0xaa, 0x55, 0x13, 0x62, 0x03, 0, 0, 0, 0, 0, 0x1e];
    let len = |b: &[u8], settled| match parse(b, ReplyLength::Either { settled }) {
        Parsed::Frame { len, .. } => len,
        Parsed::Incomplete => 0,
        Parsed::Garbage { .. } => usize::MAX,
    };
    assert_eq!(len(&short, false), 0);
    assert_eq!(len(&short, true), 9);
    assert_eq!(len(&long, false), 11);
    assert_eq!(len(&[&short[..], &long[..]].concat(), false), 9);
    assert_eq!(len(&[&long[..], &short[..]].concat(), false), 11);
}

/// Random bytes in random chunks never panic, and a frame that follows is found.
#[test]
fn garbage_never_panics_and_never_hides_the_next_frame() {
    let mut seed = 0x1234_5678_9abc_def0u64;
    let mut next = || {
        seed ^= seed << 13;
        seed ^= seed >> 7;
        seed ^= seed << 17;
        seed
    };
    let good = [
        0xaa, 0x55, 0x07, 0x35, 0xcd, 0xcf, 0x02, 0x5e, 0x00, 0x2e, 0x96,
    ];
    let mut found = 0;
    for _ in 0..20_000 {
        let n = (next() % 40) as usize;
        let mut bytes: Vec<u8> = (0..n)
            .map(|_| match next() % 4 {
                0 => 0xaa,
                1 => 0x55,
                _ => next() as u8,
            })
            .collect();
        bytes.extend(good);
        // Enough behind it that no false frame can swallow it unseen.
        let mut at = 0;
        loop {
            match parse(&bytes[at..], ReplyLength::Long) {
                Parsed::Incomplete => break,
                Parsed::Garbage { len, .. } => {
                    assert!(len > 0);
                    at += len;
                }
                Parsed::Frame { len, .. } => {
                    if at == n {
                        found += 1;
                    }
                    at += len;
                }
            }
        }
        assert!(at <= bytes.len());
    }
    // A false frame, which passes the checksum by chance, may cover the good one.
    assert!(found > 19_000, "{found}");
}
