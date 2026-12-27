//! The hand-written frame code against two others: a declarative description of the frames, read by
//! `deku`, and the older crate `bm13xx-protocol`.
//!
//! Where the older crate differs on purpose:
//! - it takes the previous block hash with all 32 bytes reversed;
//! - it returns 5 bits of the job number and drops the sixth, which the BM1372 uses;
//! - it takes for granted that the chips have equal shares of the nonces, whichever chip it is.

use bm13xx::protocol::*;
use bm13xx::spec::{ChainCx, NonceLayout};
use bm13xx_protocol::command::{Command as OldCommand, Destination as OldDestination};
use bm13xx_protocol::response::{Response as OldResponse, ResponseType};
use deku::prelude::*;

/// A command as the documentation of the protocol draws it.
#[derive(Debug, PartialEq, DekuRead)]
#[deku(magic = b"\x55\xaa")]
struct Command {
    #[deku(bits = 3)]
    kind: u8,
    #[deku(bits = 1)]
    all: bool,
    #[deku(bits = 4)]
    action: u8,
    length: u8,
    address: u8,
    register: u8,
    #[deku(cond = "*length == 9", endian = "big")]
    value: Option<u32>,
    crc: u8,
}

#[derive(Debug, PartialEq, DekuRead)]
#[deku(magic = b"\x55\xaa\x21", endian = "little")]
struct HeaderJob {
    length: u8,
    #[deku(bits = 5)]
    id: u8,
    #[deku(bits = 3)]
    unused: u8,
    midstates: u8,
    nonce: u32,
    bits: u32,
    time: u32,
    merkle_root: [[u8; 4]; 8],
    prev_hash: [[u8; 4]; 8],
    version: u32,
    #[deku(endian = "big")]
    crc: u16,
}

#[derive(Debug, PartialEq, DekuRead)]
#[deku(magic = b"\xaa\x55", ctx = "long: bool")]
struct AnyReply {
    data: [u8; 4],
    extra: u8,
    job_or_register: u8,
    #[deku(cond = "long", endian = "big")]
    version: Option<u16>,
    #[deku(bits = 1)]
    is_nonce: bool,
    #[deku(bits = 2)]
    unused: u8,
    #[deku(bits = 5)]
    crc: u8,
}

struct Random(u64);

impl Random {
    fn next(&mut self) -> u64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        self.0.wrapping_mul(0x2545_f491_4f6c_dd1d) >> 16
    }

    fn bytes<const N: usize>(&mut self) -> [u8; N] {
        core::array::from_fn(|_| self.next() as u8)
    }
}

#[test]
fn commands() {
    let mut random = Random(1);
    for _ in 0..100_000 {
        let [address, register, kind, all] = random.bytes();
        let value = random.next() as u32;
        let all = all & 1 == 0;
        let (to, old_to) = if all {
            (Destination::All, OldDestination::All)
        } else {
            (Destination::Chip(address), OldDestination::Chip(address))
        };
        let mut frame = Frame::EMPTY;
        let (old, action): (Vec<u8>, u8) = match kind % 4 {
            0 => {
                frame.chain_inactive();
                (OldCommand::chain_inactive().into(), 3)
            }
            1 => {
                frame.set_address(address);
                (OldCommand::set_chip_addr(address).into(), 0)
            }
            2 => {
                frame.read_register(to, register);
                (OldCommand::read_reg(register, old_to).into(), 2)
            }
            _ => {
                frame.write_register(to, register, value);
                (OldCommand::write_reg(register, value, old_to).into(), 1)
            }
        };
        assert_eq!(frame.bytes(), old);
        let (rest, command) = Command::from_bytes((frame.bytes(), 0)).unwrap();
        assert!(rest.0.is_empty());
        let all = match action {
            0 => false,
            3 => true,
            _ => all,
        };
        assert_eq!(
            command,
            Command {
                kind: 2,
                all,
                action,
                length: if action == 1 { 9 } else { 5 },
                address: if all { 0 } else { address },
                register: if matches!(action, 1 | 2) { register } else { 0 },
                value: (action == 1).then_some(value),
                crc: crc5(&old[2..old.len() - 1]),
            }
        );
    }
}

#[test]
fn header_jobs() {
    let mut random = Random(2);
    for _ in 0..10_000 {
        let header = Header {
            version: random.next() as u32,
            prev_hash: random.bytes(),
            merkle_root: random.bytes(),
            time: random.next() as u32,
            bits: random.next() as u32,
        };
        let id = random.next() as u8 & 0x1f;
        let mut frame = Frame::EMPTY;
        frame.header_job(id << 3, 0x36, &header);
        let mut reversed = header.prev_hash;
        reversed.reverse();
        let old = OldCommand::job_header(
            id,
            header.bits,
            header.time,
            header.merkle_root,
            reversed,
            header.version,
        );
        assert_eq!(frame.bytes(), old);
        let (rest, job) = HeaderJob::from_bytes((frame.bytes(), 0)).unwrap();
        assert!(rest.0.is_empty());
        let words = |hash: [u8; 32]| -> [[u8; 4]; 8] {
            core::array::from_fn(|i| hash[28 - 4 * i..][..4].try_into().unwrap())
        };
        assert_eq!(
            job,
            HeaderJob {
                length: 0x36,
                id,
                unused: 0,
                midstates: 1,
                nonce: 0,
                bits: header.bits,
                time: header.time,
                merkle_root: words(header.merkle_root),
                prev_hash: words(header.prev_hash),
                version: header.version,
                crc: crc16(&old[2..86]),
            }
        );
    }
}

/// Both name the same chip for a nonce, if the chips have equal shares.
#[test]
fn chip_of_a_nonce() {
    let mut random = Random(4);
    for _ in 0..10_000 {
        let mut frame: [u8; 11] = random.bytes();
        frame[..2].copy_from_slice(&[0xaa, 0x55]);
        let crc = (0..32).find(|crc| {
            frame[10] = 0x80 | crc;
            crc5(&frame[2..]) == 0
        });
        crc.expect("one of them is right");
        let chips = 1 + random.next() as u16 % 256;
        let Parsed::Frame {
            reply: Reply::Nonce(nonce),
            ..
        } = parse(&frame, ReplyLength::Long)
        else {
            panic!("a nonce");
        };
        let cx = ChainCx { chips, stride: 1 };
        let ours = NonceLayout::EqualShare.decode(nonce.as_searched(), 128, &cx);
        let old = OldResponse::parse_version(&frame, 16, chips as usize);
        let ResponseType::JobVer(old) = old.unwrap() else {
            panic!("a nonce");
        };
        assert_eq!(ours.chip, Some(old.chip_addr as u16));
    }
}

/// Random frames of both lengths, most of them made intact.
#[test]
fn replies() {
    let mut random = Random(3);
    let (mut registers, mut nonces, mut broken) = (0, 0, 0);
    for round in 0..300_000 {
        let long = round % 2 == 0;
        let mut frame: [u8; 11] = random.bytes();
        frame[..2].copy_from_slice(&[0xaa, 0x55]);
        let frame = &mut frame[..if long { 11 } else { 9 }];
        let last = frame.len() - 1;
        if random.next() % 8 != 0 {
            frame[last] &= 0xe0;
            let crc = (0..32).find(|crc| {
                frame[last] = frame[last] & 0xe0 | crc;
                crc5(&frame[2..]) == 0
            });
            crc.expect("one of them is right");
        }

        let length = if long {
            ReplyLength::Long
        } else {
            ReplyLength::Short
        };
        let ours = match parse(frame, length) {
            Parsed::Frame { len, reply } => {
                assert_eq!(len, frame.len());
                Some(reply)
            }
            Parsed::Garbage {
                len: 1,
                bad_checksum: true,
            } => None,
            other => panic!("{other:?}"),
        };

        let mut cursor = std::io::Cursor::new(&*frame);
        let mut reader = Reader::new(&mut cursor);
        let theirs = AnyReply::from_reader_with_ctx(&mut reader, long).unwrap();
        let old = if long {
            OldResponse::parse_version((&*frame).try_into().unwrap(), 16, 1)
        } else {
            OldResponse::parse((&*frame).try_into().unwrap(), 16)
        };
        assert_eq!(ours.is_some(), old.is_ok());
        let Some(ours) = ours else {
            broken += 1;
            continue;
        };
        assert_eq!(theirs.is_nonce, matches!(ours, Reply::Nonce(_)));
        match (ours, old.unwrap()) {
            (
                Reply::Register {
                    chip,
                    register,
                    value,
                },
                ResponseType::Reg(old),
            ) => {
                registers += 1;
                assert_eq!(
                    (chip, register, value.to_be_bytes()),
                    (theirs.extra, theirs.job_or_register, theirs.data)
                );
                assert_eq!(
                    (chip, register, value),
                    (old.chip_addr, old.reg_addr, old.reg_value)
                );
            }
            (Reply::Nonce(raw), old) => {
                nonces += 1;
                assert_eq!(
                    (raw.nonce.to_le_bytes(), raw.extra, raw.job),
                    (theirs.data, theirs.extra, theirs.job_or_register)
                );
                let version = theirs.version.map(|version| (version as u32) << 13);
                assert_eq!(raw.version_bits, version);
                let packed = (raw.extra as usize) << 8 | raw.job as usize;
                match old {
                    ResponseType::Job(old) => {
                        assert_eq!(raw.nonce, old.nonce);
                        assert_eq!(raw.extra as usize, old.midstate_id);
                        assert_eq!(raw.job as usize, old.job_id << 4 | old.small_core_id);
                    }
                    ResponseType::JobVer(old) => {
                        assert_eq!(raw.nonce, old.nonce);
                        assert_eq!(raw.version_bits, Some(old.version_bit));
                        assert_eq!(packed & 0xf, old.small_core_id);
                        assert_eq!(packed >> 4 & 0x1f, old.job_id);
                        assert_eq!(packed >> 9, old.unknown as usize);
                    }
                    ResponseType::Reg(_) => panic!("a nonce"),
                }
            }
            (ours, old) => panic!("{ours:?}, {old:?}"),
        }
    }
    assert!(registers > 100_000 && nonces > 100_000 && broken > 30_000);
}
