//! The two checksums of the protocol.

/// CRC-5 (polynomial 0x05, start 0x1F, most significant bit first) over `data`.
///
/// Over a whole reply, checksum included, it is 0 for an intact frame.
pub const fn crc5(data: &[u8]) -> u8 {
    let mut crc: u8 = 0x1f;
    let mut i = 0;
    while i < data.len() {
        let mut bit = 8;
        while bit > 0 {
            bit -= 1;
            let feedback = (crc >> 4) ^ ((data[i] >> bit) & 1);
            crc = (crc << 1) & 0x1f;
            if feedback != 0 {
                crc ^= 0x05;
            }
        }
        i += 1;
    }
    crc
}

/// CRC-16 (polynomial 0x1021, start 0xFFFF, most significant bit first) over `data`.
pub const fn crc16(data: &[u8]) -> u16 {
    let mut crc: u16 = 0xffff;
    let mut i = 0;
    while i < data.len() {
        crc ^= (data[i] as u16) << 8;
        let mut bit = 0;
        while bit < 8 {
            crc = if crc & 0x8000 != 0 {
                (crc << 1) ^ 0x1021
            } else {
                crc << 1
            };
            bit += 1;
        }
        i += 1;
    }
    crc
}
