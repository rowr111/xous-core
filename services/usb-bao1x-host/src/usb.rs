//! USB 1.1 packets as the BIO sends them: PID, fields, CRC. The BIO adds the
//! SYNC, the NRZI encoding, the bit stuffing and the EOP (see bio-sim's
//! sw/usb_host/README.md), so a packet here is just its bytes.

/// Packet identifiers (USB 2.0 table 8-1), check bits included.
pub mod pid {
    pub const OUT: u8 = 0xE1;
    pub const IN: u8 = 0x69;
    pub const SOF: u8 = 0xA5;
    pub const SETUP: u8 = 0x2D;
    pub const DATA0: u8 = 0xC3;
    pub const DATA1: u8 = 0x4B;
    pub const ACK: u8 = 0xD2;
    pub const NAK: u8 = 0x5A;
    pub const STALL: u8 = 0x1E;
}

/// The CRC5 of a token's 11 bits (address and endpoint, or a frame number),
/// least significant bit first (USB 2.0 section 8.3.5.1).
pub fn crc5(value: u16, bits: u32) -> u8 {
    let mut crc = 0x1Fu8;
    for i in 0..bits {
        let bit = ((value >> i) & 1) as u8;
        crc = if (crc ^ bit) & 1 != 0 { (crc >> 1) ^ 0x14 } else { crc >> 1 };
    }
    crc ^ 0x1F
}

/// The CRC16 of a DATA packet's payload (USB 2.0 section 8.3.5.2).
pub fn crc16(data: &[u8]) -> u16 {
    let mut crc = 0xFFFFu16;
    for &b in data {
        crc ^= u16::from(b);
        for _ in 0..8 {
            crc = if crc & 1 != 0 { (crc >> 1) ^ 0xA001 } else { crc >> 1 };
        }
    }
    crc ^ 0xFFFF
}

/// A SETUP, OUT or IN token: 7-bit address, 4-bit endpoint, CRC5.
pub fn token(pid: u8, address: u8, endpoint: u8) -> [u8; 3] {
    let v = u16::from(address & 0x7F) | u16::from(endpoint & 0x0F) << 7;
    let w = v | u16::from(crc5(v, 11)) << 11;
    [pid, w as u8, (w >> 8) as u8]
}

/// A DATA0 or DATA1 packet: the PID, the payload and its CRC16.
pub fn data(pid: u8, payload: &[u8]) -> Vec<u8> {
    let crc = crc16(payload);
    let mut p = Vec::with_capacity(payload.len() + 3);
    p.push(pid);
    p.extend_from_slice(payload);
    p.extend_from_slice(&crc.to_le_bytes());
    p
}

/// The DATA PID for a data toggle: false is DATA0, true is DATA1.
pub fn data_pid(toggle: bool) -> u8 {
    if toggle { pid::DATA1 } else { pid::DATA0 }
}

#[cfg(test)]
mod tests {
    use super::*;

    // The expected bytes come from bio-sim's tools/usb_proto.py, which the
    // device model, the trace checker and sigrok agree with.

    #[test]
    fn tokens() {
        assert_eq!(token(pid::SETUP, 0, 0), [0x2D, 0x00, 0x10]);
        // The spec's example (address 15h, endpoint Eh, CRC5 10111), with
        // the CRC's bits in the order they go out.
        assert_eq!(token(pid::IN, 0x15, 0xE), [0x69, 0x15, 0xEF]);
        assert_eq!(token(pid::OUT, 7, 2), [0xE1, 0x07, 0x41]);
        assert_eq!(crc5(0x710, 11), 0x05);
    }

    #[test]
    fn data_crc() {
        // GET_DESCRIPTOR(device, 64), from bio-sim's sw/usb_host/README.md.
        let p = data(pid::DATA0, &[0x80, 0x06, 0x00, 0x01, 0x00, 0x00, 0x40, 0x00]);
        assert_eq!(&p[9..], &[0xDD, 0x94]);
        assert_eq!(&data(pid::DATA1, &[1, 2, 3, 4, 5, 6, 7, 8])[9..], &[0x4F, 0x30]);
        // An empty payload has CRC16 0000.
        assert_eq!(data(pid::DATA1, &[]), vec![0x4B, 0x00, 0x00]);
    }
}
