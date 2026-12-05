//! The FIFO protocols of the BIO programs. Core 0 (bio-sim's sw/usb_host)
//! takes command words on FIFO0 and answers each command or burst with one
//! reply word on FIFO1. Core 3 (sw/usb_rx) reports every packet it decodes
//! as a record on FIFO3. Both are described in those programs' READMEs.

use std::collections::VecDeque;

pub const CMD_FIFO: usize = 0;
pub const REPLY_FIFO: usize = 1;
pub const RX_FIFO: usize = 3;
/// Words a FIFO holds. A write to a full FIFO is lost, so the host CPU must
/// check the level first.
pub const FIFO_DEPTH: usize = 8;

/// The version core 0 reports in its PINS reply.
pub const PROTOCOL_VERSION: u32 = 3;

/// Core 0's commands, in the top byte of a command word.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Op {
    Pins = 1,
    Speed = 2,
    Power = 3,
    Sof = 4,
    Reset = 5,
    Send = 6,
    Status = 7,
    Rx = 8,
    Xfer = 9,
}

/// The opcode of an error reply.
pub const OP_ERROR: u8 = 0x7F;

impl Op {
    /// A command word: the opcode and up to 24 bits of payload.
    pub fn word(self, payload: u32) -> u32 { (self as u32) << 24 | (payload & 0xFF_FFFF) }
}

/// Why core 0 refused a command: the low byte of an error reply.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum CmdError {
    UnknownOpcode,
    BadPins,
    NotConfigured,
    TooLong,
    PowerOff,
    BadLength,
    Other(u8),
}

impl From<u8> for CmdError {
    fn from(code: u8) -> Self {
        match code {
            1 => Self::UnknownOpcode,
            2 => Self::BadPins,
            3 => Self::NotConfigured,
            4 => Self::TooLong,
            5 => Self::PowerOff,
            6 => Self::BadLength,
            n => Self::Other(n),
        }
    }
}

/// A reply word from FIFO1.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum Reply {
    /// The command with this opcode is done; 24 bits of payload.
    Done { op: u8, payload: u32 },
    /// Core 0 refused the command with this opcode.
    Error { op: u8, error: CmdError },
}

impl Reply {
    pub fn parse(w: u32) -> Option<Self> {
        let top = (w >> 24) as u8;
        if top & 0x80 == 0 {
            return None;
        }
        let op = top & 0x7F;
        Some(if op == OP_ERROR {
            Reply::Error { op: (w >> 8) as u8, error: CmdError::from(w as u8) }
        } else {
            Reply::Done { op, payload: w & 0xFF_FFFF }
        })
    }
}

/// Where the USB signals are, and which way the fixture's switches go. All
/// of it is a run-time setting of core 0 (the PINS command).
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct Pins {
    /// BIO pin of D+; D- must be next to it, on either side.
    pub dp: u8,
    pub dm: u8,
    /// BIO pin of the level shifter's direction input.
    pub dir: u8,
    /// BIO pin of the device's VDD switch.
    pub pwr: u8,
    /// The DIR level that lets the BIO drive the bus.
    pub dir_drive_high: bool,
    /// The PWR level that powers the device.
    pub pwr_on_high: bool,
    /// The configuration reads D+ and D- inverted (the receive cores want
    /// their wire's falls as rising edges); core 0 undoes it in STATUS.
    pub inputs_inverted: bool,
}

impl Pins {
    /// The Dabao fixture: D+ on BIO18 (PC2), D- on BIO17 (PC1), DIR on BIO23
    /// (PC7, low drives), PWR on BIO19 (PC3, low powers the device).
    pub const DABAO: Pins = Pins {
        dp: 18,
        dm: 17,
        dir: 23,
        pwr: 19,
        dir_drive_high: false,
        pwr_on_high: false,
        inputs_inverted: true,
    };

    pub fn word(&self) -> u32 {
        let mut w = u32::from(self.dp)
            | u32::from(self.dm) << 5
            | u32::from(self.dir) << 10
            | u32::from(self.pwr) << 15;
        if self.dir_drive_high {
            w |= 1 << 20;
        }
        if self.pwr_on_high {
            w |= 1 << 21;
        }
        if self.inputs_inverted {
            w |= 1 << 22;
        }
        Op::Pins.word(w)
    }
}

/// STATUS flags, bits 13 and up of the reply.
pub mod status_flags {
    pub const PINS: u32 = 1 << 0;
    pub const SPEED: u32 = 1 << 1;
    pub const FULL: u32 = 1 << 2;
    pub const POWERED: u32 = 1 << 3;
    pub const SOF: u32 = 1 << 4;
    pub const RESETTING: u32 = 1 << 5;
    /// A reply was lost because FIFO1 was full.
    pub const DROPPED: u32 = 1 << 6;
}

/// The BIO's event bits, as the cores read them (x30) and the host CPU sees
/// them ([`crate::link::Snapshot`]). Bits 31:24 are the FIFO event triggers
/// the programs ask for (set up by whoever loads them); core 0 keeps the
/// shared bits below, and core 3 sets ACK and END.
pub mod events {
    /// One bit time in 1/4 cycle, from core 0 (0 until the speed is set).
    pub const BIT_TIME_SHIFT: u32 = 5;
    pub const BIT_TIME_MASK: u32 = 0xFFF;
    /// Core 0 drives the bus.
    pub const TX: u32 = 1 << 17;
    /// The receiver reports the BIO's own packets too.
    pub const ECHO: u32 = 1 << 18;
    /// A STATS record is asked for; core 3 clears it when it writes one.
    pub const STATS: u32 = 1 << 19;
    /// Core 0 waits for the answer to its burst.
    pub const AWAIT: u32 = 1 << 20;
    /// Core 3: the answer is good DATA, to be ACKed.
    pub const ACK: u32 = 1 << 21;
    /// Core 3: the answer has been decoded.
    pub const END: u32 = 1 << 22;
    /// FIFO0 holds commands (core 0's trigger).
    pub const COMMANDS: u32 = 1 << 24;
    /// FIFO1 has room for a reply (core 0's trigger).
    pub const REPLY_ROOM: u32 = 1 << 26;
    /// FIFO2 holds edge records (core 3's trigger).
    pub const EDGES: u32 = 1 << 28;
    /// FIFO3 has room for a record word (core 3's trigger).
    pub const RECORD_ROOM: u32 = 1 << 30;
}

/// The state of the bus lines when idle, which shows what is attached.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum Line {
    /// Both low: nothing attached (or the bus is being reset).
    Se0,
    /// D+ high: a full speed device's pull-up.
    DPlus,
    /// D- high: a low speed device's pull-up.
    DMinus,
    /// Both high: not a valid USB state.
    Se1,
}

/// Core 0's STATUS reply.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct Status {
    /// The current frame number (11 bits).
    pub frame: u16,
    pub dp: bool,
    pub dm: bool,
    /// See [`status_flags`].
    pub flags: u32,
}

impl Status {
    pub fn from_payload(p: u32) -> Self {
        Status { frame: (p & 0x7FF) as u16, dp: p >> 11 & 1 != 0, dm: p >> 12 & 1 != 0, flags: p >> 13 }
    }

    pub fn line(&self) -> Line {
        match (self.dp, self.dm) {
            (false, false) => Line::Se0,
            (true, false) => Line::DPlus,
            (false, true) => Line::DMinus,
            (true, true) => Line::Se1,
        }
    }
}

/// How an XFER went: bits 13:11 of its reply.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum XferOutcome {
    /// A good DATA0 or DATA1 came back, and the BIO ACKed it.
    Ack,
    /// Something else came back: a handshake, or DATA with an error.
    Answer,
    /// No answer started.
    Timeout,
    /// An answer started but was not decoded within the reserve.
    NoEnd,
}

impl XferOutcome {
    pub fn from_payload(p: u32) -> Self {
        match p >> 11 & 7 {
            0 => Self::Ack,
            1 => Self::Answer,
            2 => Self::Timeout,
            _ => Self::NoEnd,
        }
    }
}

/// A SEND or XFER header's MORE bit: another packet of the burst follows.
pub const SEND_MORE: u32 = 0x800;
const RESERVE_SHIFT: u32 = 12;
/// The most bit times a burst can reserve after itself.
pub const MAX_RESERVE_BITS: u32 = 0xFFF;

/// The bit times to keep the bus free after a burst with no answer
/// expected: a host must wait at least 18 for an answer that does not come.
pub const NO_ANSWER_BITS: u32 = 24;

/// The bit times an XFER keeps after its burst, for an answer of up to
/// `max_payload` data bytes: core 0's wait for the answer to start (16), the
/// answer with every bit that could be stuffed and its EOP, core 3's decoding
/// (under 8), the ACK (19 symbols and the release), and a spare.
pub fn answer_reserve(max_payload: usize) -> u32 {
    let bits = 8 + 8 * (3 + max_payload as u32); // SYNC, PID, payload, CRC16
    16 + bits + bits / 6 + 3 + 8 + 20 + 8
}

/// The command words of one burst: each packet is a header and its bytes,
/// four to a word, little endian. With `xfer` the burst is a transaction:
/// core 0 waits for the device's answer after it.
pub fn burst(packets: &[&[u8]], reserve_bits: u32, xfer: bool) -> Vec<u32> {
    let mut words = Vec::new();
    for (i, p) in packets.iter().enumerate() {
        let last = i + 1 == packets.len();
        let header = if last {
            let op = if xfer { Op::Xfer } else { Op::Send };
            op.word(p.len() as u32 | reserve_bits.min(MAX_RESERVE_BITS) << RESERVE_SHIFT)
        } else {
            Op::Send.word(p.len() as u32 | SEND_MORE)
        };
        words.push(header);
        words.extend(p.chunks(4).map(|c| {
            let mut b = [0u8; 4];
            b[..c.len()].copy_from_slice(c);
            u32::from_le_bytes(b)
        }));
    }
    words
}

/// PACKET flags (bits 27:18 of the record's first word, shifted down).
pub mod packet_flags {
    /// The answer to an XFER burst (not an error).
    pub const RESP: u16 = 1 << 0;
    /// Sent by the BIO itself (only with echo on).
    pub const OWN: u16 = 1 << 1;
    pub const CRC: u16 = 1 << 2;
    pub const STUFF: u16 = 1 << 3;
    pub const ALIGN: u16 = 1 << 4;
    pub const PID: u16 = 1 << 5;
    pub const LEN: u16 = 1 << 6;
    pub const LONG: u16 = 1 << 7;
    pub const NO_EOP: u16 = 1 << 8;
    pub const SYNC: u16 = 1 << 9;
}

/// A packet core 3 decoded.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct RxPacket {
    /// See [`packet_flags`].
    pub flags: u16,
    /// Bytes on the wire, PID and CRC included.
    pub length: usize,
    pub pid: u8,
    /// The fclk cycle of the packet's first transition, modulo 2^29.
    pub stamp: u32,
    /// What core 3 kept: the PID first, at most 68 bytes.
    pub bytes: Vec<u8>,
}

impl RxPacket {
    /// No error flag set (RESP is not an error).
    pub fn is_clean(&self) -> bool { self.flags & !packet_flags::RESP == 0 }

    /// A DATA packet's payload, without the PID and CRC16.
    pub fn payload(&self) -> &[u8] {
        if self.bytes.len() >= 3 { &self.bytes[1..self.bytes.len() - 2] } else { &[] }
    }
}

/// Core 3's worst cases since the last STATS record, in fclk cycles.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct RxStats {
    /// Packets decoded since the last STATS.
    pub packets: u32,
    /// From a packet's first transition to the decoder reading it.
    pub sop_lag: u32,
    /// From an SE0's start to the CRC16 verdict.
    pub done: u32,
    /// Packets dropped since the start for want of room in core 3's ring.
    pub dropped: u32,
}

/// A record from FIFO3.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Record {
    Packet(RxPacket),
    Stats(RxStats),
    /// This many packets were dropped since the last record.
    Drop(u32),
}

const REC_PACKET: u32 = 0xA;
const REC_STATS: u32 = 0xC;
const REC_DROP: u32 = 0xE;
const STATS_HEADER: u32 = 0xC000_0004;
/// A PACKET record keeps at most 68 bytes.
const MAX_PACKET_WORDS: usize = 17;

/// A FIFO3 word that does not start a record: core 3 and the host CPU have
/// lost step.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct BadRecord(pub u32);

/// Splits core 3's FIFO3 words into records.
#[derive(Default)]
pub struct RecordReader {
    words: VecDeque<u32>,
}

impl RecordReader {
    pub fn feed(&mut self, words: &[u32]) { self.words.extend(words); }

    /// The next complete record, if there is one.
    pub fn next_record(&mut self) -> Result<Option<Record>, BadRecord> {
        let Some(&w) = self.words.front() else {
            return Ok(None);
        };
        match w >> 28 {
            REC_PACKET => {
                let length = (w >> 8 & 0x3FF) as usize;
                let n = length.div_ceil(4).min(MAX_PACKET_WORDS);
                if self.words.len() < 2 + n {
                    return Ok(None);
                }
                self.words.pop_front();
                let stamp = self.words.pop_front().unwrap_or_default();
                let mut bytes: Vec<u8> = self.words.drain(..n).flat_map(u32::to_le_bytes).collect();
                bytes.truncate(length);
                Ok(Some(Record::Packet(RxPacket {
                    flags: (w >> 18 & 0x3FF) as u16,
                    length,
                    pid: w as u8,
                    stamp,
                    bytes,
                })))
            }
            REC_STATS if w == STATS_HEADER => {
                if self.words.len() < 5 {
                    return Ok(None);
                }
                let v: Vec<u32> = self.words.drain(..5).skip(1).collect();
                Ok(Some(Record::Stats(RxStats { packets: v[0], sop_lag: v[1], done: v[2], dropped: v[3] })))
            }
            REC_DROP => {
                self.words.pop_front();
                Ok(Some(Record::Drop(w & 0x0FFF_FFFF)))
            }
            _ => Err(BadRecord(w)),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::usb::{self, pid};

    #[test]
    fn burst_words_match_the_readme_example() {
        // bio-sim's sw/usb_host/README.md: SETUP then DATA0 GET_DESCRIPTOR,
        // 24 bit times reserved.
        let setup = usb::token(pid::SETUP, 0, 0);
        let data = usb::data(pid::DATA0, &[0x80, 0x06, 0x00, 0x01, 0x00, 0x00, 0x40, 0x00]);
        let words = burst(&[&setup, &data], 24, false);
        assert_eq!(words, vec![0x0600_0803, 0x0010_002D, 0x0601_800B, 0x0006_80C3, 0x4000_0001, 0x0094_DD00]);
        assert_eq!(burst(&[&setup], 24, true)[0] >> 24, Op::Xfer as u32);
    }

    #[test]
    fn pins_word_matches_the_readme_example() {
        let mut pins = Pins::DABAO;
        pins.inputs_inverted = false;
        assert_eq!(pins.word(), 0x0109_DE32);
        assert_eq!(Pins::DABAO.word(), 0x0149_DE32);
    }

    #[test]
    fn pins_word_takes_any_pins() {
        // pin 31 and pin 0 in neighbouring fields, every flag set
        let pins = Pins {
            dp: 30,
            dm: 31,
            dir: 0,
            pwr: 29,
            dir_drive_high: true,
            pwr_on_high: true,
            inputs_inverted: true,
        };
        assert_eq!(pins.word(), 0x017E_83FE);
        // D+ below D-
        let pins = Pins { dp: 17, dm: 18, inputs_inverted: false, ..Pins::DABAO };
        assert_eq!(pins.word(), 0x0109_DE51);
    }

    #[test]
    fn replies() {
        assert_eq!(Reply::parse(0x8100_0003), Some(Reply::Done { op: 1, payload: 3 }));
        assert_eq!(Reply::parse(0xFF00_0603), Some(Reply::Error { op: 6, error: CmdError::NotConfigured }));
        assert_eq!(Reply::parse(0x0100_0000), None);
        assert_eq!(XferOutcome::from_payload(2 << 11 | 5), XferOutcome::Timeout);
        let st = Status::from_payload(0x123 | 1 << 11 | (status_flags::PINS | status_flags::FULL) << 13);
        assert_eq!((st.frame, st.line(), st.flags), (0x123, Line::DPlus, 5));
    }

    #[test]
    fn records() {
        let mut r = RecordReader::default();
        // A DATA1 answer with a 2-byte payload, flagged RESP, then a DROP.
        let header = 0xA000_0000 | u32::from(packet_flags::RESP) << 18 | 5 << 8 | 0x4B;
        r.feed(&[header, 1234, 0x2211_224B]);
        assert_eq!(r.next_record(), Ok(None));
        r.feed(&[0x0000_0033, 0xE000_0002]);
        let Ok(Some(Record::Packet(p))) = r.next_record() else { panic!("no packet") };
        assert_eq!((p.pid, p.length, p.stamp, p.is_clean()), (0x4B, 5, 1234, true));
        assert_eq!(p.bytes, vec![0x4B, 0x22, 0x11, 0x22, 0x33]);
        assert_eq!(p.payload(), &[0x22, 0x11]);
        assert_eq!(r.next_record(), Ok(Some(Record::Drop(2))));
        r.feed(&[0x1234_5678]);
        assert_eq!(r.next_record(), Err(BadRecord(0x1234_5678)));
    }
}
