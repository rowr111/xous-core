//! The host CPU's side of core 0's command protocol, and the answers core 3
//! reports on FIFO3.

use std::collections::VecDeque;
use std::fmt;

use crate::link::BioLink;
use crate::protocol::{
    self, CMD_FIFO, CmdError, FIFO_DEPTH, Op, PROTOCOL_VERSION, Pins, REPLY_FIFO, RX_FIFO, Record,
    RecordReader, Reply, RxPacket, RxStats, Status, XferOutcome, packet_flags,
};

/// What went wrong talking to the BIO programs themselves (as opposed to
/// the USB device).
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum BioError {
    /// Core 0 refused a command.
    Refused { op: u8, error: CmdError },
    /// No reply came within the time allowed.
    NoReply(Op),
    /// A reply to some other command, or a word that is not a reply.
    Unexpected { op: Op, word: u32 },
    /// Core 0 speaks another version of the protocol.
    Version(u32),
    /// FIFO3 had a word that does not start a record.
    BadRecord(u32),
    /// Core 3 reported no answer to a transaction that had one.
    NoAnswer,
}

impl fmt::Display for BioError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Refused { op, error } => write!(f, "core 0 refused opcode {op}: {error:?}"),
            Self::NoReply(op) => write!(f, "no reply from core 0 to {op:?}"),
            Self::Unexpected { op, word } => write!(f, "reply 0x{word:08x} to {op:?}"),
            Self::Version(v) => write!(f, "core 0 speaks protocol version {v}, not {PROTOCOL_VERSION}"),
            Self::BadRecord(w) => write!(f, "FIFO3 word 0x{w:08x} does not start a record"),
            Self::NoAnswer => write!(f, "core 3 reported no answer"),
        }
    }
}

impl std::error::Error for BioError {}

/// What happened on the bus, for tests and for the log.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct Counters {
    /// XFER outcomes.
    pub acks: u32,
    pub answers: u32,
    pub timeouts: u32,
    pub no_ends: u32,
    /// Packets core 3 reported that answered no transaction of ours.
    pub strays: u32,
    /// Packets core 3 dropped for want of room (from DROP records).
    pub dropped: u32,
}

/// The BIO USB host programs, seen from the host CPU.
pub struct Bio<L: BioLink> {
    link: L,
    /// How long to let pass between looks at a FIFO.
    poll_us: u32,
    full_speed: bool,
    reader: RecordReader,
    records: VecDeque<Record>,
    counters: Counters,
}

impl<L: BioLink> Bio<L> {
    pub fn new(link: L) -> Self {
        Bio {
            link,
            poll_us: 20,
            full_speed: true,
            reader: RecordReader::default(),
            records: VecDeque::new(),
            counters: Counters::default(),
        }
    }

    pub fn link(&mut self) -> &mut L {
        &mut self.link
    }

    /// Gives the link back, for another `Bio` (a host controller) to use.
    pub fn into_link(self) -> L {
        self.link
    }

    pub fn counters(&self) -> Counters {
        self.counters
    }

    pub fn full_speed(&self) -> bool {
        self.full_speed
    }

    /// One bit time, in microseconds.
    pub fn bit_us(&self) -> f32 {
        if self.full_speed { 1.0 / 12.0 } else { 1.0 / 1.5 }
    }

    pub fn wait_us(&mut self, us: u32) {
        self.link.wait_us(us);
    }

    /// Writes command words, never more than FIFO0 has room for.
    fn push(&mut self, mut words: &[u32]) {
        while !words.is_empty() {
            let room = FIFO_DEPTH.saturating_sub(self.link.level(CMD_FIFO));
            if room == 0 {
                self.link.wait_us(self.poll_us);
                continue;
            }
            let n = room.min(words.len());
            self.link.write(CMD_FIFO, &words[..n]);
            words = &words[n..];
        }
    }

    /// Sends a command (or a burst) and returns the payload of its reply.
    pub fn command(&mut self, op: Op, words: &[u32], timeout_us: u32) -> Result<u32, BioError> {
        self.push(words);
        let mut waited = 0;
        while self.link.level(REPLY_FIFO) == 0 {
            if waited >= timeout_us {
                return Err(BioError::NoReply(op));
            }
            self.link.wait_us(self.poll_us);
            waited += self.poll_us;
        }
        let mut w = [0u32];
        self.link.read(REPLY_FIFO, &mut w);
        match Reply::parse(w[0]) {
            Some(Reply::Done { op: got, payload }) if got == op as u8 => Ok(payload),
            Some(Reply::Error { op, error }) => Err(BioError::Refused { op, error }),
            _ => Err(BioError::Unexpected { op, word: w[0] }),
        }
    }

    /// Sets the pins and the speed: PINS, then SPEED, which times core 0's
    /// bit clock (set up beforehand, by whoever loaded the programs).
    /// Returns the bit period core 0 measured, in 1/256 cycle.
    pub fn start(&mut self, pins: &Pins, full_speed: bool) -> Result<u32, BioError> {
        let version = self.command(Op::Pins, &[pins.word()], 2_000)?;
        if version != PROTOCOL_VERSION {
            return Err(BioError::Version(version));
        }
        self.speed(full_speed)
    }

    /// SPEED alone: times core 0's bit clock, which must already be set for
    /// this speed. Restarts the frame timer and releases the bus. Returns the
    /// bit period core 0 measured, in 1/256 cycle.
    pub fn speed(&mut self, full_speed: bool) -> Result<u32, BioError> {
        self.full_speed = full_speed;
        self.poll_us = if full_speed { 5 } else { 20 };
        // SPEED times 1024 quanta: 85 us at full speed, 683 us at low speed.
        self.command(Op::Speed, &[Op::Speed.word(u32::from(full_speed))], 5_000)
    }

    pub fn power(&mut self, on: bool) -> Result<(), BioError> {
        self.command(Op::Power, &[Op::Power.word(u32::from(on))], 2_000).map(drop)
    }

    /// SOF (full speed) or keep-alive (low speed) every frame.
    pub fn sof(&mut self, on: bool) -> Result<(), BioError> {
        self.command(Op::Sof, &[Op::Sof.word(u32::from(on))], 2_000).map(drop)
    }

    /// Drives a bus reset for `us` microseconds; returns when it is over.
    pub fn reset(&mut self, us: u32) -> Result<(), BioError> {
        let bits = (us as f32 / self.bit_us()) as u32;
        self.command(Op::Reset, &[Op::Reset.word(bits)], us + 2_000).map(drop)
    }

    pub fn status(&mut self) -> Result<Status, BioError> {
        self.command(Op::Status, &[Op::Status.word(0)], 2_000).map(Status::from_payload)
    }

    /// Echo (report the BIO's own packets too) on or off, and optionally a
    /// STATS record from core 3. Returns the shared event bits.
    pub fn rx(&mut self, echo: bool, stats: bool) -> Result<u32, BioError> {
        self.command(Op::Rx, &[Op::Rx.word(u32::from(echo) | u32::from(stats) << 1)], 2_000)
    }

    /// One transaction: the packets go out as one burst, and core 0 waits
    /// for the device's answer, which it ACKs if it is good DATA. Returns
    /// how it went and the frame it went out in. The answer itself comes
    /// from [`Bio::answer`].
    pub fn xfer(&mut self, packets: &[&[u8]], max_payload: usize) -> Result<(XferOutcome, u16), BioError> {
        let words = protocol::burst(packets, protocol::answer_reserve(max_payload), true);
        // A burst waits for the next frame if it does not fit in this one.
        let r = self.command(Op::Xfer, &words, 3_000)?;
        let outcome = XferOutcome::from_payload(r);
        match outcome {
            XferOutcome::Ack => self.counters.acks += 1,
            XferOutcome::Answer => self.counters.answers += 1,
            XferOutcome::Timeout => self.counters.timeouts += 1,
            XferOutcome::NoEnd => self.counters.no_ends += 1,
        }
        Ok((outcome, (r & 0x7FF) as u16))
    }

    /// Moves what is on FIFO3 into the record queue.
    fn collect(&mut self) -> Result<bool, BioError> {
        let n = self.link.level(RX_FIFO);
        if n == 0 {
            return Ok(false);
        }
        let mut words = vec![0u32; n];
        self.link.read(RX_FIFO, &mut words);
        self.reader.feed(&words);
        while let Some(r) = self.reader.next_record().map_err(|e| BioError::BadRecord(e.0))? {
            self.records.push_back(r);
        }
        Ok(true)
    }

    /// The answer to the last transaction: the next packet core 3 flagged
    /// RESP. Core 3 holds a packet back until the bus has been quiet for 12
    /// bit times, so it may take a little while. Returns None if none came
    /// within 200 bit times.
    pub fn answer(&mut self) -> Result<Option<RxPacket>, BioError> {
        let limit = (200.0 * self.bit_us()) as u32;
        let mut waited = 0;
        loop {
            while let Some(r) = self.records.pop_front() {
                match r {
                    Record::Packet(p) if p.flags & packet_flags::RESP != 0 => return Ok(Some(p)),
                    other => self.stray(other),
                }
            }
            if self.collect()? {
                continue;
            }
            if waited >= limit {
                return Ok(None);
            }
            self.link.wait_us(self.poll_us);
            waited += self.poll_us;
        }
    }

    /// A record that is not the answer the host waits for: logged, and
    /// counted.
    fn stray(&mut self, r: Record) {
        match r {
            Record::Drop(n) => {
                log::warn!("core 3 dropped {n} packet(s)");
                self.counters.dropped += n;
            }
            other => {
                log::warn!("core 3 reported {other:?}, which answers nothing");
                self.counters.strays += 1;
            }
        }
    }

    /// Takes what core 3 has reported between transactions, where nothing
    /// is an answer: each record is logged and counted as a stray. Waits as
    /// long as an answer may take, so that a packet core 3 still holds back
    /// is taken too. Returns how many strays there were.
    pub fn take_strays(&mut self) -> Result<u32, BioError> {
        let before = self.counters.strays;
        let limit = (200.0 * self.bit_us()) as u32;
        let mut waited = 0;
        loop {
            while let Some(r) = self.records.pop_front() {
                self.stray(r);
            }
            if self.collect()? {
                continue;
            }
            if waited >= limit {
                return Ok(self.counters.strays - before);
            }
            self.link.wait_us(self.poll_us);
            waited += self.poll_us;
        }
    }

    /// Core 3's worst-case timings since the last time.
    pub fn stats(&mut self) -> Result<RxStats, BioError> {
        self.rx(false, true)?;
        let mut waited = 0;
        loop {
            if let Some(i) = self.records.iter().position(|r| matches!(r, Record::Stats(_))) {
                if let Some(Record::Stats(s)) = self.records.remove(i) {
                    return Ok(s);
                }
            }
            if self.collect()? {
                continue;
            }
            if waited >= 3_000 {
                return Err(BioError::NoAnswer);
            }
            self.link.wait_us(self.poll_us);
            waited += self.poll_us;
        }
    }
}
