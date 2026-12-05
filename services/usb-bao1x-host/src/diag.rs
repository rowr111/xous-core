//! The bus check: the BIO host and the fixture tested step by step, for
//! bring-up. Each step logs what it saw and PASS or FAIL, with a hint on
//! failure, and the first failure ends the check. It needs nothing above
//! the BIO programs: no enumeration, no driver.
//!
//! 1. The BIO programs answer (core 3 with a STATS record on FIFO3), and core 0's bit period matches its
//!    clock.
//! 2. With the device's power off, both lines are low.
//! 3. With it on, a pull-up shows a device and its speed (the check moves to that speed, as the host does).
//! 4. A bus reset, then the frames: SOFs at full speed, keep-alives at low.
//! 5. GET_DESCRIPTOR(device, 8) to address 0, each stage tried a few times.
//! 6. Core 3's statistics: what it decoded and how quickly (in step 5).
//!
//! Records core 3 sends that answer no transaction (strays: on the chip, a
//! few come after a bus reset) are logged as they come, and counted on the
//! line of the step they came in.

use std::fmt::Write;

use crate::bio::{Bio, BioError};
use crate::controller::Config;
use crate::link::{BioLink, Snapshot, bit_rate};
use crate::protocol::{CmdError, Line, RxPacket, XferOutcome, events, packet_flags};
use crate::usb::{self, pid};

/// The number of steps.
pub const STEPS: usize = 6;

/// How long to wait for a pull-up after the power comes on.
const ATTACH_MS: u32 = 3_000;
/// How often to look at the line meanwhile.
const POLL_MS: u32 = 10;
/// USB 2.0 section 7.1.7.3: an attach must last 100 ms.
const DEBOUNCE_MS: u32 = 100;
/// Long enough for a powered-off device to let go of its pull-up.
const POWER_OFF_MS: u32 = 300;
/// USB 2.0 section 7.1.7.5: 10 ms of reset recovery.
const RECOVERY_MS: u32 = 10;
/// Real bus time to count frames over, in microseconds.
const FRAMES_US: u32 = 3_000;
/// Tries per stage of the GET_DESCRIPTOR.
const TRIES: usize = 5;
/// The latest the CRC verdict may come and still allow the ACK in time.
const VERDICT_LIMIT_BITS: f32 = 9.5;
/// Snapshots of the BIO taken when core 3 has not sent what it should have,
/// and the time between them.
const SAMPLES: usize = 3;
const SAMPLE_GAP_MS: u32 = 1;

/// Where the cores' program counters go when the link can show them.
pub const PCS_LOGGED: &str = "the BIO server logs each core's program counter (DBG_Core0 to DBG_Core3): \
                              the byte address in bits 11:0, and 0x1000 set if the core trapped";

/// What the check saw: one line per step, and the tries of step 5.
#[derive(Clone, Debug, Default)]
pub struct Report {
    pub lines: Vec<String>,
    /// The step that failed (1 to [`STEPS`]), if one did.
    pub failed: Option<usize>,
}

impl Report {
    pub fn passed(&self) -> bool { self.failed.is_none() }

    /// The whole report, one line after another.
    pub fn text(&self) -> String { self.lines.join("\n") }

    fn info(&mut self, line: String) {
        log::info!("{line}");
        self.lines.push(line);
    }

    fn warn(&mut self, line: String) {
        log::warn!("{line}");
        self.lines.push(line);
    }
}

/// Why a step failed, and where to look.
struct Failure {
    saw: String,
    hint: &'static str,
}

impl Failure {
    fn new(saw: impl Into<String>, hint: &'static str) -> Self { Failure { saw: saw.into(), hint } }
}

impl From<BioError> for Failure {
    fn from(e: BioError) -> Self {
        Failure::new(
            e.to_string(),
            "core 0 stopped answering its commands: look for a panic on the hard serial port",
        )
    }
}

type Step = Result<String, Failure>;

/// One step of the check, as a method of `C`.
type StepFn<C> = fn(&mut C) -> Step;

/// Runs the bus check on the BIO, at the speed core 0 is clocked for, and
/// logs it as it goes. It leaves the device powered at the speed it found
/// ([`Bio::full_speed`]), with the frames stopped.
pub fn bus_check<L: BioLink>(bio: &mut Bio<L>, config: &Config) -> Report {
    let mut check = Check { bio, config, q8: 0, strays_before: 0, report: Report::default() };
    for (i, (name, step)) in Check::<L>::ORDER.into_iter().enumerate() {
        let n = i + 1;
        // Step 6 counts the strays of step 5 itself.
        let result = step(&mut check)
            .and_then(|saw| if n < STEPS { check.with_strays(saw).map_err(Failure::from) } else { Ok(saw) });
        match result {
            Ok(saw) => check.report.info(format!("bus check {n}/{STEPS}: {name}: {saw}: PASS")),
            Err(f) => {
                check.report.warn(format!("bus check {n}/{STEPS}: {name}: {}: FAIL", f.saw));
                check.report.warn(format!("    {}", f.hint));
                check.report.failed = Some(n);
                break;
            }
        }
    }
    // The host starts the frames again after its own reset.
    let _ = check.bio.sof(false);
    let mut report = check.report;
    let summary = match report.failed {
        None => format!("bus check: all {STEPS} steps passed"),
        Some(n) => format!("bus check: stopped at step {n} of {STEPS}"),
    };
    report.info(summary);
    report
}

struct Check<'a, L: BioLink> {
    bio: &'a mut Bio<L>,
    config: &'a Config,
    /// Core 0's bit period, in 1/256 cycle.
    q8: u32,
    /// The strays counted before step 5, which step 6 leaves out.
    strays_before: u32,
    report: Report,
}

impl<L: BioLink> Check<'_, L> {
    /// The steps, in order, with their names.
    const ORDER: [(&'static str, StepFn<Self>); STEPS] = [
        ("BIO programs", Self::programs),
        ("device power off", Self::power_off),
        ("device power on", Self::power_on),
        ("reset and frames", Self::frames),
        ("GET_DESCRIPTOR(8) to address 0", Self::get_descriptor),
        ("core 3", Self::core3),
    ];

    /// Lets `ms` milliseconds pass, as scaled by `Config::us_per_ms`.
    fn wait_ms(&mut self, ms: u32) {
        let us = self.config.us_per_ms.saturating_mul(ms);
        self.bio.wait_us(us);
    }

    fn line(&mut self) -> Result<Line, BioError> { Ok(self.bio.status()?.line()) }

    fn bit_period(&self) -> f32 { self.q8 as f32 / 256.0 }

    /// Takes the strays core 3 sent during a step and adds their number to
    /// what the step saw; each one is in the log just above.
    fn with_strays(&mut self, saw: String) -> Result<String, BioError> {
        Ok(match self.bio.take_strays()? {
            0 => saw,
            1 => format!("{saw}; 1 stray record from core 3"),
            n => format!("{saw}; {n} stray records from core 3"),
        })
    }

    /// Cycles of the BIO clock in bit times.
    fn bits(&self, cycles: u32) -> f32 {
        if self.q8 == 0 { 0.0 } else { cycles as f32 * 256.0 / self.q8 as f32 }
    }

    /// PINS and SPEED at the speed core 0 is clocked for, receive with echo
    /// off.
    fn start(&mut self, full_speed: bool) -> Result<(), BioError> {
        self.q8 = self.bio.start(&self.config.pins, full_speed)?;
        self.bio.rx(false, false)?;
        Ok(())
    }

    fn programs(&mut self) -> Step {
        let full = self.bio.full_speed();
        match self.start(full) {
            Ok(()) => {}
            Err(e @ BioError::NoReply(_)) => {
                return Err(Failure::new(
                    e.to_string(),
                    "the BIO programs are not running: look for an error claiming the BIO or loading the cores",
                ));
            }
            Err(e @ BioError::Version(_)) => {
                return Err(Failure::new(
                    e.to_string(),
                    "core 0 runs another build of usb_host: rebuild the image",
                ));
            }
            Err(e @ BioError::Refused { error: CmdError::BadPins, .. }) => {
                return Err(Failure::new(
                    e.to_string(),
                    "core 0 refused the pin map: D+ and D- must be on neighbouring BIO pins, and the four \
                     pins all different (Pins in protocol.rs)",
                ));
            }
            Err(e) => return Err(e.into()),
        }
        let speed = if full { "full" } else { "low" };
        let period = self.bit_period();
        let saw = match self.bio.link().bio_clock_hz() {
            None => format!("{speed} speed, bit period {period:.3} cycles"),
            Some(hz) => {
                let expected = hz as f32 / bit_rate(full) as f32;
                let saw = format!("{speed} speed, bit period {period:.3} cycles (expected {expected:.3})");
                if (period - expected).abs() > expected / 100.0 {
                    return Err(Failure::new(
                        saw,
                        "core 0's clock divider is wrong for the BIO clock: nothing on the bus will work until it \
                         is right",
                    ));
                }
                saw
            }
        };
        // Core 3 answers only on FIFO3, which nothing before step 5 uses: a
        // STATS record shows that what it sends reaches the host.
        match self.bio.stats() {
            Ok(_) => Ok(format!("{saw}; core 3 reports on FIFO3")),
            Err(BioError::NoAnswer) => {
                let hint = self.unreported();
                Err(Failure::new(format!("{saw}; no STATS record from core 3"), hint))
            }
            Err(e) => Err(e.into()),
        }
    }

    fn power_off(&mut self) -> Step {
        self.bio.power(false)?;
        self.wait_ms(POWER_OFF_MS);
        let line = self.line()?;
        match line {
            Line::Se0 => Ok("both lines low".into()),
            Line::DPlus | Line::DMinus => Err(Failure::new(
                format!("{} high with the device off", if line == Line::DPlus { "D+" } else { "D-" }),
                "something pulls a line up while the device is off: the power switch may work the other way \
                 round (pwr_on_high), or the device is powered from elsewhere",
            )),
            Line::Se1 => Err(Failure::new(
                "both lines high",
                "either the buffers drive the bus while the BIO should listen (DIR the wrong way round: \
                 dir_drive_high), or the lines read inverted (PINS bit 22, inputs_inverted, must match the \
                 BIO's i_inv); or D+ and D- are not wired to PC2 and PC1",
            )),
        }
    }

    /// Waits for a pull-up that lasts the debounce time. Returns the line
    /// and how long it took, in (scaled) milliseconds.
    fn wait_attach(&mut self) -> Result<Option<(Line, u32)>, BioError> {
        let mut waited = 0;
        while waited < ATTACH_MS {
            let line = self.line()?;
            if line != Line::Se0 {
                self.wait_ms(DEBOUNCE_MS);
                if self.line()? == line {
                    return Ok(Some((line, waited)));
                }
            }
            self.wait_ms(POLL_MS);
            waited += POLL_MS;
        }
        Ok(None)
    }

    fn power_on(&mut self) -> Step {
        self.bio.power(true)?;
        let Some((line, ms)) = self.wait_attach()? else {
            return Err(Failure::new(
                format!("no pull-up within {} s", ATTACH_MS / 1_000),
                "no device attached, or it has no power (VBUS on ch4), or the buffers are not in receive \
                 while the bus is idle (DIR on ch3, dir_drive_high); plug one in and run `usbhost check` again",
            ));
        };
        let full = match line {
            Line::DPlus => true,
            Line::DMinus => false,
            Line::Se0 | Line::Se1 => {
                return Err(Failure::new(
                    "both lines high with the device on",
                    "not a USB state: D+ and D- may be shorted together or wired to the wrong pins",
                ));
            }
        };
        let which = if full { "D+ high: a full speed device" } else { "D- high: a low speed device" };
        if full == self.bio.full_speed() {
            return Ok(format!("{which}, after {ms} ms"));
        }
        // The device's speed: core 0's clock, PINS (which turns the power
        // off) and SPEED, then the power again.
        let speed = if full { "full" } else { "low" };
        if !self.bio.link().set_bit_clock(full) {
            return Err(Failure::new(
                format!("{which}, but core 0's clock cannot change to {speed} speed"),
                "the link cannot set core 0's clock",
            ));
        }
        self.start(full)?;
        self.bio.power(true)?;
        match self.wait_attach()? {
            Some((again, ms2)) if again == line => Ok(format!(
                "{which}, after {ms} ms; now at {speed} speed, bit period {:.3} cycles; attached again after {ms2} ms",
                self.bit_period()
            )),
            _ => Err(Failure::new(
                format!("{which}; at {speed} speed it did not attach again"),
                "the device did not come back after the power cycle that goes with the change of speed",
            )),
        }
    }

    fn frames(&mut self) -> Step {
        let want = if self.bio.full_speed() { Line::DPlus } else { Line::DMinus };
        self.bio.reset(self.config.reset_us)?;
        self.bio.sof(true)?;
        self.wait_ms(RECOVERY_MS);
        let first = self.bio.status()?;
        self.bio.wait_us(FRAMES_US);
        let then = self.bio.status()?;
        let frames = then.frame.wrapping_sub(first.frame) & 0x7FF;
        let expected = FRAMES_US / 1_000;
        let saw = format!("frame {} -> {} in {} ms", first.frame, then.frame, expected);
        if !(expected - 1..=expected + 1).contains(&u32::from(frames)) {
            return Err(Failure::new(
                saw,
                "core 0's frame timer is not running at 1 ms: the SOFs (keep-alives at low speed) are off \
                 or its clock is wrong",
            ));
        }
        if then.line() != want {
            return Err(Failure::new(
                format!("{saw}, but the line is {:?} after the reset", then.line()),
                "the device let go of its pull-up during the reset, or the BIO still drives the bus (DIR)",
            ));
        }
        Ok(saw)
    }

    /// One transaction and the answer core 3 reported, if one started.
    fn exchange(
        &mut self,
        packets: &[&[u8]],
        max_payload: usize,
    ) -> Result<(XferOutcome, Option<RxPacket>), BioError> {
        let (outcome, _) = self.bio.xfer(packets, max_payload)?;
        let answer = if outcome == XferOutcome::Timeout { None } else { self.bio.answer()? };
        Ok((outcome, answer))
    }

    /// Tries one stage of a control transfer until `good` accepts the
    /// answer, logging each try. NAKs count as tries.
    fn stage(
        &mut self,
        name: &str,
        packets: &[&[u8]],
        max_payload: usize,
        good: impl Fn(XferOutcome, &RxPacket) -> bool,
    ) -> Result<Option<RxPacket>, Failure> {
        let mut seen = Seen::default();
        for t in 1..=TRIES {
            let (outcome, answer) = self.exchange(packets, max_payload)?;
            let what = describe(outcome, answer.as_ref());
            self.report.info(format!("    try {t}: {name} -> {what}"));
            match answer {
                Some(p) if good(outcome, &p) => return Ok(Some(p)),
                Some(p) => seen.answer(&p),
                None => {
                    seen.outcome(outcome);
                    // The BIO right after the first answer core 3 decoded
                    // but did not report says the most about why.
                    if seen.unreported > 0 && seen.unreported_hint.is_none() {
                        seen.unreported_hint = Some(self.unreported());
                    }
                }
            }
        }
        Err(seen.failure(name))
    }

    /// Core 3 has not sent something it should have: an answer it decoded,
    /// or a STATS record. Logs what the host can see of the BIO and returns
    /// the hint that fits it.
    fn unreported(&mut self) -> &'static str {
        let gap_us = self.config.us_per_ms.saturating_mul(SAMPLE_GAP_MS);
        let (samples, pcs_logged) = look(self.bio, gap_us);
        for s in &samples {
            self.report.info(format!("    BIO: {}", describe_snapshot(s)));
        }
        if pcs_logged {
            self.report.info(format!("    {PCS_LOGGED}"));
        }
        explain(&samples)
    }

    fn get_descriptor(&mut self) -> Step {
        // From here on core 3's worst cases, which step 6 judges, are this
        // step's own: strays from before (after the reset) are left out.
        self.bio.stats()?;
        self.strays_before = self.bio.counters().strays;
        let setup = [0x80, 0x06, 0x00, 0x01, 0x00, 0x00, 0x08, 0x00];
        let token = usb::token(pid::SETUP, 0, 0);
        let data = usb::data(pid::DATA0, &setup);
        let handshake = |want: u8| {
            move |o: XferOutcome, p: &RxPacket| o == XferOutcome::Answer && p.is_clean() && p.pid == want
        };
        self.stage("SETUP", &[&token, &data], 0, handshake(pid::ACK))?;
        let token = usb::token(pid::IN, 0, 0);
        let got = self
            .stage("IN", &[&token], 8, |o, p| o == XferOutcome::Ack && p.is_clean() && p.pid == pid::DATA1)?;
        let descriptor = got.map(|p| p.payload().to_vec()).unwrap_or_default();
        // The status stage: an empty DATA1 the device ACKs.
        let token = usb::token(pid::OUT, 0, 0);
        let data = usb::data(pid::DATA1, &[]);
        self.stage("status OUT", &[&token, &data], 0, handshake(pid::ACK))?;
        let bytes = hex(&descriptor);
        if descriptor.len() != 8 || descriptor[1] != 1 {
            return Err(Failure::new(
                format!("got {bytes}, not the start of a device descriptor"),
                "the device answered, but not with its descriptor: look at the log at Debug level",
            ));
        }
        Ok(format!(
            "got {bytes}: USB {:x}.{:02x}, control packets up to {} bytes",
            descriptor[3], descriptor[2], descriptor[7]
        ))
    }

    fn core3(&mut self) -> Step {
        let stats = self.bio.stats()?;
        let counters = self.bio.counters();
        let strays = counters.strays - self.strays_before;
        let verdict = self.bits(stats.done);
        let saw = format!(
            "{} packets, CRC verdict at most {verdict:.1} bits after the SE0, first transition read at most \
             {:.1} bits late, {} dropped, {} stray",
            stats.packets,
            self.bits(stats.sop_lag),
            stats.dropped + counters.dropped,
            strays
        );
        if stats.dropped + counters.dropped != 0 {
            return Err(Failure::new(saw, "core 3 fell behind and dropped packets"));
        }
        if verdict > VERDICT_LIMIT_BITS {
            return Err(Failure::new(saw, late_hint(strays)));
        }
        Ok(saw)
    }
}

/// The hint for a CRC verdict too late for the ACK, given the strays that
/// came in step 5.
fn late_hint(strays: u32) -> &'static str {
    if strays > 0 {
        "core 3 times the strays as packets too, and they may be what came late: the log above has each of \
         them, with its stamp (BIO clock cycles)"
    } else {
        "core 3's CRC verdict comes too late for the ACK: is the BIO clock lower than 700 MHz?"
    }
}

/// What the tries of one stage got, to say what went wrong.
#[derive(Default)]
struct Seen {
    timeouts: usize,
    broken: usize,
    unfinished: usize,
    naks: usize,
    stalls: usize,
    other: usize,
    /// Answers core 3 decoded (core 0 went on) but never reported.
    unreported: usize,
    /// The hint that fits what the BIO looked like after the first of them.
    unreported_hint: Option<&'static str>,
}

impl Seen {
    fn outcome(&mut self, outcome: XferOutcome) {
        match outcome {
            XferOutcome::Timeout => self.timeouts += 1,
            XferOutcome::NoEnd => self.unfinished += 1,
            XferOutcome::Ack | XferOutcome::Answer => self.unreported += 1,
        }
    }

    fn answer(&mut self, p: &RxPacket) {
        if !p.is_clean() {
            self.broken += 1;
        } else if p.pid == pid::NAK {
            self.naks += 1;
        } else if p.pid == pid::STALL {
            self.stalls += 1;
        } else {
            self.other += 1;
        }
    }

    fn failure(&self, stage: &str) -> Failure {
        let hint = if let Some(hint) = self.unreported_hint {
            hint
        } else if self.timeouts == TRIES {
            "no answer at all: check that DIR (ch3) goes high right after the host's EOP, that the packets \
             reach the device (scope), that D+ and D- are not swapped (the device then shows the other \
             speed's pull-up in step 3), and the edge cores' clock (BRINGUP.md, \"What differs\")"
        } else if self.broken + self.unfinished > 0 {
            "answers come back broken: compare the bit period with the BIO clock, and measure the delay \
             between D+ and D- (BRINGUP.md, T6)"
        } else if self.naks > 0 {
            "the device keeps answering NAK"
        } else if self.stalls > 0 {
            "the device refuses the request (STALL)"
        } else {
            "the answers are not the ones this stage needs: look at the log at Debug level"
        };
        Failure::new(
            format!(
                "{stage}: {} tries, {} without an answer, {} broken, {} unfinished, {} NAK, {} STALL, {} other, \
                 {} not reported by core 3",
                TRIES,
                self.timeouts,
                self.broken,
                self.unfinished,
                self.naks,
                self.stalls,
                self.other,
                self.unreported
            ),
            hint,
        )
    }
}

/// What the host can see of the BIO: three snapshots `gap_us` apart (none if
/// the link cannot take them), with each core's program counter logged if
/// the link can. Returns the snapshots and whether the program counters
/// were logged ([`PCS_LOGGED`] says where).
pub fn look<L: BioLink>(bio: &mut Bio<L>, gap_us: u32) -> (Vec<Snapshot>, bool) {
    let mut samples = Vec::with_capacity(SAMPLES);
    for i in 0..SAMPLES {
        if i > 0 {
            bio.wait_us(gap_us);
        }
        match bio.link().snapshot() {
            Some(s) => samples.push(s),
            None => break,
        }
    }
    let pcs_logged = bio.link().log_cores();
    (samples, pcs_logged)
}

/// A snapshot as the log shows it: the FIFO levels, then the event bits the
/// programs use, in bit order (BRINGUP.md says what they mean).
pub fn describe_snapshot(s: &Snapshot) -> String {
    use events::*;
    let yes = |bit: u32| if s.events & bit != 0 { "yes" } else { "no" };
    let [l0, l1, l2, l3] = s.levels;
    format!(
        "FIFO levels {l0} {l1} {l2} {l3}; TX {}, STATS asked {}, AWAIT {}, FIFO1 room {}, edges waiting {}, \
         FIFO3 room {}; bit time {:.2} cycles; event bits {:#010x}",
        yes(TX),
        yes(STATS),
        yes(AWAIT),
        yes(REPLY_ROOM),
        yes(EDGES),
        yes(RECORD_ROOM),
        ((s.events >> BIT_TIME_SHIFT) & BIT_TIME_MASK) as f32 / 4.0,
        s.events
    )
}

/// The hint that fits what the snapshots show when core 3 has not sent what
/// it should have; without snapshots, a general one.
fn explain(samples: &[Snapshot]) -> &'static str {
    use events::*;
    if samples.is_empty() {
        "core 3 sent nothing on FIFO3; on the chip the check shows the FIFO levels and event bits here, which \
         BRINGUP.md explains"
    } else if samples.iter().all(|s| s.levels[2] > 0 || s.events & EDGES != 0) {
        // Between packets FIFO2 is empty almost all of the time.
        "edge records keep coming, so core 3 never gets back to sending: cores 1 and 2 may not be clocked by \
         their pins (the use_extclk bits in SFR_EXTCLOCK), or something toggles D+ or D- all the time (a scope \
         shows it)"
    } else if samples.iter().any(|s| s.levels[3] > 0) {
        "records wait in FIFO3: core 3 sends, but later than the host waits for an answer (200 bit times)"
    } else if samples.iter().all(|s| s.events & RECORD_ROOM == 0) {
        "FIFO3 is empty, but its room event (bit 30) is off: the FIFO3 event trigger (level 7 or less) does \
         not work, so core 3 holds back everything it decodes"
    } else {
        "core 3 could send but does not: it is stuck or has trapped; the BIO server's DBG_Core3 line gives its \
         program counter"
    }
}

/// An answer as the log shows it: its PID and bytes, and its errors.
fn describe(outcome: XferOutcome, answer: Option<&RxPacket>) -> String {
    let Some(p) = answer else {
        return match outcome {
            XferOutcome::Timeout => "no answer".into(),
            XferOutcome::NoEnd => "an answer that never ended".into(),
            XferOutcome::Ack | XferOutcome::Answer => "an answer core 3 did not report".into(),
        };
    };
    let name = match p.pid {
        pid::ACK => "ACK".to_string(),
        pid::NAK => "NAK".to_string(),
        pid::STALL => "STALL".to_string(),
        pid::DATA0 => "DATA0".to_string(),
        pid::DATA1 => "DATA1".to_string(),
        other => format!("PID {other:02x}"),
    };
    let mut s = if p.bytes.is_empty() {
        "a packet with no whole byte".to_string()
    } else {
        let unit = if p.length == 1 { "byte" } else { "bytes" };
        format!("{name} ({} {unit}: {})", p.length, hex(&p.bytes))
    };
    let errors = flag_names(p.flags);
    if !errors.is_empty() {
        write!(s, ", broken: {errors}").ok();
    }
    if outcome == XferOutcome::Ack {
        s.push_str(", ACKed");
    }
    s
}

/// The error flags core 3 set on a packet.
fn flag_names(flags: u16) -> String {
    use packet_flags as pf;
    let names = [
        (pf::CRC, "CRC"),
        (pf::STUFF, "bit stuffing"),
        (pf::ALIGN, "not whole bytes"),
        (pf::PID, "bad PID"),
        (pf::LEN, "wrong length"),
        (pf::LONG, "too long"),
        (pf::NO_EOP, "no EOP"),
        (pf::SYNC, "bad SYNC"),
    ];
    names.iter().filter(|(bit, _)| flags & bit != 0).map(|(_, n)| *n).collect::<Vec<_>>().join(", ")
}

fn hex(bytes: &[u8]) -> String { bytes.iter().map(|b| format!("{b:02x}")).collect::<Vec<_>>().join(" ") }

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn flags_and_bytes() {
        assert_eq!(flag_names(packet_flags::RESP), "");
        assert_eq!(flag_names(packet_flags::CRC | packet_flags::NO_EOP), "CRC, no EOP");
        assert_eq!(hex(&[0x12, 0x01, 0x00]), "12 01 00");
    }

    #[test]
    fn answers() {
        let packet = |flags, pid, bytes: &[u8]| RxPacket {
            flags,
            length: bytes.len(),
            pid,
            stamp: 0,
            bytes: bytes.to_vec(),
        };
        assert_eq!(describe(XferOutcome::Timeout, None), "no answer");
        assert_eq!(describe(XferOutcome::Answer, Some(&packet(0, pid::ACK, &[0xd2]))), "ACK (1 byte: d2)");
        assert_eq!(
            describe(XferOutcome::Answer, Some(&packet(packet_flags::SYNC, 0, &[]))),
            "a packet with no whole byte, broken: bad SYNC"
        );
        assert_eq!(
            describe(XferOutcome::Ack, Some(&packet(0, pid::DATA1, &[0x4b, 0x00, 0x00]))),
            "DATA1 (3 bytes: 4b 00 00), ACKed"
        );
    }

    #[test]
    fn hints() {
        let none = Seen { timeouts: TRIES, ..Seen::default() };
        assert!(none.failure("SETUP").hint.starts_with("no answer"));
        let broken = Seen { timeouts: 2, broken: 3, ..Seen::default() };
        assert!(broken.failure("IN").hint.starts_with("answers come back broken"));
        assert!(broken.failure("IN").saw.contains("3 broken"));
        // What the BIO showed after an unreported answer comes before the rest.
        let lost = Seen { timeouts: 1, unreported: 4, unreported_hint: Some("look here"), ..Seen::default() };
        assert_eq!(lost.failure("SETUP").hint, "look here");
        assert!(lost.failure("SETUP").saw.ends_with("0 other, 4 not reported by core 3"));
        // A late verdict with strays about: they come first.
        assert!(late_hint(0).contains("700 MHz"));
        assert!(late_hint(6).starts_with("core 3 times the strays"));
    }

    #[test]
    fn snapshots() {
        let s = Snapshot {
            levels: [0, 1, 0, 8],
            events: events::TX | events::REPLY_ROOM | 233 << events::BIT_TIME_SHIFT,
        };
        assert_eq!(
            describe_snapshot(&s),
            "FIFO levels 0 1 0 8; TX yes, STATS asked no, AWAIT no, FIFO1 room yes, edges waiting no, FIFO3 room \
             no; bit time 58.25 cycles; event bits 0x04021d20"
        );
    }

    #[test]
    fn explanations() {
        use events::*;
        let quiet = Snapshot { levels: [0; 4], events: REPLY_ROOM | RECORD_ROOM };
        let edges = Snapshot { levels: [0, 0, 2, 0], events: REPLY_ROOM | RECORD_ROOM | EDGES };
        let waiting = Snapshot { levels: [0, 0, 0, 3], ..quiet };
        let no_room = Snapshot { levels: [0; 4], events: REPLY_ROOM };
        assert!(explain(&[]).starts_with("core 3 sent nothing on FIFO3"));
        assert!(explain(&[edges; 3]).starts_with("edge records keep coming"));
        // On the chip that was the edge cores' clock: it comes first.
        assert!(explain(&[edges; 3]).contains("SFR_EXTCLOCK"));
        // One look at an empty FIFO2 rules out a flood.
        assert!(explain(&[edges, quiet, edges]).starts_with("core 3 could send"));
        assert!(explain(&[quiet, waiting, quiet]).starts_with("records wait in FIFO3"));
        assert!(explain(&[no_room; 3]).starts_with("FIFO3 is empty, but its room event"));
        assert!(explain(&[quiet; 3]).starts_with("core 3 could send"));
    }
}
