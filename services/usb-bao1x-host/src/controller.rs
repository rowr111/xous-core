//! cotton-usb-host's view of the BIO: a host controller in which every
//! transaction is one XFER. Core 0 sends the token (and DATA), waits for the
//! device's answer and ACKs good data itself; the transfer logic here (data
//! toggles, retries, NAKs, the stages of a control transfer, the pacing of
//! interrupt polls) runs on the host CPU, which has a whole frame for it.
//!
//! All of it runs on one thread: the controller and the streams it hands out
//! share the BIO through an `Rc<RefCell<..>>`, and every operation finishes
//! before its future first returns, so a borrow never spans an await. The
//! streams poll the BIO and, when there is nothing yet, ask to be polled
//! again; a blocking executor such as `futures::executor::block_on` drives
//! them.

use std::cell::{Cell, RefCell};
use std::pin::Pin;
use std::rc::Rc;
use std::task::{Context, Poll};

use cotton_usb_host::host_controller::{
    DataPhase, DeviceStatus, HostController, InterruptPacket, TransferExtras, TransferType, UsbError,
    UsbSpeed,
};
use cotton_usb_host::wire::SetupPacket;
use futures::Stream;

use crate::bio::{Bio, BioError, Counters};
use crate::link::BioLink;
use crate::protocol::{Line, Pins, XferOutcome, status_flags};
use crate::usb::{self, pid};

/// Settings that differ between the chip and the simulator.
#[derive(Clone, Debug)]
pub struct Config {
    pub pins: Pins,
    /// The speed core 0's bit clock is set up for at the start. When a
    /// device of the other speed is attached, the host changes speed if the
    /// link can change core 0's clock ([`BioLink::set_bit_clock`]);
    /// otherwise the device is logged and not reported, as core 0 cannot
    /// talk to it.
    pub full_speed: bool,
    /// The length of a bus reset; USB 2.0 section 7.1.7.5 asks a root port
    /// for at least 50 ms (10 ms is the least for a hub's port).
    pub reset_us: u32,
    /// The microseconds that pass for each millisecond the stack asks to
    /// wait: 1000 on the chip, less in a simulator, where time is dear.
    pub us_per_ms: u32,
    /// How long a device may keep one control transaction waiting with
    /// NAKs, in milliseconds of bus time (frames). USB 2.0 section 9.2.6.4
    /// gives a standard request 5 s.
    pub control_nak_ms: u32,
    /// The same for a bulk transaction, which may wait on the device's
    /// medium: a flash stick NAKed its first READ CAPACITY for 262 ms.
    pub bulk_nak_ms: u32,
    /// Poll interrupt endpoints at least this often, in frames, whatever
    /// the driver asks for.
    pub max_interval_frames: Option<u16>,
}

impl Config {
    /// The Dabao fixture with the spec's timing.
    pub fn new(full_speed: bool) -> Self {
        Config {
            pins: Pins::DABAO,
            full_speed,
            reset_us: 50_000,
            us_per_ms: 1_000,
            control_nak_ms: 5_000,
            bulk_nak_ms: 30_000,
            max_interval_frames: None,
        }
    }
}

/// Transaction errors (no answer, or a broken one) that end a transfer:
/// the "three strikes" of USB 2.0 section 5.x and OHCI's error counter.
const MAX_ERRORS: u32 = 3;
/// How long a change on the bus must last before it counts (USB 2.0
/// section 7.1.7.3 asks for 100 ms after an attach).
const DEBOUNCE_MS: u32 = 100;
/// How often to look for a device coming or going.
const DETECT_POLL_MS: u32 = 10;

/// What the transfers did beyond the XFER outcomes, for tests and the log.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct TransferCounters {
    pub naks: u32,
    /// Transactions tried again after no answer or a broken one.
    pub retries: u32,
    /// DATA packets with the previous toggle: the device sent the last one
    /// again because our ACK got lost. The BIO ACKed it again; the data goes.
    pub duplicates: u32,
}

/// cotton's name for a USB error, as cotton derives `Debug` only with its
/// `std` feature (which also brings in its mocking library).
pub fn usb_error_name(e: UsbError) -> &'static str {
    match e {
        UsbError::Stall => "stall",
        UsbError::Timeout => "timeout",
        UsbError::Overflow => "overflow",
        UsbError::BitStuffError => "bit stuffing error",
        UsbError::CrcError => "CRC error",
        UsbError::DataSeqError => "data toggle error",
        UsbError::BufferTooSmall => "buffer too small",
        UsbError::AllPipesInUse => "all pipes in use",
        UsbError::ProtocolError => "protocol error",
        UsbError::TooManyDevices => "too many devices",
        UsbError::NoSuchEndpoint => "no such endpoint",
        _ => "USB error",
    }
}

/// The answer to one transaction, as the transfer logic sees it.
enum Answer {
    Data {
        toggle: bool,
        payload: Vec<u8>,
    },
    Ack,
    Nak,
    Stall,
    /// No answer, or a broken one: worth trying again.
    Error(UsbError),
}

/// What to do after one transaction.
enum Step<T> {
    Done(T),
    Fail(UsbError),
    Nak,
    Duplicate,
    Error(UsbError),
}

/// How the tries of one transaction are going: the errors in a row, and how
/// long the device has kept it waiting, from the frames the tries went out
/// in (core 0's frame timer runs whether or not SOFs are on).
struct Tries {
    limit_ms: u32,
    last_frame: Option<u16>,
    waited_ms: u32,
    errors: u32,
}

impl Tries {
    fn new(limit_ms: u32) -> Self {
        Tries { limit_ms, last_frame: None, waited_ms: 0, errors: 0 }
    }

    /// A try went out in `frame` (frame numbers wrap at 2048, and tries
    /// are far less than 2 s apart).
    fn went_out(&mut self, frame: u16) {
        if let Some(last) = self.last_frame {
            self.waited_ms += u32::from(frame.wrapping_sub(last) & 0x7FF);
        }
        self.last_frame = Some(frame);
    }

    /// The device answered (NAK, or DATA it had sent before): it is there,
    /// so the errors in a row start again.
    fn answered(&mut self) {
        self.errors = 0;
    }

    /// No answer, or a broken one: the third in a row ends the transaction.
    fn failed(&mut self, e: UsbError) -> Result<(), UsbError> {
        self.errors += 1;
        if self.errors >= MAX_ERRORS { Err(e) } else { Ok(()) }
    }

    fn out_of_time(&self) -> bool {
        self.waited_ms >= self.limit_ms
    }
}

fn bio_failed(e: BioError) -> UsbError {
    log::error!("{e}");
    UsbError::ProtocolError
}

/// The BIO and everything the controller keeps about it.
struct Shared<L: BioLink> {
    bio: Bio<L>,
    config: Config,
    counters: TransferCounters,
    sof_on: bool,
}

impl<L: BioLink> Shared<L> {
    fn delay_ms(&mut self, ms: u32) {
        let us = self.config.us_per_ms.saturating_mul(ms);
        self.bio.wait_us(us);
    }

    /// One XFER and its answer.
    fn transaction(&mut self, packets: &[&[u8]], max_payload: usize) -> Result<(Answer, u16), BioError> {
        let (outcome, frame) = self.bio.xfer(packets, max_payload)?;
        let answer = match outcome {
            XferOutcome::Timeout => Answer::Error(UsbError::Timeout),
            XferOutcome::NoEnd => {
                // Too long to be an answer of ours; core 3 may report it yet.
                self.bio.answer()?;
                Answer::Error(UsbError::ProtocolError)
            }
            XferOutcome::Ack => {
                let p = self.bio.answer()?.ok_or(BioError::NoAnswer)?;
                if p.is_clean() && (p.pid == pid::DATA0 || p.pid == pid::DATA1) {
                    Answer::Data { toggle: p.pid == pid::DATA1, payload: p.payload().to_vec() }
                } else {
                    log::error!("the BIO ACKed {p:?}");
                    Answer::Error(UsbError::ProtocolError)
                }
            }
            XferOutcome::Answer => {
                let p = self.bio.answer()?.ok_or(BioError::NoAnswer)?;
                use crate::protocol::packet_flags as pf;
                if p.is_clean() && p.length == 1 {
                    match p.pid {
                        pid::ACK => Answer::Ack,
                        pid::NAK => Answer::Nak,
                        pid::STALL => Answer::Stall,
                        _ => Answer::Error(UsbError::ProtocolError),
                    }
                } else if p.flags & pf::CRC != 0 {
                    Answer::Error(UsbError::CrcError)
                } else if p.flags & pf::STUFF != 0 {
                    Answer::Error(UsbError::BitStuffError)
                } else {
                    log::debug!("broken answer {p:?}");
                    Answer::Error(UsbError::ProtocolError)
                }
            }
        };
        Ok((answer, frame))
    }

    /// How long a device may keep a transaction to `endpoint` waiting:
    /// endpoint 0 is control, the others bulk (interrupt polls do not wait).
    fn nak_ms(&self, endpoint: u8) -> u32 {
        if endpoint == 0 { self.config.control_nak_ms } else { self.config.bulk_nak_ms }
    }

    /// Repeats a transaction until `judge` is satisfied, the device has kept
    /// it waiting `limit_ms` (with NAKs), or it has failed MAX_ERRORS times
    /// in a row.
    fn until_done<T>(
        &mut self,
        packets: &[&[u8]],
        max_payload: usize,
        limit_ms: u32,
        mut judge: impl FnMut(Answer) -> Step<T>,
    ) -> Result<T, UsbError> {
        let mut tries = Tries::new(limit_ms);
        loop {
            let (answer, frame) = self.transaction(packets, max_payload).map_err(bio_failed)?;
            tries.went_out(frame);
            match judge(answer) {
                Step::Done(v) => return Ok(v),
                Step::Fail(e) => return Err(e),
                Step::Nak => {
                    self.counters.naks += 1;
                    tries.answered();
                }
                // A device that keeps sending the wrong toggle is as stuck
                // as one that keeps NAKing, so these count against the same
                // limit.
                Step::Duplicate => {
                    self.counters.duplicates += 1;
                    tries.answered();
                }
                Step::Error(e) => {
                    tries.failed(e)?;
                    self.counters.retries += 1;
                    log::debug!("{}; trying again", usb_error_name(e));
                }
            }
            if tries.out_of_time() {
                return Err(UsbError::Timeout);
            }
        }
    }

    /// A SETUP transaction: the device must ACK the request.
    fn setup(&mut self, address: u8, setup: &SetupPacket) -> Result<(), UsbError> {
        let bytes = [
            setup.bmRequestType,
            setup.bRequest,
            setup.wValue as u8,
            (setup.wValue >> 8) as u8,
            setup.wIndex as u8,
            (setup.wIndex >> 8) as u8,
            setup.wLength as u8,
            (setup.wLength >> 8) as u8,
        ];
        let token = usb::token(pid::SETUP, address, 0);
        let data = usb::data(pid::DATA0, &bytes);
        let limit = self.nak_ms(0);
        self.until_done(&[&token, &data], 0, limit, |a| match a {
            Answer::Ack => Step::Done(()),
            // A device may not NAK a SETUP, but trying again costs nothing.
            Answer::Nak => Step::Nak,
            Answer::Error(e) => Step::Error(e),
            _ => Step::Fail(UsbError::ProtocolError),
        })
    }

    /// An OUT transaction: done when the device ACKs the data.
    fn out(&mut self, address: u8, endpoint: u8, toggle: bool, payload: &[u8]) -> Result<(), UsbError> {
        let token = usb::token(pid::OUT, address, endpoint);
        let data = usb::data(usb::data_pid(toggle), payload);
        let limit = self.nak_ms(endpoint);
        self.until_done(&[&token, &data], 0, limit, |a| match a {
            Answer::Ack => Step::Done(()),
            Answer::Nak => Step::Nak,
            Answer::Stall => Step::Fail(UsbError::Stall),
            Answer::Error(e) => Step::Error(e),
            Answer::Data { .. } => Step::Fail(UsbError::ProtocolError),
        })
    }

    /// An IN transaction: done when DATA with the expected toggle comes.
    fn input(
        &mut self,
        address: u8,
        endpoint: u8,
        toggle: bool,
        max_packet: usize,
    ) -> Result<Vec<u8>, UsbError> {
        let token = usb::token(pid::IN, address, endpoint);
        let limit = self.nak_ms(endpoint);
        self.until_done(&[&token], max_packet, limit, |a| match a {
            Answer::Data { toggle: t, payload } if t == toggle => Step::Done(payload),
            Answer::Data { .. } => Step::Duplicate,
            Answer::Nak => Step::Nak,
            Answer::Stall => Step::Fail(UsbError::Stall),
            Answer::Error(e) => Step::Error(e),
            Answer::Ack => Step::Fail(UsbError::ProtocolError),
        })
    }

    fn control(
        &mut self,
        address: u8,
        packet_size: u8,
        setup: SetupPacket,
        data_phase: DataPhase<'_>,
    ) -> Result<usize, UsbError> {
        self.setup(address, &setup)?;
        let mps = usize::from(packet_size.max(8));
        let (done, status_in) = match data_phase {
            DataPhase::In(buf) => {
                let want = buf.len().min(usize::from(setup.wLength));
                let (mut got, mut toggle) = (0, true);
                while got < want {
                    let p = self.input(address, 0, toggle, mps)?;
                    toggle = !toggle;
                    let n = p.len().min(want - got);
                    buf[got..got + n].copy_from_slice(&p[..n]);
                    got += n;
                    if p.len() < mps {
                        break; // a short packet ends the data stage
                    }
                }
                (got, false)
            }
            DataPhase::Out(data) => {
                let mut toggle = true;
                for chunk in data.chunks(mps) {
                    self.out(address, 0, toggle, chunk)?;
                    toggle = !toggle;
                }
                (data.len(), true)
            }
            DataPhase::None => (0, true),
        };
        // The status stage: a zero-length DATA1 the other way.
        if status_in {
            let p = self.input(address, 0, true, mps)?;
            if !p.is_empty() {
                log::warn!("{} bytes in a status stage", p.len());
            }
        } else {
            self.out(address, 0, true, &[])?;
        }
        Ok(done)
    }

    fn bulk_in(
        &mut self,
        address: u8,
        endpoint: u8,
        packet_size: u16,
        data: &mut [u8],
        toggle: &Cell<bool>,
    ) -> Result<usize, UsbError> {
        let mps = usize::from(packet_size);
        let mut got = 0;
        while got < data.len() {
            let p = self.input(address, endpoint, toggle.get(), mps)?;
            toggle.set(!toggle.get());
            if p.len() > data.len() - got {
                return Err(UsbError::BufferTooSmall);
            }
            data[got..got + p.len()].copy_from_slice(&p);
            got += p.len();
            if p.len() < mps {
                break; // a short packet ends the transfer
            }
        }
        Ok(got)
    }

    fn bulk_out(
        &mut self,
        address: u8,
        endpoint: u8,
        packet_size: u16,
        data: &[u8],
        transfer_type: TransferType,
        toggle: &Cell<bool>,
    ) -> Result<usize, UsbError> {
        let mps = usize::from(packet_size);
        for chunk in data.chunks(mps) {
            self.out(address, endpoint, toggle.get(), chunk)?;
            toggle.set(!toggle.get());
        }
        // A variable-size transfer that fills its last packet ends with a
        // zero-length one (USB 2.0 section 5.8.3).
        if transfer_type == TransferType::VariableSize && data.len().is_multiple_of(mps) {
            self.out(address, endpoint, toggle.get(), &[])?;
            toggle.set(!toggle.get());
        }
        Ok(data.len())
    }

    /// What is attached, as far as core 0 can tell from the idle bus.
    fn attached(&mut self) -> Result<Option<UsbSpeed>, BioError> {
        let st = self.bio.status()?;
        if st.flags & status_flags::RESETTING != 0 {
            return Ok(None);
        }
        Ok(match st.line() {
            Line::DPlus => Some(UsbSpeed::Full12),
            Line::DMinus => Some(UsbSpeed::Low1_5),
            Line::Se0 | Line::Se1 => None,
        })
    }

    /// Moves core 0 to the other speed: its clock, then PINS and SPEED, and
    /// the receive and power settings again. PINS turns the device's power
    /// off, so it attaches again. Returns false if the link cannot change
    /// the clock.
    fn switch_speed(&mut self, full_speed: bool) -> Result<bool, BioError> {
        if !self.bio.link().set_bit_clock(full_speed) {
            return Ok(false);
        }
        let q8 = self.bio.start(&self.config.pins, full_speed)?;
        self.bio.rx(false, false)?;
        self.bio.power(true)?;
        self.config.full_speed = full_speed;
        self.sof_on = false;
        log::info!("now at {} speed, bit period {:.3} cycles", speed_name(full_speed), q8 as f32 / 256.0);
        Ok(true)
    }
}

fn speed_name(full_speed: bool) -> &'static str {
    if full_speed { "full" } else { "low" }
}

/// The BIO as a cotton-usb-host host controller. A clone is another handle
/// on the same BIO: `UsbBus` takes the controller, and a clone kept back
/// still reaches the counters and [`BioHostController::with_bio`].
pub struct BioHostController<L: BioLink> {
    shared: Rc<RefCell<Shared<L>>>,
}

impl<L: BioLink> Clone for BioHostController<L> {
    fn clone(&self) -> Self {
        BioHostController { shared: Rc::clone(&self.shared) }
    }
}

impl<L: BioLink> BioHostController<L> {
    /// Sets core 0 up (PINS, SPEED) and powers the device. The BIO programs
    /// must be loaded and running, with core 0's bit clock set for the
    /// speed in `config`.
    pub fn new(link: L, config: Config) -> Result<Self, BioError> {
        let mut bio = Bio::new(link);
        let q8 = bio.start(&config.pins, config.full_speed)?;
        log::info!(
            "BIO USB host: {} speed, bit period {:.3} cycles",
            speed_name(config.full_speed),
            q8 as f32 / 256.0
        );
        bio.rx(false, false)?;
        bio.power(true)?;
        let shared = Shared { bio, config, counters: TransferCounters::default(), sof_on: false };
        Ok(BioHostController { shared: Rc::new(RefCell::new(shared)) })
    }

    /// The XFER outcomes and what core 3 reported besides the answers.
    pub fn counters(&self) -> (Counters, TransferCounters) {
        let s = self.shared.borrow();
        (s.bio.counters(), s.counters)
    }

    /// Direct access to the BIO, for what cotton has no call for (core 3's
    /// statistics, a simulator's device model). Not from inside a transfer.
    pub fn with_bio<R>(&self, f: impl FnOnce(&mut Bio<L>) -> R) -> R {
        f(&mut self.shared.borrow_mut().bio)
    }

    /// The speed the host is at now (it follows the device).
    pub fn full_speed(&self) -> bool {
        self.shared.borrow().config.full_speed
    }

    /// Takes the BIO back once the bus, its streams and every other handle
    /// are gone; if one is left, the controller comes back unchanged.
    pub fn into_bio(self) -> Result<Bio<L>, Self> {
        Rc::try_unwrap(self.shared)
            .map(|shared| shared.into_inner().bio)
            .map_err(|shared| BioHostController { shared })
    }

    fn pipe(&self, address: u8, endpoint: u8, max_packet_size: u16, interval_ms: u8) -> InterruptPipe<L> {
        let cap = self.shared.borrow().config.max_interval_frames;
        let interval = u16::from(interval_ms.max(1));
        InterruptPipe {
            shared: Rc::clone(&self.shared),
            address,
            endpoint,
            max_packet_size: max_packet_size.min(64),
            interval: cap.map_or(interval, |c| interval.min(c.max(1))),
            toggle: false,
            last_frame: None,
            errors: 0,
        }
    }
}

impl<L: BioLink + 'static> BioHostController<L> {
    /// A delay for cotton's `UsbBus::device_events`: lets `ms` milliseconds
    /// pass (as scaled by `Config::us_per_ms`), then is ready at once.
    pub fn delay_fn(&self) -> impl Fn(usize) -> futures::future::Ready<()> + Clone + 'static {
        let shared = Rc::clone(&self.shared);
        move |ms| {
            shared.borrow_mut().delay_ms(ms as u32);
            futures::future::ready(())
        }
    }
}

impl<L: BioLink> HostController for BioHostController<L> {
    type InterruptPipe = InterruptPipe<L>;
    type DeviceDetect = DeviceDetect<L>;

    fn device_detect(&self) -> DeviceDetect<L> {
        DeviceDetect { shared: Rc::clone(&self.shared), reported: DeviceStatus::Absent, seen: None }
    }

    /// `rst` true drives the whole bus reset (core 0 times it) and starts
    /// the SOFs or keep-alives straight after it: cotton then waits 50 ms
    /// before `rst` false, and a device suspends after 3 ms of idle bus.
    /// `rst` false only makes sure they are on.
    fn reset_root_port(&self, rst: bool) {
        let mut s = self.shared.borrow_mut();
        let mut r = Ok(());
        if rst {
            let us = s.config.reset_us;
            r = s.bio.reset(us);
        }
        if r.is_ok() && !s.sof_on {
            s.sof_on = true;
            r = s.bio.sof(true);
        }
        if let Err(e) = r {
            log::error!("bus reset: {e}");
        }
    }

    async fn control_transfer(
        &self,
        address: u8,
        _transfer_extras: TransferExtras,
        packet_size: u8,
        setup: SetupPacket,
        data_phase: DataPhase<'_>,
    ) -> Result<usize, UsbError> {
        self.shared.borrow_mut().control(address, packet_size, setup, data_phase)
    }

    async fn bulk_in_transfer(
        &self,
        address: u8,
        endpoint: u8,
        packet_size: u16,
        data: &mut [u8],
        _transfer_type: TransferType,
        data_toggle: &Cell<bool>,
    ) -> Result<usize, UsbError> {
        self.shared.borrow_mut().bulk_in(address, endpoint, packet_size, data, data_toggle)
    }

    async fn bulk_out_transfer(
        &self,
        address: u8,
        endpoint: u8,
        packet_size: u16,
        data: &[u8],
        transfer_type: TransferType,
        data_toggle: &Cell<bool>,
    ) -> Result<usize, UsbError> {
        self.shared.borrow_mut().bulk_out(address, endpoint, packet_size, data, transfer_type, data_toggle)
    }

    async fn alloc_interrupt_pipe(
        &self,
        address: u8,
        _transfer_extras: TransferExtras,
        endpoint: u8,
        max_packet_size: u16,
        interval_ms: u8,
    ) -> InterruptPipe<L> {
        self.pipe(address, endpoint, max_packet_size, interval_ms)
    }

    /// Never runs out: a pipe is just a schedule on the host CPU.
    fn try_alloc_interrupt_pipe(
        &self,
        address: u8,
        _transfer_extras: TransferExtras,
        endpoint: u8,
        max_packet_size: u16,
        interval_ms: u8,
    ) -> Result<InterruptPipe<L>, UsbError> {
        Ok(self.pipe(address, endpoint, max_packet_size, interval_ms))
    }
}

/// Attach and detach on the root port, from core 0's STATUS.
pub struct DeviceDetect<L: BioLink> {
    shared: Rc<RefCell<Shared<L>>>,
    reported: DeviceStatus,
    /// The bus state last seen to last the debounce time.
    seen: Option<UsbSpeed>,
}

impl<L: BioLink> Stream for DeviceDetect<L> {
    type Item = DeviceStatus;

    fn poll_next(self: Pin<&mut Self>, cx: &mut Context<'_>) -> Poll<Option<DeviceStatus>> {
        let this = self.get_mut();
        let mut s = this.shared.borrow_mut();
        let now = match s.attached() {
            Ok(speed) => speed,
            Err(e) => {
                log::error!("device detect: {e}");
                return Poll::Ready(None);
            }
        };
        // It must still be so after the debounce time.
        if now != this.seen {
            s.delay_ms(DEBOUNCE_MS);
            if matches!(s.attached(), Ok(again) if again == now) {
                this.seen = now;
                let full = now.map(|speed| speed == UsbSpeed::Full12);
                let status = match full {
                    Some(full) if full != s.config.full_speed => match s.switch_speed(full) {
                        Ok(true) => {
                            // The device was turned off and on: wait for it
                            // to attach again, at the new speed.
                            this.seen = None;
                            None
                        }
                        Ok(false) => {
                            log::error!(
                                "a {} speed device, but core 0 cannot leave {} speed",
                                speed_name(full),
                                speed_name(!full)
                            );
                            None
                        }
                        Err(e) => {
                            log::error!("changing speed: {e}");
                            return Poll::Ready(None);
                        }
                    },
                    _ => Some(now.map_or(DeviceStatus::Absent, DeviceStatus::Present)),
                };
                if let Some(status) = status.filter(|&st| st != this.reported) {
                    this.reported = status;
                    return Poll::Ready(Some(status));
                }
            }
        }
        s.delay_ms(DETECT_POLL_MS);
        cx.waker().wake_by_ref();
        Poll::Pending
    }
}

/// An interrupt IN endpoint, polled once every `interval` frames. Each poll
/// is one IN transaction; a NAK means there is nothing new.
pub struct InterruptPipe<L: BioLink> {
    shared: Rc<RefCell<Shared<L>>>,
    address: u8,
    endpoint: u8,
    max_packet_size: u16,
    interval: u16,
    toggle: bool,
    last_frame: Option<u16>,
    errors: u32,
}

impl<L: BioLink> Stream for InterruptPipe<L> {
    type Item = InterruptPacket;

    fn poll_next(self: Pin<&mut Self>, cx: &mut Context<'_>) -> Poll<Option<InterruptPacket>> {
        let this = self.get_mut();
        let mut s = this.shared.borrow_mut();
        // Wait for the endpoint's turn.
        if let Some(last) = this.last_frame {
            loop {
                let frame = match s.bio.status() {
                    Ok(st) => st.frame,
                    Err(e) => {
                        log::error!("interrupt pipe: {e}");
                        return Poll::Ready(None);
                    }
                };
                let since = frame.wrapping_sub(last) & 0x7FF;
                if since >= this.interval {
                    break;
                }
                // Frames are 1 ms of bus time at both speeds.
                s.bio.wait_us(u32::from(this.interval - since) * 1_000);
            }
        }
        let token = usb::token(pid::IN, this.address, this.endpoint);
        let (answer, frame) = match s.transaction(&[&token], usize::from(this.max_packet_size)) {
            Ok(r) => r,
            Err(e) => {
                log::error!("interrupt pipe: {e}");
                return Poll::Ready(None);
            }
        };
        this.last_frame = Some(frame);
        match answer {
            Answer::Data { toggle, payload } if toggle == this.toggle => {
                this.toggle = !this.toggle;
                this.errors = 0;
                let mut packet = InterruptPacket::new();
                packet.address = this.address;
                packet.endpoint = this.endpoint;
                let n = payload.len().min(packet.data.len());
                packet.size = n as u8;
                packet.data[..n].copy_from_slice(&payload[..n]);
                return Poll::Ready(Some(packet));
            }
            Answer::Data { .. } => s.counters.duplicates += 1,
            Answer::Nak => this.errors = 0,
            Answer::Stall => {
                log::warn!("interrupt endpoint {} of device {} stalled", this.endpoint, this.address);
                return Poll::Ready(None);
            }
            Answer::Ack => this.errors += 1,
            Answer::Error(e) => {
                this.errors += 1;
                if this.errors < MAX_ERRORS {
                    // The next poll asks again.
                    s.counters.retries += 1;
                }
                log::debug!("interrupt poll: {}", usb_error_name(e));
            }
        }
        if this.errors >= MAX_ERRORS {
            log::warn!("interrupt endpoint {} of device {}: no good answer", this.endpoint, this.address);
            return Poll::Ready(None);
        }
        drop(s);
        cx.waker().wake_by_ref();
        Poll::Pending
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn errors_in_a_row() {
        let mut tries = Tries::new(5_000);
        assert!(tries.failed(UsbError::Timeout).is_ok());
        assert!(tries.failed(UsbError::Timeout).is_ok());
        // A NAK in between: the device is there, so the count starts again.
        tries.answered();
        assert!(tries.failed(UsbError::CrcError).is_ok());
        assert!(tries.failed(UsbError::CrcError).is_ok());
        assert!(matches!(tries.failed(UsbError::CrcError), Err(UsbError::CrcError)));
    }

    #[test]
    fn time_from_frames() {
        let mut tries = Tries::new(10);
        tries.went_out(2_040);
        assert!(!tries.out_of_time());
        // Frame numbers wrap at 2048: 2040 to 5 is 13 frames.
        tries.went_out(2_045);
        tries.went_out(5);
        assert_eq!(tries.waited_ms, 13);
        assert!(tries.out_of_time());
        // Many tries in one frame take no time.
        let mut quick = Tries::new(10);
        for _ in 0..100 {
            quick.went_out(7);
        }
        assert!(!quick.out_of_time());
    }
}
