//! The usb-bao1x-host service: a USB host on the BIO for the Dabao's USB
//! fixture. It waits for a device and runs its driver: a boot keyboard's
//! keystrokes go to the log, and of a mass storage device it logs the
//! capacity and the first block. Unplugging a device and plugging in
//! another starts over. Full speed comes first; a low speed device moves
//! the host to low speed.
//!
//! Before the host starts, the bus check (`diag`) tests the BIO and the
//! fixture step by step and logs what it finds. The console's `usbhost`
//! command reaches the service through `api`: the status, core 3's
//! statistics and the BIO's FIFO levels and event bits while the host runs,
//! the bus check again, and the device's power.

#[cfg(target_os = "xous")]
fn main() -> ! {
    log_server::init_wait().unwrap();
    log::set_max_level(log::LevelFilter::Info);
    log::info!("my PID is {}", xous::process::id());
    if let Err(e) = service::run() {
        log::error!("{e}");
    }
    xous::terminate_process(1)
}

#[cfg(not(target_os = "xous"))]
fn main() {
    eprintln!(
        "usb-bao1x-host is a Xous service: cargo xtask dabao dabao-console usb-bao1x-host --app-feature bio-usb-host.\n\
         bio-sim-host (feature \"sim\") runs the same stack against bio-sim."
    );
    std::process::exit(2);
}

#[cfg(target_os = "xous")]
mod service {
    use std::cell::RefCell;
    use std::fmt::Write;
    use std::ops::ControlFlow;
    use std::pin::pin;
    use std::sync::mpsc;

    use cotton_usb_host::usb_bus::UsbBus;
    use futures::StreamExt;
    use futures::channel::mpsc::{UnboundedReceiver, UnboundedSender, unbounded};
    use futures::executor::block_on;
    use futures::future::{Either, Ready, select};
    use num_traits::FromPrimitive;
    use usb_bao1x_host::api::{self, Opcode};
    use usb_bao1x_host::app::{self, Attached};
    use usb_bao1x_host::bio::{Bio, Counters};
    use usb_bao1x_host::controller::{BioHostController, Config, usb_error_name};
    use usb_bao1x_host::diag;
    use usb_bao1x_host::hw::HwLink;
    use usb_bao1x_host::link::{BioLink, bit_rate};
    use usb_bao1x_host::protocol::{Line, status_flags};

    type Host = BioHostController<HwLink>;

    /// A request from the API server, and where its reply goes.
    struct Request {
        op: Opcode,
        reply: mpsc::Sender<String>,
    }

    impl Request {
        fn answer(self, text: String) {
            // The server thread waits for it; it is only gone if that
            // thread is.
            let _ = self.reply.send(text);
        }
    }

    /// Runs the host until device detection stops (which it does only if
    /// the BIO stops answering). The bus check comes first. A request that
    /// needs the bus to itself stops the host, and the host starts again
    /// after it (unless it turned the device off).
    pub fn run() -> Result<(), String> {
        let mut config = Config::new(true);
        let link = HwLink::new(&config.pins, config.full_speed).map_err(|e| e.to_string())?;
        let (requests, mut incoming) = unbounded();
        std::thread::spawn(move || api_server(requests));
        let mut bio = Bio::new(link);
        diag::bus_check(&mut bio, &config);
        let last = RefCell::new(String::from("none yet"));
        let mut powered = true;
        loop {
            // The check, or the host before it, may have changed speed.
            config.full_speed = bio.full_speed();
            if !powered {
                // The device stays off until a request turns it on.
                let request = block_on(incoming.next()).ok_or("the API server stopped")?;
                powered = stopped(&mut bio, &config, request, false, &last);
                continue;
            }
            let hc = BioHostController::new(bio.into_link(), config.clone())
                .map_err(|e| format!("starting the BIO programs: {e}"))?;
            let keep = hc.clone();
            let request = session(hc, &keep, &mut incoming, &last)?;
            bio = keep.into_bio().map_err(|_| "the host still holds the BIO")?;
            powered = stopped(&mut bio, &config, request, true, &last);
        }
    }

    /// One run of the host. Answers the requests that leave it running, and
    /// returns the first that needs the bus to itself.
    fn session(
        hc: Host,
        keep: &Host,
        incoming: &mut UnboundedReceiver<Request>,
        last: &RefCell<String>,
    ) -> Result<Request, String> {
        let delay = hc.delay_fn();
        let bus = UsbBus::new(hc);
        block_on(async {
            let mut host = pin!(drive(&bus, delay, last));
            loop {
                match select(host.as_mut(), incoming.next()).await {
                    Either::Left(((), _)) => return Err("device detection stopped".to_string()),
                    Either::Right((None, _)) => return Err("the API server stopped".to_string()),
                    Either::Right((Some(request), _)) => match request.op {
                        Opcode::Status => {
                            let mut text =
                                format!("host: running at {} speed\n", speed_name(keep.full_speed()));
                            text.push_str(&keep.with_bio(bus_state));
                            let (bio, transfers) = keep.counters();
                            write!(
                                text,
                                "\nlast device: {}\n{}\ntransfers: {} NAKs, {} retries, {} repeated DATA",
                                last.borrow(),
                                xfer_line(bio),
                                transfers.naks,
                                transfers.retries,
                                transfers.duplicates
                            )
                            .ok();
                            request.answer(text);
                        }
                        Opcode::Stats => request.answer(keep.with_bio(stats)),
                        Opcode::Snapshot => request.answer(keep.with_bio(bio_state)),
                        _ => return Ok(request),
                    },
                }
            }
        })
    }

    /// The host proper: waits for a device and runs its driver, over and
    /// over. Returns only if device detection stops.
    async fn drive(
        bus: &UsbBus<Host>,
        delay: impl Fn(usize) -> Ready<()> + Clone + 'static,
        last: &RefCell<String>,
    ) {
        let mut events = pin!(bus.device_events_no_hubs(delay));
        while let Some(device) = app::next_device(bus, &mut events).await {
            match device {
                Attached::Keyboard { device, interface, endpoint } => {
                    *last.borrow_mut() = format!("a keyboard at address {}", device.address());
                    // It returns when the keyboard stops answering.
                    let typed =
                        app::keyboard(bus, device, interface, endpoint, |_| ControlFlow::Continue(()));
                    if let Err(e) = typed.await {
                        log::info!("keyboard stopped: {}", usb_error_name(e));
                    }
                }
                Attached::MassStorage(device) => {
                    *last.borrow_mut() = format!("a mass storage device at address {}", device.address());
                    // It logs what it finds; the device then stays idle
                    // until it is unplugged.
                    if let Err(e) = app::mass_storage(bus, device).await {
                        log::warn!("mass storage: {}", app::scsi_error_text(&e));
                    }
                }
                Attached::Other(info) => {
                    *last.borrow_mut() =
                        format!("{:04x}:{:04x} (class {:02x}), no driver", info.vid, info.pid, info.class);
                    log::info!("no driver for {:04x}:{:04x} (class {:02x})", info.vid, info.pid, info.class)
                }
            }
        }
    }

    /// A request that needs the bus to itself, with the host stopped.
    /// Returns whether the device is to be powered and the host started.
    fn stopped(
        bio: &mut Bio<HwLink>,
        config: &Config,
        request: Request,
        powered: bool,
        last: &RefCell<String>,
    ) -> bool {
        match request.op {
            Opcode::Check => {
                let report = diag::bus_check(bio, config);
                request.answer(report.text());
                true
            }
            Opcode::PowerOff => {
                let off = bio.sof(false).and_then(|()| bio.power(false));
                request.answer(match off {
                    Ok(()) => "device power off; the host waits for `usbhost power on`".into(),
                    Err(e) => format!("turning the device off: {e}"),
                });
                false
            }
            Opcode::PowerOn => {
                let text = if powered {
                    "power cycling the device; the host starts again"
                } else {
                    "device power on; the host starts"
                };
                request.answer(text.into());
                true
            }
            Opcode::Status => {
                let text = format!(
                    "host: stopped (`usbhost power on` starts it)\n{}\nlast device: {}\n{}",
                    bus_state(bio),
                    last.borrow(),
                    xfer_line(bio.counters())
                );
                request.answer(text);
                powered
            }
            Opcode::Stats => {
                request.answer(stats(bio));
                powered
            }
            Opcode::Snapshot => {
                request.answer(bio_state(bio));
                powered
            }
            // The server thread answers these itself.
            Opcode::LogDebug | Opcode::LogInfo => {
                request.answer(String::new());
                powered
            }
        }
    }

    fn speed_name(full_speed: bool) -> &'static str {
        if full_speed { "full" } else { "low" }
    }

    /// The bus as core 0 sees it: the line, the device's power, the frames.
    fn bus_state(bio: &mut Bio<HwLink>) -> String {
        let st = match bio.status() {
            Ok(st) => st,
            Err(e) => return format!("core 0: {e}"),
        };
        let line = match st.line() {
            Line::Se0 => "both low (nothing attached, or a reset)",
            Line::DPlus => "D+ high (a full speed device)",
            Line::DMinus => "D- high (a low speed device)",
            Line::Se1 => "both high (not a USB state)",
        };
        let frames = match (st.flags & status_flags::SOF != 0, bio.full_speed()) {
            (false, _) => "off",
            (true, true) => "SOFs",
            (true, false) => "keep-alives",
        };
        let power = if st.flags & status_flags::POWERED != 0 { "on" } else { "off" };
        format!("line: {line}\ndevice power: {power}\nframes: {frames}, frame {}", st.frame)
    }

    fn xfer_line(c: Counters) -> String {
        format!(
            "XFER: {} ACKed, {} other answers, {} timeouts, {} too long; {} stray packets, {} dropped",
            c.acks, c.answers, c.timeouts, c.no_ends, c.strays, c.dropped
        )
    }

    /// Core 3's worst cases since the last time, in BIO clock cycles and in
    /// bit times.
    fn stats(bio: &mut Bio<HwLink>) -> String {
        let cycles_per_bit =
            bio.link().bio_clock_hz().map(|hz| hz as f32 / bit_rate(bio.full_speed()) as f32).unwrap_or(1.0);
        match bio.stats() {
            Ok(s) => format!(
                "core 3, since the last time: {} packets; CRC verdict at most {} cycles ({:.1} bits) after the \
                 SE0; first transition read at most {} cycles ({:.1} bits) late; {} dropped since the start",
                s.packets,
                s.done,
                s.done as f32 / cycles_per_bit,
                s.sop_lag,
                s.sop_lag as f32 / cycles_per_bit,
                s.dropped
            ),
            Err(e) => format!("core 3: no statistics ({e})"),
        }
    }

    /// The FIFO levels and event bits, three times 1 ms apart, with the
    /// cores' program counters in the BIO server's log.
    fn bio_state(bio: &mut Bio<HwLink>) -> String {
        let (samples, pcs_logged) = diag::look(bio, 1_000);
        let mut lines: Vec<String> = samples.iter().map(diag::describe_snapshot).collect();
        if pcs_logged {
            lines.push(diag::PCS_LOGGED.to_string());
        }
        lines.join("\n")
    }

    /// Receives the console's requests and hands them to the host thread,
    /// which owns the BIO. The log level it sets itself.
    fn api_server(requests: UnboundedSender<Request>) {
        let xns = xous_names::XousNames::new().expect("can't connect to xous-names");
        let sid = xns.register_name(api::SERVER_NAME, None).expect("can't register the server");
        loop {
            let mut msg = xous::receive_message(sid).unwrap();
            let Some(op) = Opcode::from_usize(msg.body.id()) else { continue };
            let Some(mem) = msg.body.memory_message_mut() else { continue };
            let text = match op {
                Opcode::LogDebug => {
                    log::set_max_level(log::LevelFilter::Debug);
                    "logging at Debug level".to_string()
                }
                Opcode::LogInfo => {
                    log::set_max_level(log::LevelFilter::Info);
                    "logging at Info level".to_string()
                }
                _ => {
                    let (reply, answer) = mpsc::channel();
                    match requests.unbounded_send(Request { op, reply }) {
                        Ok(()) => answer.recv().unwrap_or_else(|_| "the host has stopped".into()),
                        Err(_) => "the host has stopped".into(),
                    }
                }
            };
            // Safety: the buffer is the one the client lent with this message.
            let mut buf = unsafe { xous_ipc::Buffer::from_memory_message_mut(mem) };
            if buf.replace(api::Text { text }).is_err() {
                let _ = buf.replace(api::Text { text: "the reply did not fit in the buffer".into() });
            }
        }
    }
}
