//! Runs the host stack against bio-sim: the BIO programs on the simulated
//! BIO, cotton-usb-host on top, and the simulator's USB device model at the
//! other end of the cable. It enumerates whatever is attached and runs its
//! driver, then checks the result against the model:
//!
//! - the keyboard (bio-sim's configs/usb_xact_ls.jsonc): has the model type some text, and checks that the
//!   key presses spell it;
//! - the mass storage device (configs/usb_xact_fs.jsonc): reads its capacity and block 0, and checks the
//!   block against the model's.
//!
//! The simulator must be started first, in "driven" serve mode; the runner
//! sets core 0's clock itself, with the socket's `clock` request. Simulated
//! time is dear (one millisecond of bus time takes a few seconds), so by
//! default the stack's own waits are cut to 1/100, and interrupt endpoints
//! are polled every frame.
//!
//! With `--check` it runs the bus check instead (the service's first step
//! at boot) and passes if every step does. `--model` sends the device model
//! commands first (`detach`, `set skew_ns 50`), and the pin options make
//! the host's idea of the fixture wrong in one way, so that the check's
//! failures can be tried.
//!
//! `--pins` puts D+, D-, DIR and PWR on other BIO pins than the Dabao's,
//! for a configuration whose device, edge clocks and input inversion use
//! the same ones.

use std::ops::ControlFlow;
use std::pin::pin;
use std::process::ExitCode;
use std::time::{Duration, Instant};

use cotton_usb_host::usb_bus::UsbBus;
use futures::executor::block_on;
use log::{LevelFilter, Log, Metadata, Record};
use usb_bao1x_host::app::{self, Attached, Key};
use usb_bao1x_host::bio::Bio;
use usb_bao1x_host::controller::{BioHostController, Config, usb_error_name};
use usb_bao1x_host::diag;
use usb_bao1x_host::link::BioLink;
use usb_bao1x_host::sim::SimLink;

const USAGE: &str = "\
usage: bio-sim-host [options]
  --addr HOST:PORT   bio-sim's driven serve socket (default 127.0.0.1:5555)
  --speed full|low   the speed to start at (default full); the host changes
                     to the device's speed if it differs
  --fclk MHz         the configuration's fclk_mhz (default 700)
  --us-per-ms N      simulated microseconds per millisecond of stack delay
                     (default 10)
  --reset-us N       bus reset length (default 100)
  --text TEXT        what the keyboard types (default \"Hi BIO\")
  --limit-ms N       give up after this much simulated time (default 200)
  --faults           the device breaks answers on purpose: allow retries
                     (the result must still be right)
  --check            run the bus check instead of the host
  --model CMD        send the device model a command first (repeatable)
  --pwr-on-high      take a high PWR pin to power the device (the fixture
                     wants it low)
  --dir-high         take a high DIR pin to drive the bus (the fixture wants
                     it low)
  --no-invert        take the D+ and D- inputs as not inverted (they are)
  --pins DP,DM,DIR,PWR
                     the BIO pins of D+, D-, DIR and PWR (default the
                     Dabao's, 18,17,23,19)
  --debug            log at debug level
  --verbose          print every socket request and reply";

struct Options {
    addr: String,
    full_speed: bool,
    fclk_mhz: f64,
    us_per_ms: u32,
    reset_us: u32,
    text: String,
    limit_ms: u64,
    faults: bool,
    check: bool,
    model: Vec<String>,
    pwr_on_high: bool,
    dir_high: bool,
    no_invert: bool,
    /// D+, D-, DIR and PWR, if not the Dabao's.
    pins: Option<[u8; 4]>,
    debug: bool,
    verbose: bool,
}

/// `--pins`: four BIO pin numbers, comma separated.
fn pin_list(v: &str) -> Result<[u8; 4], String> {
    let pins = v
        .split(',')
        .map(|p| p.trim().parse::<u8>().ok().filter(|&n| n < 32))
        .collect::<Option<Vec<u8>>>()
        .ok_or_else(|| format!("--pins: BIO pins are 0 to 31: {v:?}"))?;
    pins.try_into().map_err(|_| format!("--pins: four pins (D+, D-, DIR, PWR), not {v:?}"))
}

fn parse_args() -> Result<Options, String> {
    let mut o = Options {
        addr: "127.0.0.1:5555".into(),
        full_speed: true,
        fclk_mhz: 700.0,
        us_per_ms: 10,
        reset_us: 100,
        text: "Hi BIO".into(),
        limit_ms: 200,
        faults: false,
        check: false,
        model: Vec::new(),
        pwr_on_high: false,
        dir_high: false,
        no_invert: false,
        pins: None,
        debug: false,
        verbose: false,
    };
    let mut args = std::env::args().skip(1);
    while let Some(a) = args.next() {
        let mut value = || args.next().ok_or_else(|| format!("{a} needs a value"));
        fn number<T: std::str::FromStr>(name: &str, v: String) -> Result<T, String> {
            v.parse().map_err(|_| format!("{name}: not a number: {v:?}"))
        }
        match a.as_str() {
            "--addr" => o.addr = value()?,
            "--speed" => {
                o.full_speed = match value()?.as_str() {
                    "full" => true,
                    "low" => false,
                    v => return Err(format!("--speed: full or low, not {v:?}")),
                }
            }
            "--fclk" => o.fclk_mhz = number(&a, value()?)?,
            "--us-per-ms" => o.us_per_ms = number(&a, value()?)?,
            "--reset-us" => o.reset_us = number(&a, value()?)?,
            "--text" => o.text = value()?,
            "--limit-ms" => o.limit_ms = number(&a, value()?)?,
            "--faults" => o.faults = true,
            "--check" => o.check = true,
            "--model" => o.model.push(value()?),
            "--pwr-on-high" => o.pwr_on_high = true,
            "--dir-high" => o.dir_high = true,
            "--no-invert" => o.no_invert = true,
            "--pins" => o.pins = Some(pin_list(&value()?)?),
            "--debug" => o.debug = true,
            "--verbose" => o.verbose = true,
            "-h" | "--help" => return Err(USAGE.into()),
            _ => return Err(format!("unknown option {a:?}\n{USAGE}")),
        }
    }
    Ok(o)
}

struct Logger;

impl Log for Logger {
    fn enabled(&self, _: &Metadata) -> bool { true }

    fn log(&self, r: &Record) {
        if self.enabled(r.metadata()) {
            println!("  [{}] {}", r.level(), r.args());
        }
    }

    fn flush(&self) {}
}

fn hex_bytes(s: &str) -> Option<Vec<u8>> {
    if !s.len().is_multiple_of(2) {
        return None;
    }
    (0..s.len()).step_by(2).map(|i| u8::from_str_radix(s.get(i..i + 2)?, 16).ok()).collect()
}

/// A `name=value` field of a model reply.
fn field(reply: &str, name: &str) -> Option<u64> {
    reply.split_whitespace().find_map(|f| f.strip_prefix(name)?.strip_prefix('=')?.parse().ok())
}

type Host = BioHostController<SimLink>;

async fn keyboard(bus: &UsbBus<Host>, handle: &Host, attached: Attached, text: &str) -> Result<(), String> {
    let Attached::Keyboard { device, interface, endpoint } = attached else { unreachable!() };
    let reply = handle.with_bio(|b| b.link().usb(&format!("type {text}")));
    println!("model: {reply}");
    let want = text.chars().count();
    let mut typed = String::new();
    app::keyboard(bus, device, interface, endpoint, |key| {
        typed.push(match key {
            Key::Char(c) => c,
            Key::Other(_) => '?',
        });
        if typed.chars().count() >= want { ControlFlow::Break(()) } else { ControlFlow::Continue(()) }
    })
    .await
    .map_err(|e| format!("keyboard: {} after {typed:?}", usb_error_name(e)))?;
    println!("typed {typed:?}");
    if typed != text {
        return Err(format!("the keyboard typed {typed:?}, not {text:?}"));
    }
    Ok(())
}

async fn mass_storage(bus: &UsbBus<Host>, handle: &Host, attached: Attached) -> Result<(), String> {
    let Attached::MassStorage(device) = attached else { unreachable!() };
    let disk = app::mass_storage(bus, device)
        .await
        .map_err(|e| format!("mass storage: {}", app::scsi_error_text(&e)))?;
    println!(
        "disk: type {}, {} blocks of {} bytes ({} MiB){}",
        disk.peripheral_type as u8,
        u64::from(disk.last_block) + 1,
        disk.block_size,
        ((u64::from(disk.last_block) + 1) * u64::from(disk.block_size)) >> 20,
        if disk.removable { ", removable" } else { "" }
    );
    let reply = handle.with_bio(|b| b.link().usb("msc_sector 0"));
    let want = reply
        .strip_prefix("ok ")
        .and_then(hex_bytes)
        .ok_or_else(|| format!("the model answered {reply:?} to msc_sector"))?;
    if disk.first_block != want {
        let first = disk.first_block.iter().zip(&want).position(|(a, b)| a != b);
        return Err(format!(
            "block 0 differs from the model's ({} bytes, {} expected; first difference at {first:?})",
            disk.first_block.len(),
            want.len()
        ));
    }
    println!("block 0 matches the model's ({} bytes, ends {:02x?})", want.len(), &want[want.len() - 2..]);
    Ok(())
}

fn run(o: &Options) -> Result<(), String> {
    let mut link = SimLink::connect(&o.addr, o.fclk_mhz, Duration::from_secs(30))
        .map_err(|e| format!("connecting to bio-sim at {}: {e}", o.addr))?;
    link.set_verbose(o.verbose);
    link.set_time_limit_us(o.limit_ms * 1_000);
    // Whatever the configuration clocked core 0 at: the host may start at
    // the other speed, and must then change to the device's.
    link.set_bit_clock(o.full_speed);
    let mut config = Config::new(o.full_speed);
    config.us_per_ms = o.us_per_ms;
    config.reset_us = o.reset_us;
    if o.pwr_on_high {
        config.pins.pwr_on_high = true;
    }
    if o.dir_high {
        config.pins.dir_drive_high = true;
    }
    if o.no_invert {
        config.pins.inputs_inverted = false;
    }
    if let Some([dp, dm, dir, pwr]) = o.pins {
        config.pins.dp = dp;
        config.pins.dm = dm;
        config.pins.dir = dir;
        config.pins.pwr = pwr;
    }
    for command in &o.model {
        println!("model: {command}: {}", link.usb(command));
    }
    if o.check {
        return check(link, &config);
    }
    // At the 10 ms boot keyboards ask for, each poll would cost 10 ms of
    // simulated bus time.
    config.max_interval_frames = Some(1);
    let hc = BioHostController::new(link, config).map_err(|e| format!("starting the BIO: {e}"))?;
    let handle = hc.clone();
    let delay = hc.delay_fn();
    let bus = UsbBus::new(hc);
    let wall = Instant::now();

    let result = block_on(async {
        let mut events = pin!(bus.device_events_no_hubs(delay));
        match app::next_device(&bus, &mut events).await {
            None => Err("the device events ended".to_string()),
            Some(a @ Attached::Keyboard { .. }) => keyboard(&bus, &handle, a, &o.text).await,
            Some(a @ Attached::MassStorage(_)) => mass_storage(&bus, &handle, a).await,
            Some(Attached::Other(info)) => {
                Err(format!("no driver for {:04x}:{:04x} (class {:02x})", info.vid, info.pid, info.class))
            }
        }
    });

    let (bio, transfers) = handle.counters();
    println!(
        "XFER: {} ACKed, {} other answers, {} timeouts, {} too long; {} stray packets, {} dropped",
        bio.acks, bio.answers, bio.timeouts, bio.no_ends, bio.strays, bio.dropped
    );
    println!(
        "transfers: {} NAKs, {} retries, {} repeated DATA",
        transfers.naks, transfers.retries, transfers.duplicates
    );
    match handle.with_bio(|b| b.stats()) {
        Ok(s) => println!(
            "core 3: {} packets, worst lag {} cycles, worst verdict {} cycles, {} dropped",
            s.packets, s.sop_lag, s.done, s.dropped
        ),
        Err(e) => println!("core 3: no STATS ({e})"),
    }
    let stats = handle.with_bio(|b| b.link().usb("stats"));
    println!("model: {stats}");
    let elapsed = handle.with_bio(|b| b.link().elapsed_us());
    println!("{:.1} ms simulated in {:.1} s", elapsed / 1_000.0, wall.elapsed().as_secs_f64());
    handle.with_bio(|b| b.link().stop());

    result?;
    // The model counts the host packets it could not decode, and the data it
    // sent that no ACK followed. The BIO rightly ACKs no broken DATA, so the
    // second goes up when the device breaks answers on purpose.
    let clean: &[&str] = if o.faults { &["bad"] } else { &["bad", "hs_timeouts"] };
    for &name in clean {
        match field(&stats, name) {
            Some(0) => {}
            Some(n) => return Err(format!("the model counted {name}={n}")),
            None => return Err(format!("no {name} in the model's stats")),
        }
    }
    if bio.dropped != 0 {
        return Err(format!("core 3 dropped {} packets", bio.dropped));
    }
    if !o.faults && transfers.retries != 0 {
        return Err("transactions failed on a clean bus".into());
    }
    if o.faults && transfers.retries == 0 {
        println!("(no fault hit this run)");
    }
    Ok(())
}

/// The bus check alone. It passes if every step does; the model's counts
/// are printed, not checked, as a broken fixture breaks packets.
fn check(link: SimLink, config: &Config) -> Result<(), String> {
    let mut bio = Bio::new(link);
    let wall = Instant::now();
    let report = diag::bus_check(&mut bio, config);
    println!("model: {}", bio.link().usb("stats"));
    let elapsed = bio.link().elapsed_us();
    println!("{:.1} ms simulated in {:.1} s", elapsed / 1_000.0, wall.elapsed().as_secs_f64());
    bio.link().stop();
    match report.failed {
        None => Ok(()),
        Some(n) => Err(format!("the bus check stopped at step {n} of {}", diag::STEPS)),
    }
}

fn main() -> ExitCode {
    let o = match parse_args() {
        Ok(o) => o,
        Err(e) => {
            eprintln!("{e}");
            return ExitCode::from(2);
        }
    };
    static LOGGER: Logger = Logger;
    log::set_logger(&LOGGER).expect("no other logger");
    log::set_max_level(if o.debug { LevelFilter::Debug } else { LevelFilter::Info });
    match run(&o) {
        Ok(()) => {
            println!("PASS");
            ExitCode::SUCCESS
        }
        Err(e) => {
            println!("FAIL: {e}");
            ExitCode::FAILURE
        }
    }
}
