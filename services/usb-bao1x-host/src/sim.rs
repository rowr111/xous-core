//! bio-sim's driven serve socket (see bio-sim's README and sim/sim_main.cpp):
//! a line-based text protocol in which the simulation advances only when told
//! to, so time passes in [`BioLink::wait_us`] and nowhere else.
//!
//! A broken connection, or the simulator reporting an error, is a fatal
//! condition for a test run, so this link panics on them with the reason.

use std::io::{self, BufRead, BufReader, Write};
use std::net::TcpStream;
use std::thread;
use std::time::{Duration, Instant};

use crate::link::{BioLink, bit_rate};

pub struct SimLink {
    writer: TcpStream,
    reader: BufReader<TcpStream>,
    cycles_per_us: f64,
    verbose: bool,
    /// Cycles run so far, and the most there may be.
    cycles: u64,
    limit: Option<u64>,
}

impl SimLink {
    /// Connects to a simulator started with a "serve" command in "driven"
    /// mode, retrying for up to `patience` while it starts up.
    /// `fclk_mhz` must match the configuration's system clock.
    pub fn connect(addr: &str, fclk_mhz: f64, patience: Duration) -> io::Result<Self> {
        let deadline = Instant::now() + patience;
        loop {
            match Self::try_connect(addr, fclk_mhz) {
                Ok(link) => return Ok(link),
                Err(e) if Instant::now() > deadline => return Err(e),
                // Not listening yet; or, through WSL's port forwarding, a
                // listener whose simulator has just exited, which accepts
                // and then closes.
                Err(_) => thread::sleep(Duration::from_millis(200)),
            }
        }
    }

    fn try_connect(addr: &str, fclk_mhz: f64) -> io::Result<Self> {
        let stream = TcpStream::connect(addr)?;
        stream.set_nodelay(true)?;
        let mut reader = BufReader::new(stream.try_clone()?);
        let mut banner = String::new();
        if reader.read_line(&mut banner)? == 0 {
            return Err(io::Error::new(io::ErrorKind::UnexpectedEof, "closed before the banner"));
        }
        if !banner.contains("driven") {
            return Err(io::Error::other(format!("not a driven serve socket: {:?}", banner.trim_end())));
        }
        Ok(SimLink {
            writer: stream,
            reader,
            cycles_per_us: fclk_mhz,
            verbose: false,
            cycles: 0,
            limit: None,
        })
    }

    /// Prints every request and its reply.
    pub fn set_verbose(&mut self, on: bool) {
        self.verbose = on;
    }

    /// Ends the run (with a panic) once this much simulated time has
    /// passed, so that waiting for a device that never comes cannot hang.
    pub fn set_time_limit_us(&mut self, us: u64) {
        self.limit = Some((us as f64 * self.cycles_per_us) as u64);
    }

    /// Simulated time so far, in microseconds.
    pub fn elapsed_us(&self) -> f64 {
        self.cycles as f64 / self.cycles_per_us
    }

    fn line(&mut self) -> String {
        let mut s = String::new();
        match self.reader.read_line(&mut s) {
            Ok(0) => panic!("bio-sim closed the connection"),
            Ok(_) => s.trim_end().to_string(),
            Err(e) => panic!("reading from bio-sim: {e}"),
        }
    }

    /// Sends one request and returns the first line of the reply.
    fn request(&mut self, req: &str) -> String {
        if let Err(e) = writeln!(self.writer, "{req}") {
            panic!("writing to bio-sim: {e}");
        }
        let reply = self.line();
        if self.verbose {
            println!("    {req} -> {reply}");
        }
        if reply.starts_with('#') {
            panic!("bio-sim: {reply} (after {req:?})");
        }
        reply
    }

    fn expect(&mut self, req: &str, want: &str) {
        let reply = self.request(req);
        if reply != want {
            panic!("bio-sim answered {reply:?} to {req:?}, not {want:?}");
        }
    }

    /// Runs the simulation for this many system clock cycles.
    pub fn run(&mut self, cycles: u64) {
        if let Some(limit) = self.limit {
            if self.cycles + cycles > limit {
                panic!("the simulated time limit ({:.0} us) has passed", limit as f64 / self.cycles_per_us);
            }
        }
        self.expect(&format!("run {cycles}"), &format!("ran {cycles}"));
        self.cycles += cycles;
    }

    /// A USB device model command ("usb ..." in bio-sim's README); returns
    /// the model's reply without the leading "usb".
    pub fn usb(&mut self, command: &str) -> String {
        let reply = self.request(&format!("usb {command}"));
        reply.strip_prefix("usb ").unwrap_or(&reply).to_string()
    }

    /// Ends the session; the simulator then finishes its run. Nothing more
    /// may be sent after this.
    pub fn stop(&mut self) {
        // The simulator says goodbye and closes; nothing more to check.
        let _ = writeln!(self.writer, "stop");
    }
}

fn hex(field: Option<&str>) -> u32 {
    let s = field.unwrap_or_default();
    u32::from_str_radix(s.trim_start_matches("0x"), 16)
        .unwrap_or_else(|_| panic!("bio-sim sent {s:?} where a hex word belongs"))
}

impl BioLink for SimLink {
    fn level(&mut self, fifo: usize) -> usize {
        let reply = self.request("flevel");
        (hex(reply.split_whitespace().nth(1)) >> (4 * fifo) & 0xF) as usize
    }

    fn write(&mut self, fifo: usize, words: &[u32]) {
        let mut req = format!("fifo_write {fifo}");
        for w in words {
            req.push_str(&format!(" 0x{w:08x}"));
        }
        self.expect(&req, &format!("wrote {fifo} {}", words.len()));
    }

    fn read(&mut self, fifo: usize, words: &mut [u32]) {
        let n = words.len();
        self.expect(&format!("fifo_read {fifo} {n}"), &format!("drain {fifo} {n}"));
        for w in words.iter_mut() {
            *w = hex(self.line().split_whitespace().nth(1));
        }
    }

    fn wait_us(&mut self, us: u32) {
        let cycles = (f64::from(us) * self.cycles_per_us).round() as u64;
        self.run(cycles.max(1));
    }

    /// bio-sim's `clock` request sets a core's divider as a config's
    /// "clock" command does; core 0 keeps running.
    fn set_bit_clock(&mut self, full_speed: bool) -> bool {
        let hz = bit_rate(full_speed);
        self.expect(&format!("clock 0 {hz}"), &format!("clock 0 {hz}"));
        true
    }

    /// The configuration's fclk, as given to `connect`.
    fn bio_clock_hz(&self) -> Option<u32> {
        Some((self.cycles_per_us * 1e6).round() as u32)
    }
}
