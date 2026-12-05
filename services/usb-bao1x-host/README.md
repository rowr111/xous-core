# usb-bao1x-host

A USB 1.1 host on the Baochip-1x BIO, at full speed (12 Mbps) or low speed
(1.5 Mbps), with [cotton-usb-host](https://crates.io/crates/cotton-usb-host)
on top. It has two drivers: a HID boot keyboard, whose keystrokes go to the
log, and USB mass storage (bulk-only), of which it reads the capacity and
block 0.

The BIO does the part of USB with a deadline of a few bit times: the bits
on the wire, the frame timer, waiting for the device's answer, and the ACK.
Everything that can wait a frame (what to send, data toggles, retries, the
stages of a control transfer, interrupt polling) runs here, on the host CPU.

## Layers

| Module | What it does |
| --- | --- |
| `usb` | CRC5 and CRC16, token and DATA packets |
| `protocol` | the BIO programs' command words and replies, and the packet records core 3 sends on FIFO3 |
| `link` | `BioLink`: what the host CPU needs from the BIO (FIFO levels, reads and writes, waiting) |
| `bio` | `Bio`: the commands to core 0 (PINS, SPEED, POWER, SOF, RESET, STATUS, RX, XFER) and the answers from core 3 |
| `controller` | `BioHostController`: cotton's `HostController`, one XFER per transaction |
| `app` | telling devices apart from their descriptors, configuring them, and the two drivers |
| `diag` | the bus check: the BIO and the fixture tested step by step, for bring-up |
| `api` | (Xous) the service's messages, for the console's `usbhost` command |
| `sim` | (feature `sim`) `SimLink`, a `BioLink` over bio-sim's driven socket |
| `bin/bio-sim-host.rs` | (feature `sim`) a runner that checks the whole stack against bio-sim |

Everything but `api` is behind the default feature `host`. dabao-console
depends on the crate with `default-features = false`, so it gets the
message interface without the USB stack.

## The BIO programs

The programs are developed in bio-sim (branch `usb-host`), in `sw/usb_host`
(core 0: transmit, frame timer, transactions, the ACK), `sw/usb_edge` (cores
1 and 2: edge timestamps on D+ and D-) and `sw/usb_rx` (core 3: decoding,
CRC, the ACK decision). Their READMEs describe the command protocol, which
`protocol.rs` follows (version 3).

Core 0 runs from a quantum clock of 12 MHz (full speed) or 1.5 MHz (low
speed), cores 1 and 2 are clocked by falling edges on D+ and D-, and the
inputs of D+ and D- are inverted. A full speed host cannot talk to a low
speed device and the other way round: the speed is chosen when the programs
are loaded.

## Design

- **One thread.** The controller and the streams it hands out share the BIO
  through an `Rc<RefCell<..>>`. Every operation finishes before its future
  first returns, so no borrow is held across an await, and a blocking
  executor (`futures::executor::block_on`) runs it all.
- **A transaction is one XFER.** The token (and DATA for OUT and SETUP) goes
  to core 0 as one burst. Core 0 waits up to 16 bit times for the answer,
  and core 3 ACKs good DATA0 or DATA1 by itself. The reply says how it went
  (ACKed, another answer, timeout, or an answer too long to be ours), and
  the answer comes from FIFO3.
- **Transfers.** Toggles are checked here. DATA with the previous toggle is
  a repeat (our ACK got lost); the BIO ACKed it again, and the data is
  dropped. A NAK is retried for as long as the device may take, counted in
  frames: `Config::control_nak_ms` (5 s, USB 2.0's limit for a standard
  request) for endpoint 0, `Config::bulk_nak_ms` (30 s) for the others. No
  answer or a broken one is retried, and the third in a row ends the
  transfer; a NAK between them starts the count again. A short
  packet ends an IN data stage, and a bulk OUT transfer that fills its last
  packet ends with a zero-length one.
- **Interrupt endpoints** are polled once per interval, using the frame
  number core 0 reports in STATUS. `Config::max_interval_frames` can make
  that more often than the driver asks.
- **Device detection** reads the idle bus state from STATUS (D+ high: full
  speed, D- high: low speed), with 100 ms of debounce.
- **Speed.** The host starts at full speed. For a device of the other
  speed it changes core 0's clock (`BioLink::set_bit_clock`) and sends PINS
  and SPEED again. PINS turns the device's power off, so it attaches again,
  now at the right speed. Cores 1 to 3 follow core 0.
- **The reset.** Core 0 times the whole bus reset (`Config::reset_us`,
  50 ms, what USB 2.0 asks of a root port), and the SOFs (or keep-alives)
  start right after it, through the 50 ms cotton then waits: a device
  suspends after 3 ms of idle bus.
- **The keyboard driver** sends SET_PROTOCOL (boot) and SET_IDLE (0) before
  polling, which cotton-usb-host-hid does not. A keyboard may STALL SET_IDLE.

Not supported: hubs, isochronous endpoints, more than one device, and
packets over 64 bytes.

## On the chip

    cargo xtask dabao dabao-console usb-bao1x-host --app-feature bio-usb-host
    git checkout -- loader/src/platform/bao1x/link.x   # xtask rewrites it

`--app-feature bio-usb-host` leaves dabao-console's BIO loader (`bio`) out:
it claims a BIO core, FIFO0 and pins at boot, and this service needs all of
the BIO. (On dabao, `--feature` goes only to the services in `xous.uf2`, so
it would stop the build.)

`hw::HwLink` claims all four BIO cores and FIFOs and the fixture's pins
(`Pins::DABAO`: D+ BIO18, D- BIO17, DIR BIO23, power BIO19) from the BIO
server, loads the programs (`src/hw/usb_*.rs`, generated by bio-sim's BIO
build and copied unchanged), and reaches the FIFOs through the windows the
server maps in. Waits under a millisecond spin; longer ones sleep. A change
of speed loads core 0 again, as the server sets a core's clock only then.

Before the host starts, the service runs the bus check and logs one line per
step, with PASS or FAIL and, on a failure, a hint:

1. the BIO programs answer (core 3 with a STATS record on FIFO3), and core
   0's bit period matches the BIO clock;
2. with the device's power off, both lines are low;
3. with it on, a pull-up shows a device and its speed (the check moves to
   that speed);
4. a bus reset, then SOFs (keep-alives at low speed), one per millisecond;
5. GET_DESCRIPTOR(device, 8) to address 0, each try logged;
6. core 3's worst-case decoding times in step 5, and no dropped packets.

Records core 3 sends that answer nothing (strays) are logged as they come,
and a step's line ends with how many came during it.

The first failure ends the check, and the host starts anyway. With no
device plugged in, step 3 fails, which is expected. When core 3 has not
sent something it should have (the STATS record, or an answer it decoded),
the check logs what the host CPU can see of the BIO (`BioLink::snapshot`:
the FIFO levels and the event bits, read through the FIFO3 window) three
times, has the BIO server log each core's program counter, and picks the
hint from that.

dabao-console's `usbhost` command talks to the running service:

| Command | What it does |
| --- | --- |
| `usbhost status` | the speed, the line state, the device's power, the frames, the last device, the counters |
| `usbhost stats` | core 3's worst cases since the last time |
| `usbhost bio` | the BIO's FIFO levels and event bits, three times 1 ms apart; the cores' program counters go to the log |
| `usbhost check` | stops the host, runs the bus check, starts the host again |
| `usbhost power off` / `on` | turns the device off (the host stops) or on (the host starts) |
| `usbhost log debug` / `info` | logs every retry, or only what happened |

On its first run on a chip the bus check passed steps 1 to 4 and stopped at
step 5: core 3 decoded the answers, but nothing it sent reached the host.
The cause was in bao1x-hal (`bio_hw.rs` cleared the edge cores' use_extclk
bits when it set up core 3), fixed since. On the third run the host
enumerated a flash stick and read its capacity and block 0. Step 6 failed
there because core 3's worst cases included stray records from after
step 4's bus reset; it now covers step 5 alone. The bring-up runbook is in
the bio-usb-bench repository
(BRINGUP.md).

## Running against bio-sim

The runner needs bio-sim built in WSL (`make build`, and the three BIO
programs built as described in bio-sim's `sw/README.md`). The simulation is
slow (here, about 4 seconds of wall time per millisecond of bus time at low
speed and 18 at full speed, where there is more traffic over the socket), so
the runner shortens the stack's own waits (`--us-per-ms`) and the bus reset.

    # in WSL, from bio-sim: the keyboard, low speed
    build/bio_sim configs/usb_xact_ls.jsonc
    # on Windows, from xous-core
    cargo run -p usb-bao1x-host --features sim --bin bio-sim-host -- --speed low

    # the mass storage device, full speed
    build/bio_sim configs/usb_xact_fs.jsonc
    cargo run -p usb-bao1x-host --features sim --bin bio-sim-host -- --speed full

The runner sets core 0's clock itself, with the driven socket's `clock`
request, so `--speed full` against the keyboard checks the change of
speed. `--faults` allows retries, for configs whose device breaks answers
on purpose; `--debug` logs each retry. The runner prints PASS or FAIL, the
XFER outcomes, core 3's worst-case timing and the device model's counts.

`--check` runs the bus check instead. `--model CMD` sends the device model
a command first (`detach`, `set skew_ns 50`), and `--pwr-on-high`,
`--dir-high` and `--no-invert` get the fixture wrong on purpose, to see
which step fails and what its hint says. `--pins DP,DM,DIR,PWR` moves the
four pins off the Dabao's (D+ and D- must be next to each other, in
either order), for a config whose device, edge clocks and `i_inv` use the
same ones.

In the bio-usb-bench repository, `scripts/rust_host.py` runs five host cases
(each device, clean and with one answer in five broken, and the keyboard
with the host starting at full speed) and checks the simulator's own error
count too. Its `check_` cases run the bus check on a healthy fixture and on
broken ones, and check the step that fails and its hint. One of them breaks
FIFO3's room event in bio-sim's config, the fault that gives the first chip
run's log; another clears the edge cores' use_extclk bits, as the HAL did
on the second. bio-sim's socket cannot read the event bits, so there the
check logs no snapshot. Its `pins_` cases run the host with the four pins
elsewhere: at both ends of the BIO's 32, D+ below D-, and DIR on pin 31;
one gives core 0 data pins that are not neighbours, which it must refuse.

`cargo test -p usb-bao1x-host` runs the unit tests, which need no simulator.
