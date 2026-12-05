//! `usbhost`: asks the usb-bao1x-host service (the USB host on the BIO) how
//! the bus is doing and what the BIO looks like, runs its bus check again,
//! and turns the device's power off and on.

use usb_bao1x_host::api::{Opcode, UsbHost};

use crate::{CommonEnv, ShellCmdApi};

const HELP: &str = "usbhost status|stats|bio|check|power on|power off|log debug|log info
  status     the host's speed, the bus, the last device and the transfer counts
  stats      core 3's worst cases since the last time
  bio        the BIO's FIFO levels and event bits; the cores' PCs go to the log
  check      stop the host, run the bus check (a few seconds), start the host again
  power      turn the device off (the host stops) or on (the host starts)
  log        log every retry (debug), or only what happened (info)";

pub struct UsbHostCmd {
    /// Connected at the first use: the service may start after the console.
    service: Option<UsbHost>,
}

impl UsbHostCmd {
    pub fn new() -> Self { UsbHostCmd { service: None } }
}

impl<'a> ShellCmdApi<'a> for UsbHostCmd {
    cmd_api!(usbhost);

    fn process(&mut self, args: String, _env: &mut CommonEnv) -> Result<Option<String>, xous::Error> {
        let mut tokens = args.split_whitespace();
        let op = match (tokens.next(), tokens.next()) {
            (Some("status"), None) => Opcode::Status,
            (Some("stats"), None) => Opcode::Stats,
            (Some("bio"), None) => Opcode::Snapshot,
            (Some("check"), None) => Opcode::Check,
            (Some("power"), Some("on")) => Opcode::PowerOn,
            (Some("power"), Some("off")) => Opcode::PowerOff,
            (Some("log"), Some("debug")) => Opcode::LogDebug,
            (Some("log"), Some("info")) => Opcode::LogInfo,
            _ => return Ok(Some(HELP.into())),
        };
        if self.service.is_none() {
            self.service = UsbHost::connect().ok();
        }
        let Some(service) = &self.service else {
            return Ok(Some("usb-bao1x-host is not running (is it in the image?)".into()));
        };
        let reply = match service.request(op) {
            Ok(text) => text,
            Err(e) => format!("usb-bao1x-host did not answer: {e:?}"),
        };
        Ok(Some(reply))
    }
}
