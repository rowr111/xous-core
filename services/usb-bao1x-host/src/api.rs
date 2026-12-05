//! The service's message interface, for the console's `usbhost` command.
//! Every request is a lent buffer that comes back with a text reply.

use num_traits::ToPrimitive;
use xous_ipc::Buffer;

/// The name the service registers with xous-names.
pub const SERVER_NAME: &str = "_USB host on the BIO_";

/// Room for a reply: the bus check's report is the longest, under 3 KiB.
pub const REPLY_BYTES: usize = 8192;

#[derive(num_derive::FromPrimitive, num_derive::ToPrimitive, Copy, Clone, Debug, PartialEq, Eq)]
pub enum Opcode {
    /// The speed, the line state, the device's power, the frames, the last
    /// device and the counters. The host keeps running.
    Status = 0,
    /// Core 3's statistics since the last time. The host keeps running.
    Stats = 1,
    /// Stops the host, runs the bus check, then starts the host again.
    Check = 2,
    /// Stops the host and turns the device's power off until `PowerOn`.
    PowerOff = 3,
    /// Turns the device's power on and starts the host (a power cycle if it
    /// was running).
    PowerOn = 4,
    /// Logs at Debug level, which shows every retry.
    LogDebug = 5,
    /// Logs at Info level again.
    LogInfo = 6,
    /// What the host CPU can see of the BIO: the FIFO levels and the event
    /// bits, three times 1 ms apart; the BIO server logs the cores' program
    /// counters. The host keeps running.
    Snapshot = 7,
}

/// A reply.
#[derive(Default, rkyv::Archive, rkyv::Serialize, rkyv::Deserialize)]
pub struct Text {
    pub text: String,
}

/// A connection to the service.
pub struct UsbHost {
    conn: xous::CID,
}

impl UsbHost {
    /// Connects to the service, or fails at once if it is not running.
    pub fn connect() -> Result<Self, xous::Error> {
        let xns = xous_names::XousNames::new()?;
        Ok(UsbHost { conn: xns.request_connection(SERVER_NAME)? })
    }

    /// Sends a request and waits for its reply. The bus check takes a few
    /// seconds.
    pub fn request(&self, op: Opcode) -> Result<String, xous::Error> {
        let mut buf = Buffer::new(REPLY_BYTES);
        buf.replace(Text::default()).map_err(|_| xous::Error::InternalError)?;
        buf.lend_mut(self.conn, op.to_u32().unwrap())?;
        let reply = buf.to_original::<Text, _>().map_err(|_| xous::Error::InternalError)?;
        Ok(reply.text)
    }
}
