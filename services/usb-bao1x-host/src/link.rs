//! The host CPU's view of the BIO: its FIFOs, and the passing of time. On
//! the chip these are register accesses and a sleep; in bio-sim they go over
//! the simulator's socket, and time passes only when the simulation runs.

pub trait BioLink {
    /// The words waiting in a FIFO (0 to 8).
    fn level(&mut self, fifo: usize) -> usize;

    /// Writes words to a FIFO. The caller has checked that there is room: a
    /// write to a full FIFO is lost.
    fn write(&mut self, fifo: usize, words: &[u32]);

    /// Reads `words.len()` words from a FIFO. The caller has checked that
    /// they are there.
    fn read(&mut self, fifo: usize, words: &mut [u32]);

    /// Lets this many microseconds pass.
    fn wait_us(&mut self, us: u32);

    /// Sets core 0's quantum clock to the bit rate of a speed: 12 MHz for
    /// full speed, 1.5 MHz for low speed. Core 0 may be restarted on the
    /// way, so PINS and SPEED must follow. Returns false if this link cannot
    /// change the clock; the host then stays at the speed it started with.
    fn set_bit_clock(&mut self, full_speed: bool) -> bool {
        let _ = full_speed;
        false
    }

    /// The BIO's clock in Hz, if this link knows it: the bus check compares
    /// core 0's bit period with it.
    fn bio_clock_hz(&self) -> Option<u32> {
        None
    }

    /// The FIFO levels and the event bits, if this link can read them
    /// (bio-sim's socket cannot).
    fn snapshot(&mut self) -> Option<Snapshot> {
        None
    }

    /// Has each core's program counter logged, if this link can (on the
    /// chip the BIO server logs them). Returns whether it did.
    fn log_cores(&mut self) -> bool {
        false
    }
}

/// What the host CPU can read of the BIO without asking a core.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct Snapshot {
    /// The words waiting in each FIFO (0 to 8).
    pub levels: [u8; 4],
    /// The event bits (see [`crate::protocol::events`]).
    pub events: u32,
}

/// Core 0's quantum clock for a speed, in Hz.
pub fn bit_rate(full_speed: bool) -> u32 {
    if full_speed { 12_000_000 } else { 1_500_000 }
}
