//! A USB 1.1 host on the Baochip-1x BIO.
//!
//! The BIO programs (bio-sim's sw/usb_host, usb_edge and usb_rx) put packets
//! on the wire and take them off it. Everything above that is here: the
//! command protocol to core 0 and the records from core 3 ([`bio`]), the
//! transfer logic that makes the BIO a cotton-usb-host host controller
//! ([`controller`]), and what to do with a device once it is enumerated
//! ([`app`]).
//!
//! The host CPU reaches the BIO through a [`link::BioLink`]: FIFOs and the
//! passing of time. On Xous, `hw::HwLink` is the chip's BIO. With the `sim`
//! feature, `sim::SimLink` is one that drives bio-sim, so the whole stack
//! runs against the simulated BIO.
//!
//! For bring-up, [`diag`] tests the BIO and the fixture step by step, below
//! any enumeration. On Xous, `api` is the service's message interface (the
//! console's `usbhost` command); it is all a client needs, so everything
//! else is behind the default `host` feature.

#[cfg(target_os = "xous")]
pub mod api;
#[cfg(feature = "host")]
pub mod app;
#[cfg(feature = "host")]
pub mod bio;
#[cfg(feature = "host")]
pub mod controller;
#[cfg(feature = "host")]
pub mod diag;
#[cfg(all(feature = "host", target_os = "xous"))]
pub mod hw;
#[cfg(feature = "host")]
pub mod link;
#[cfg(feature = "host")]
pub mod protocol;
#[cfg(feature = "sim")]
pub mod sim;
#[cfg(feature = "host")]
pub mod usb;
