//! What the host does with a device: enumerate it, tell what it is from its
//! descriptors, configure it, and run its driver. Two drivers so far: a boot
//! keyboard, whose keystrokes go to the log, and mass storage, of which it
//! reads the capacity and the first sector.

use std::ops::ControlFlow;
use std::pin::pin;

use cotton_scsi::{PeripheralType, ScsiDevice};
use cotton_usb_host::host_controller::{DataPhase, HostController, UsbError};
use cotton_usb_host::usb_bus::{DeviceEvent, DeviceInfo, UsbBus, UsbDevice};
use cotton_usb_host::wire::{
    CLASS_REQUEST, ConfigurationDescriptor, DescriptorVisitor, EndpointDescriptor, HOST_TO_DEVICE,
    InterfaceDescriptor, RECIPIENT_INTERFACE, SetupPacket,
};
use cotton_usb_host_hid::Hid;
use cotton_usb_host_msc::MassStorage;
use futures::{Stream, StreamExt};

use crate::controller::usb_error_name;

/// A configured device, ready for its driver.
pub enum Attached {
    /// A HID boot keyboard, with its interrupt IN endpoint.
    Keyboard { device: UsbDevice, interface: u8, endpoint: u8 },
    /// A mass storage device (bulk-only transport).
    MassStorage(UsbDevice),
    /// Something there is no driver for (left unconfigured).
    Other(DeviceInfo),
}

/// What the descriptors say the device is.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
enum Kind {
    Keyboard { configuration: u8, interface: u8, endpoint: u8 },
    MassStorage { configuration: u8 },
}

/// Looks through the configuration descriptors for the first interface it
/// has a driver for.
#[derive(Default)]
struct Identify {
    configuration: u8,
    interface: Option<InterfaceDescriptor>,
    found: Option<Kind>,
}

const CLASS_HID: u8 = 3;
const SUBCLASS_BOOT: u8 = 1;
const PROTOCOL_KEYBOARD: u8 = 1;
const CLASS_MASS_STORAGE: u8 = 8;
const PROTOCOL_BULK_ONLY: u8 = 0x50;

impl DescriptorVisitor for Identify {
    fn on_configuration(&mut self, c: &ConfigurationDescriptor) {
        self.configuration = c.bConfigurationValue;
    }

    fn on_interface(&mut self, i: &InterfaceDescriptor) {
        self.interface = Some(*i);
        if self.found.is_none()
            && i.bInterfaceClass == CLASS_MASS_STORAGE
            && i.bInterfaceProtocol == PROTOCOL_BULK_ONLY
        {
            self.found = Some(Kind::MassStorage { configuration: self.configuration });
        }
    }

    fn on_endpoint(&mut self, e: &EndpointDescriptor) {
        let Some(i) = self.interface else { return };
        let interrupt_in = e.bEndpointAddress & 0x80 != 0 && e.bmAttributes & 3 == 3;
        if self.found.is_none()
            && interrupt_in
            && (i.bInterfaceClass, i.bInterfaceSubClass, i.bInterfaceProtocol)
                == (CLASS_HID, SUBCLASS_BOOT, PROTOCOL_KEYBOARD)
        {
            self.found = Some(Kind::Keyboard {
                configuration: self.configuration,
                interface: i.bInterfaceNumber,
                endpoint: e.bEndpointAddress & 0x0F,
            });
        }
    }
}

/// Waits for the next device on the root port, then enumerates, identifies
/// and configures it. Enumeration errors go to the log, and it waits for the
/// next attach.
pub async fn next_device<HC: HostController>(
    bus: &UsbBus<HC>,
    events: &mut (impl Stream<Item = DeviceEvent> + Unpin),
) -> Option<Attached> {
    loop {
        match events.next().await? {
            DeviceEvent::Connect(device, info) => {
                log::info!(
                    "device {:04x}:{:04x} (class {:02x}) at address {}",
                    info.vid,
                    info.pid,
                    info.class,
                    device.address()
                );
                let mut id = Identify::default();
                if let Err(e) = bus.get_configuration(&device, &mut id).await {
                    log::warn!("reading the configuration: {}", usb_error_name(e));
                    continue;
                }
                let Some(kind) = id.found else {
                    return Some(Attached::Other(info));
                };
                let (Kind::Keyboard { configuration, .. } | Kind::MassStorage { configuration }) = kind;
                match bus.configure(device, configuration).await {
                    Ok(device) => {
                        return Some(match kind {
                            Kind::Keyboard { interface, endpoint, .. } => {
                                Attached::Keyboard { device, interface, endpoint }
                            }
                            Kind::MassStorage { .. } => Attached::MassStorage(device),
                        });
                    }
                    Err(e) => log::warn!("configuring: {}", usb_error_name(e)),
                }
            }
            DeviceEvent::Disconnect(_) => log::info!("device gone"),
            DeviceEvent::EnumerationError(_, _, e) => log::warn!("enumeration failed: {}", usb_error_name(e)),
            DeviceEvent::HubConnect(_) | DeviceEvent::None => {}
        }
    }
}

/// A key pressed on a boot keyboard.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum Key {
    Char(char),
    /// A key with no character (in the US layout): its HID usage ID.
    Other(u8),
}

/// Turns boot keyboard reports (HID 1.11 appendix B.1) into key presses.
#[derive(Default)]
pub struct KeyboardState {
    held: [u8; 6],
}

impl KeyboardState {
    /// The keys pressed since the last report.
    pub fn press(&mut self, report: &[u8; 8]) -> Vec<Key> {
        let shift = report[0] & 0x22 != 0;
        let keys: Vec<Key> = report[2..]
            .iter()
            // 0 is no key, 1 to 3 are the keyboard's error codes.
            .filter(|&&u| u > 3 && !self.held.contains(&u))
            .map(|&u| usage_char(u, shift).map_or(Key::Other(u), Key::Char))
            .collect();
        self.held.copy_from_slice(&report[2..]);
        keys
    }
}

/// The character of a HID keyboard usage (HID usage tables, section 10),
/// US layout.
fn usage_char(usage: u8, shift: bool) -> Option<char> {
    const DIGITS: &[u8; 10] = b"1234567890";
    const SHIFTED_DIGITS: &[u8; 10] = b"!@#$%^&*()";
    const PUNCT: &[u8; 11] = b"-=[]\\#;'`,.";
    const SHIFTED_PUNCT: &[u8; 11] = b"_+{}|~:\"~<>";
    let c = match usage {
        0x04..=0x1D => {
            let c = b'a' + (usage - 0x04);
            if shift { c.to_ascii_uppercase() } else { c }
        }
        0x1E..=0x27 => (if shift { SHIFTED_DIGITS } else { DIGITS })[usize::from(usage - 0x1E)],
        0x28 => b'\n',
        0x2A => 0x08, // backspace
        0x2B => b'\t',
        0x2C => b' ',
        0x2D..=0x37 => (if shift { SHIFTED_PUNCT } else { PUNCT })[usize::from(usage - 0x2D)],
        0x38 => {
            if shift {
                b'?'
            } else {
                b'/'
            }
        }
        _ => return None,
    };
    Some(char::from(c))
}

/// Runs a boot keyboard: switches it to the boot protocol, then polls it
/// and hands each key press to `on_key` (after logging it), until `on_key`
/// says stop. Returns an error if the endpoint stops answering.
pub async fn keyboard<HC: HostController>(
    bus: &UsbBus<HC>,
    device: UsbDevice,
    interface: u8,
    endpoint: u8,
    mut on_key: impl FnMut(Key) -> ControlFlow<()>,
) -> Result<(), UsbError> {
    const SET_IDLE: u8 = 0x0A;
    const SET_PROTOCOL: u8 = 0x0B;
    let request = |b_request| SetupPacket {
        bmRequestType: HOST_TO_DEVICE | CLASS_REQUEST | RECIPIENT_INTERFACE,
        bRequest: b_request,
        wValue: 0,
        wIndex: u16::from(interface),
        wLength: 0,
    };
    // Boot protocol (HID 1.11 section 7.2.6), whose reports have a known
    // layout, and a report only when something changes (section 7.2.4;
    // optional, so a STALL is fine).
    bus.control_transfer(&device, request(SET_PROTOCOL), DataPhase::None).await?;
    match bus.control_transfer(&device, request(SET_IDLE), DataPhase::None).await {
        Ok(_) | Err(UsbError::Stall) => {}
        Err(e) => return Err(e),
    }
    let mut hid = Hid::new(bus, device, endpoint)?;
    let mut reports = pin!(hid.handle());
    let mut state = KeyboardState::default();
    while let Some(report) = reports.next().await {
        for key in state.press(&report.bytes) {
            match key {
                Key::Char(c) => log::info!("key {c:?}"),
                Key::Other(u) => log::info!("key usage 0x{u:02x}"),
            }
            if on_key(key).is_break() {
                return Ok(());
            }
        }
    }
    Err(UsbError::ProtocolError)
}

/// What a mass storage device said about itself.
pub struct Disk {
    pub peripheral_type: PeripheralType,
    pub removable: bool,
    pub last_block: u32,
    pub block_size: u32,
    /// Block 0.
    pub first_block: Vec<u8>,
}

/// cotton-scsi's errors, which have `Debug` only with its `std` feature.
pub fn scsi_error_text(e: &cotton_scsi::Error<UsbError>) -> String {
    match e {
        cotton_scsi::Error::CommandFailed => "command failed".into(),
        cotton_scsi::Error::ProtocolError => "protocol error".into(),
        cotton_scsi::Error::Transport(u) => usb_error_name(*u).into(),
        cotton_scsi::Error::Scsi(_) => "SCSI error (see REQUEST SENSE)".into(),
        _ => "SCSI error".into(),
    }
}

/// Reads what a mass storage device is, how big, and its first block.
pub async fn mass_storage<HC: HostController>(
    bus: &UsbBus<HC>,
    device: UsbDevice,
) -> Result<Disk, cotton_scsi::Error<UsbError>> {
    let msc = MassStorage::new(bus, device).map_err(cotton_scsi::Error::Transport)?;
    let mut scsi = ScsiDevice::new(msc);
    let inquiry = scsi.inquiry().await?;
    let (last_block, block_size) = scsi.read_capacity_10().await?;
    log::info!(
        "mass storage: {} blocks of {} bytes{}",
        u64::from(last_block) + 1,
        block_size,
        if inquiry.is_removable { ", removable" } else { "" }
    );
    let mut first_block = vec![0u8; block_size as usize];
    scsi.read_10(0, 1, &mut first_block).await?;
    log::info!(
        "block 0: {:02x?}...{:02x?}",
        &first_block[..16.min(first_block.len())],
        &first_block[first_block.len().saturating_sub(2)..]
    );
    Ok(Disk {
        peripheral_type: inquiry.peripheral_type,
        removable: inquiry.is_removable,
        last_block,
        block_size,
        first_block,
    })
}

#[cfg(test)]
mod tests {
    use cotton_usb_host::wire::parse_descriptors;

    use super::*;

    fn identify(descriptors: &[u8]) -> Option<Kind> {
        let mut id = Identify::default();
        parse_descriptors(descriptors, &mut id);
        id.found
    }

    #[rustfmt::skip]
    const KEYBOARD: &[u8] = &[
        0x09, 0x02, 0x3B, 0x00, 0x02, 0x01, 0x00, 0xA0, 0x31,
        // boot keyboard, its HID descriptor and interrupt IN 1
        0x09, 0x04, 0x00, 0x00, 0x01, 0x03, 0x01, 0x01, 0x00,
        0x09, 0x21, 0x10, 0x01, 0x00, 0x01, 0x22, 0x3F, 0x00,
        0x07, 0x05, 0x81, 0x03, 0x08, 0x00, 0x0A,
        // a HID interface that is not a boot one, interrupt IN 2
        0x09, 0x04, 0x01, 0x00, 0x01, 0x03, 0x00, 0x00, 0x00,
        0x09, 0x21, 0x10, 0x01, 0x00, 0x01, 0x22, 0x20, 0x00,
        0x07, 0x05, 0x82, 0x03, 0x08, 0x00, 0x0A,
    ];

    #[test]
    fn finds_the_boot_keyboard() {
        assert_eq!(identify(KEYBOARD), Some(Kind::Keyboard { configuration: 1, interface: 0, endpoint: 1 }));
    }

    #[test]
    fn a_boot_mouse_is_not_a_keyboard() {
        #[rustfmt::skip]
        let combo: &[u8] = &[
            0x09, 0x02, 0x3B, 0x00, 0x02, 0x02, 0x00, 0xA0, 0x31,
            // boot mouse, interrupt IN 1
            0x09, 0x04, 0x00, 0x00, 0x01, 0x03, 0x01, 0x02, 0x00,
            0x09, 0x21, 0x10, 0x01, 0x00, 0x01, 0x22, 0x34, 0x00,
            0x07, 0x05, 0x81, 0x03, 0x04, 0x00, 0x0A,
            // boot keyboard, with an interrupt OUT before its IN
            0x09, 0x04, 0x01, 0x00, 0x02, 0x03, 0x01, 0x01, 0x00,
            0x09, 0x21, 0x10, 0x01, 0x00, 0x01, 0x22, 0x3F, 0x00,
            0x07, 0x05, 0x03, 0x03, 0x08, 0x00, 0x0A,
            0x07, 0x05, 0x82, 0x03, 0x08, 0x00, 0x0A,
        ];
        assert_eq!(identify(combo), Some(Kind::Keyboard { configuration: 2, interface: 1, endpoint: 2 }));
    }

    #[test]
    fn finds_bulk_only_mass_storage() {
        // bio-sim's msc model: SCSI transparent command set, bulk-only.
        #[rustfmt::skip]
        let msc: &[u8] = &[
            0x09, 0x02, 0x20, 0x00, 0x01, 0x01, 0x00, 0x80, 0x32,
            0x09, 0x04, 0x00, 0x00, 0x02, 0x08, 0x06, 0x50, 0x00,
            0x07, 0x05, 0x81, 0x02, 0x40, 0x00, 0x00,
            0x07, 0x05, 0x02, 0x02, 0x40, 0x00, 0x00,
        ];
        assert_eq!(identify(msc), Some(Kind::MassStorage { configuration: 1 }));
        // CBI transport (protocol 0): no driver.
        let mut cbi = msc.to_vec();
        cbi[16] = 0x00;
        assert_eq!(identify(&cbi), None);
    }

    fn report(modifiers: u8, keys: &[u8]) -> [u8; 8] {
        let mut r = [0u8; 8];
        r[0] = modifiers;
        r[2..2 + keys.len()].copy_from_slice(keys);
        r
    }

    #[test]
    fn reports_become_key_presses() {
        let mut k = KeyboardState::default();
        // Left shift + h, release, i.
        assert_eq!(k.press(&report(0x02, &[0x0B])), [Key::Char('H')]);
        assert_eq!(k.press(&report(0, &[])), []);
        assert_eq!(k.press(&report(0, &[0x0C])), [Key::Char('i')]);
        // a and b together; a goes up while b stays down; then c.
        assert_eq!(k.press(&report(0, &[0x04, 0x05])), [Key::Char('a'), Key::Char('b')]);
        assert_eq!(k.press(&report(0, &[0x05])), []);
        assert_eq!(k.press(&report(0, &[0x05, 0x06])), [Key::Char('c')]);
        // Right shift, and keys with no character.
        assert_eq!(k.press(&report(0x20, &[0x1E])), [Key::Char('!')]);
        assert_eq!(k.press(&report(0, &[0x3A])), [Key::Other(0x3A)]); // F1
        // Too many keys at once: the keyboard reports ErrorRollOver.
        assert_eq!(k.press(&report(0, &[1, 1, 1, 1, 1, 1])), []);
    }

    #[test]
    fn every_printable_character_has_a_key() {
        for c in ' '..='~' {
            let typed = (0..=255u8).any(|u| [false, true].iter().any(|&s| usage_char(u, s) == Some(c)));
            assert!(typed, "no key types {c:?}");
        }
        assert_eq!(usage_char(0x28, false), Some('\n'));
        assert_eq!(usage_char(0x31, true), Some('|'));
        assert_eq!(usage_char(0x38, true), Some('?'));
    }
}
