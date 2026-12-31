//! Narrow UVC 1.1 negotiation for Raptor IR. Never detach a kernel driver.
use super::stereo::Eye;
use nusb::{
    Device, Endpoint, MaybeFuture,
    descriptors::ConfigurationDescriptor,
    transfer::{Bulk, ControlIn, ControlOut, ControlType, In, Recipient},
};
use std::{io, time::Duration};
const INTERVAL: u32 = 200_000;
const TIMEOUT: Duration = Duration::from_millis(500);
pub(super) fn supported(config: ConfigurationDescriptor<'_>) -> bool {
    supported_eye(config, Eye::Left)
}
impl Eye {
    fn stream(self) -> u8 {
        match self {
            Self::Left => 1,
            Self::Right => 3,
        }
    }
    fn endpoint(self) -> u8 {
        match self {
            Self::Left => 0x81,
            Self::Right => 0x82,
        }
    }
    fn format(self) -> u8 {
        match self {
            Self::Left => 4,
            Self::Right => 3,
        }
    }
}
pub(crate) fn supported_eye(config: ConfigurationDescriptor<'_>, eye: Eye) -> bool {
    let mut vc = false;
    let mut vs = false;
    for iface in config
        .interface_alt_settings()
        .filter(|i| i.class() == 14 && i.alternate_setting() == 0)
    {
        match (iface.interface_number(), iface.subclass()) {
            (n, 1) if n == eye.stream() - 1 => {
                vc = iface
                    .descriptors()
                    .any(|d| matches!(d.as_bytes(), [13, 36, 1, 16, 1, _, _, _, _, _, _, 1, vs] if *vs == eye.stream()))
            }
            (n, 2) if n == eye.stream() => {
                let mut header = false;
                let (mut mjpeg, mut frame, mut bulk) = (false, false, false);
                for desc in iface.descriptors() {
                    let bytes = desc.as_bytes();
                    match bytes {
                        [14, 36, 1, _, _, _, ep, ..] if *ep == eye.endpoint() => header = true,
                        [_, 36, 4 | 6 | 16, ..] => mjpeg = matches!(bytes, [11, 36, 6, id, ..] if *id == eye.format()),
                        [_, 36, 7, 5, _, 128, 7, 176, 4, ..] if mjpeg && bytes.len() >= 26 => {
                            frame = bytes[17..21] == (super::MAX_FRAME as u32).to_le_bytes()
                                && bytes.len() == 26 + 4 * usize::from(bytes[25])
                                && bytes[26..]
                                    .as_chunks::<4>()
                                    .0
                                    .contains(&INTERVAL.to_le_bytes());
                        }
                        [7, 5, ep, 2, 0, 4, _] if *ep == eye.endpoint() => bulk = true,
                        _ => (),
                    }
                }
                vs = header && frame && bulk;
            }
            _ => (),
        }
    }
    vc && vs
}
#[derive(Clone, Copy)]
enum Op {
    Get,
    Probe([u8; 34]),
    Commit([u8; 34]),
}
fn exchange(eye: Eye, mut control: impl FnMut(Op) -> io::Result<Vec<u8>>) -> io::Result<()> {
    let get = |v: Vec<u8>| {
        <[u8; 34]>::try_from(v).map_err(|_| {
            io::Error::new(
                io::ErrorKind::InvalidData,
                "invalid IR UVC 1.1 probe length",
            )
        })
    };
    let mut request = get(control(Op::Get)?)?;
    request[0] |= 1;
    request[2..4].copy_from_slice(&[eye.format(), 5]);
    request[4..8].copy_from_slice(&INTERVAL.to_le_bytes());
    control(Op::Probe(request))?;
    let response = get(control(Op::Get)?)?;
    if response[2..8] != request[2..8]
        || response[18..22] != (super::MAX_FRAME as u32).to_le_bytes()
        || response[22..26] != (super::queue::SIZE as u32).to_le_bytes()
    {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            "IR probe mismatch: expected MJPG 1920x1200 @50, 12288-byte transfers",
        ));
    }
    control(Op::Commit(response))?;
    Ok(())
}
/// Only for an externally reserved device with cooling already enabled and emitters off.
/// Does not detach uvcvideo or configure scanner XU properties. The returned endpoint
/// holds the interface claim. A failed COMMIT must not be retried automatically.
pub fn prepare(device: &Device, firmware: (u32, u32, u32)) -> io::Result<Endpoint<Bulk, In>> {
    prepare_eye(device, firmware, Eye::Left)
}
/// Same prerequisites as `prepare`. Both streaming interfaces must already be free.
pub fn prepare_eye(
    device: &Device,
    firmware: (u32, u32, u32),
    eye: Eye,
) -> io::Result<Endpoint<Bulk, In>> {
    let id = device.device_descriptor();
    if (id.vendor_id(), id.product_id(), firmware) != (0x2bc5, 0x06a8, (1, 5, 9))
        || !device
            .active_configuration()
            .is_ok_and(|cfg| supported_eye(cfg, eye))
    {
        return Err(io::Error::new(
            io::ErrorKind::Unsupported,
            "unexpected Raptor IR configuration",
        ));
    }
    let iface = device
        .claim_interface(eye.stream())
        .wait()
        .map_err(io::Error::other)?;
    if !iface
        .descriptor()
        .is_some_and(|d| d.alternate_setting() == 0)
    {
        return Err(io::ErrorKind::Unsupported.into());
    }
    let endpoint = iface
        .endpoint::<Bulk, In>(eye.endpoint())
        .map_err(io::Error::other)?;
    exchange(eye, |op| match op {
        Op::Get => Ok(iface
            .control_in(
                ControlIn {
                    control_type: ControlType::Class,
                    recipient: Recipient::Interface,
                    request: 0x81,
                    value: 0x0100,
                    index: u16::from(eye.stream()),
                    length: 34,
                },
                TIMEOUT,
            )
            .wait()?),
        Op::Probe(data) | Op::Commit(data) => {
            iface
                .control_out(
                    ControlOut {
                        control_type: ControlType::Class,
                        recipient: Recipient::Interface,
                        request: 1,
                        value: if matches!(op, Op::Probe(_)) {
                            0x0100
                        } else {
                            0x0200
                        },
                        index: u16::from(eye.stream()),
                        data: &data,
                    },
                    TIMEOUT,
                )
                .wait()?;
            Ok(vec![])
        }
    })?;
    Ok(endpoint)
}

#[cfg(test)]
mod tests;
