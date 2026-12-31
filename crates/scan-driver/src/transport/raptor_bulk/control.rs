//! Emergency off and readback while the IR1 V4L2 node is absent.
use crate::transport::orbbec_xu::{
    ORBBEC_XU_UNIT, OrbbecXuClient, PROP_EMITTER_ENABLE, PROP_LASER_ENABLE_V14, PROP_LASER_STROBE,
    XU_SEL_64, XuPort,
};
use nusb::{
    Device, Interface, MaybeFuture,
    transfer::{ControlIn, ControlOut, ControlType, Recipient},
};
use std::{io, time::Duration};
const TIMEOUT: Duration = Duration::from_millis(250);
fn exact(data: Vec<u8>) -> io::Result<Vec<u8>> {
    if data.len() != 64 {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            "invalid VC0 XU response length",
        ));
    }
    Ok(data)
}
fn verified_shutdown(
    writes: io::Result<()>,
    mut disable: impl FnMut(u32) -> io::Result<()>,
    mut verify: impl FnMut() -> io::Result<()>,
) -> io::Result<()> {
    let Err(first) = writes.and(verify()) else {
        return Ok(());
    };
    // One emergency pass while both streams are still claimed. A transient
    // failure remains a safety alarm even if the second readback succeeds.
    let mut retry = Ok(());
    for prop in [
        PROP_LASER_STROBE,
        PROP_LASER_ENABLE_V14,
        PROP_EMITTER_ENABLE,
    ] {
        retry = retry.and(disable(prop));
    }
    let retry = retry.and(verify());
    Err(io::Error::other(format!(
        "{first}; emergency off: {retry:?}"
    )))
}
/// Only for the validated direct Raptor session, while holding emitter_io.
/// A mode change may restore defaults. Never accept a failed write even if
/// readback happens to look safe; still attempt every OFF and every read.
pub(crate) fn initialize_off(
    mut write: impl FnMut(u32, i32) -> io::Result<()>,
    read: impl FnMut(u32) -> io::Result<i32>,
) -> io::Result<()> {
    let mut result = Ok(());
    for prop in [
        PROP_LASER_STROBE,
        PROP_LASER_ENABLE_V14,
        PROP_EMITTER_ENABLE,
    ] {
        result = result.and(write(prop, 0));
    }
    result.and(check_off(read))
}

fn check_off(mut read: impl FnMut(u32) -> io::Result<i32>) -> io::Result<()> {
    let mut result = Ok(());
    for prop in [
        PROP_EMITTER_ENABLE,
        PROP_LASER_ENABLE_V14,
        PROP_LASER_STROBE,
    ] {
        let status = read(prop).and_then(|v| {
            if v == 0 {
                Ok(())
            } else {
                Err(io::Error::other(format!(
                    "emitter property {prop} still {v}"
                )))
            }
        });
        result = result.and(status);
    }
    result
}
/// Explicit exclusive test only. Caller must first verify cooling, emitters off,
/// firmware and absence of other users, and verify kernel restoration after drop.
pub struct OffControl(Interface);
impl OffControl {
    pub fn claim_exclusive(device: &Device, firmware: (u32, u32, u32)) -> io::Result<Self> {
        let id = device.device_descriptor();
        if (id.vendor_id(), id.product_id(), firmware) != (0x2bc5, 0x06a8, (1, 5, 9))
            || !device
                .active_configuration()
                .is_ok_and(super::negotiation::supported)
        {
            return Err(io::ErrorKind::Unsupported.into());
        }
        let control = Self(
            device
                .detach_and_claim_interface(0)
                .wait()
                .map_err(io::Error::other)?,
        );
        control.verify_off()?;
        Ok(control)
    }
    /// UVC processing-unit GAIN_CONTROL, little-endian u16, VC0/VC2.
    pub(crate) fn gain(&self, right: &Interface, data: &[u8; 2]) -> io::Result<()> {
        for (vc, index) in [(&self.0, 0x0300), (right, 0x0702)] {
            vc.control_out(
                ControlOut {
                    control_type: ControlType::Class,
                    recipient: Recipient::Interface,
                    request: 1,
                    value: 0x0400,
                    index,
                    data,
                },
                TIMEOUT,
            )
            .wait()?;
        }
        Ok(())
    }
    pub fn verify_off(&self) -> io::Result<()> {
        let c = OrbbecXuClient::from_port(self, ORBBEC_XU_UNIT);
        check_off(|p| c.get_int(p))
    }
    pub fn shutdown(&self) -> io::Result<()> {
        let c = OrbbecXuClient::from_port(self, ORBBEC_XU_UNIT);
        verified_shutdown(
            c.try_stop_emitters(),
            |p| c.set_int(p, 0),
            || self.verify_off(),
        )
    }
}
impl XuPort for OffControl {
    fn set_cur(&self, unit: u8, selector: u8, data: &[u8]) -> io::Result<()> {
        if (unit, selector, data.len()) != (ORBBEC_XU_UNIT, XU_SEL_64, 64) {
            return Err(io::ErrorKind::InvalidInput.into());
        }
        self.0
            .control_out(
                ControlOut {
                    control_type: ControlType::Class,
                    recipient: Recipient::Interface,
                    request: 1,
                    value: u16::from(selector) << 8,
                    index: u16::from(unit) << 8,
                    data,
                },
                TIMEOUT,
            )
            .wait()?;
        Ok(())
    }
    fn get_cur(&self, unit: u8, selector: u8, length: u16) -> io::Result<Vec<u8>> {
        if (unit, selector, length) != (ORBBEC_XU_UNIT, XU_SEL_64, 64) {
            return Err(io::ErrorKind::InvalidInput.into());
        }
        exact(
            self.0
                .control_in(
                    ControlIn {
                        control_type: ControlType::Class,
                        recipient: Recipient::Interface,
                        request: 0x81,
                        value: u16::from(selector) << 8,
                        index: u16::from(unit) << 8,
                        length,
                    },
                    TIMEOUT,
                )
                .wait()?,
        )
    }
}
#[cfg(test)]
mod tests;
