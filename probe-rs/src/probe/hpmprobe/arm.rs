//! ADIv5 register access over the ProbeX Arm tunnel.

use super::{HpmProbe, HpmProbeError, protocol::TUNNEL_ARM};
use crate::{
    architecture::arm::{
        ArmError, DapError, DebugPortWire, RegisterAddress, communication_interface::DapTransport,
    },
    probe::{
        BitSequence, DebugProbe, DebugProbeError, JtagChain, WireProtocol,
        swd::{Pins, Port},
    },
};
use std::time::Duration;

#[derive(Debug)]
pub(super) struct ArmTransport(pub Box<HpmProbe>);

fn unsupported(command_name: &'static str) -> ArmError {
    ArmError::Probe(DebugProbeError::CommandNotSupportedByProbe { command_name })
}

fn attach_request(wire: WireProtocol, clock: u32, bypass_ir: u8) -> Vec<u8> {
    let mut request = vec![if wire == WireProtocol::Jtag {
        0x06
    } else {
        0x01
    }];
    request.extend_from_slice(&clock.to_le_bytes());
    if wire == WireProtocol::Jtag {
        request.extend_from_slice(&[bypass_ir, 0, 0, 0]);
    }
    request
}

impl HpmProbe {
    pub(super) fn attach_arm(
        &mut self,
        wire: WireProtocol,
        clock: u32,
    ) -> Result<(), HpmProbeError> {
        let jtag = wire == WireProtocol::Jtag;
        let request = attach_request(wire, clock, self.arm_bypass_ir);
        self.configured = false;
        self.release_needed = true;
        self.interface_info = None;
        let reply = self.transport.exchange(TUNNEL_ARM, &request)?;
        if (jtag && reply.len() != 6) || (!jtag && (reply.len() != 10 || reply[2] != 1)) {
            return Err(HpmProbeError::Protocol("invalid Arm attach reply".into()));
        }
        self.configured = true;
        Ok(())
    }

    fn arm_register(&mut self, flags: u8, value: Option<u32>) -> Result<u32, ArmError> {
        self.ensure_configured().map_err(DebugProbeError::from)?;
        let mut request = vec![0x02];
        request.extend_from_slice(&self.clock_hz.to_le_bytes());
        request.extend_from_slice(&[flags, 0, 0, 0]);
        if let Some(value) = value {
            request.extend_from_slice(&value.to_le_bytes());
        }
        let reply = self
            .transport
            .exchange(TUNNEL_ARM, &request)
            .map_err(|error| {
                if matches!(error, HpmProbeError::Firmware { status: 4, .. }) {
                    ArmError::Dap(DapError::WaitResponse)
                } else {
                    ArmError::Probe(error.into())
                }
            })?;
        match reply.as_slice() {
            [0x02, 0, 1, 0, 0, 0] if value.is_some() => Ok(0),
            [0x02, 0, 1, 0, 0, 0, a, b, c, d] if value.is_none() => {
                Ok(u32::from_le_bytes([*a, *b, *c, *d]))
            }
            _ => Err(ArmError::Probe(
                HpmProbeError::Protocol("invalid Arm DAP reply".into()).into(),
            )),
        }
    }
}

impl DapTransport for ArmTransport {
    fn probe(&mut self) -> &mut dyn DebugProbe {
        self.0.as_mut()
    }
    fn probe_ref(&self) -> &dyn DebugProbe {
        self.0.as_ref()
    }
    fn into_probe(self: Box<Self>) -> Box<dyn DebugProbe> {
        self.0
    }
    fn protocol(&self) -> Option<WireProtocol> {
        self.0.active_protocol()
    }

    fn wire(&mut self) -> Box<dyn DebugPortWire + '_> {
        Box::new(ArmWire(self.0.as_mut()))
    }

    fn read(&mut self, register: RegisterAddress) -> Result<u32, ArmError> {
        let ap = register.is_ap();
        let data = self
            .0
            .arm_register(register.a2_and_3() | 2 | u8::from(ap), None)?;
        if ap && self.protocol() == Some(WireProtocol::Swd) {
            return self.0.arm_register(0x0e, None);
        }
        Ok(data)
    }

    fn write(&mut self, register: RegisterAddress, value: u32) -> Result<(), ArmError> {
        let ap = register.is_ap();
        self.0
            .arm_register(register.a2_and_3() | u8::from(ap), Some(value))?;
        if ap && self.protocol() == Some(WireProtocol::Swd) {
            self.0.arm_register(0x0e, None)?;
        }
        Ok(())
    }

    fn try_write_ram_bulk(&mut self, ap: u8, address: u32, data: &[u8]) -> Result<bool, ArmError> {
        if self.protocol() != Some(WireProtocol::Swd) || self.0.clock_hz > 30_000_000 {
            return Ok(false);
        }
        let chunk = (self.0.transport.max_payload().saturating_sub(12) & !3).min(8168);
        if chunk < 4 {
            return Ok(false);
        }
        let mut request = Vec::with_capacity(13 + chunk);
        let mut address = address;
        for part in data.chunks(chunk) {
            request.clear();
            request.push(0x04);
            request.extend_from_slice(&self.0.clock_hz.to_le_bytes());
            request.extend_from_slice(&address.to_le_bytes());
            request.extend_from_slice(&((part.len() / 4) as u16).to_le_bytes());
            request.extend_from_slice(&[ap, 0]);
            request.extend_from_slice(part);
            // A failure may have written some words. Return the error without replay.
            let reply = self
                .0
                .transport
                .exchange(TUNNEL_ARM, &request)
                .map_err(|error| ArmError::Probe(error.into()))?;
            if reply.as_slice() != [0x04, 0] {
                return Err(ArmError::Probe(
                    HpmProbeError::Protocol("invalid Arm RAM write reply".into()).into(),
                ));
            }
            address = address.wrapping_add(part.len() as u32);
        }
        Ok(true)
    }

    fn read_ap_repeated(&mut self, address: u8, values: &mut [u32]) -> Result<(), ArmError> {
        for value in values {
            *value = self.read(RegisterAddress::ApRegister(address))?;
        }
        Ok(())
    }

    fn write_ap_repeated(&mut self, address: u8, values: &[u32]) -> Result<(), ArmError> {
        for &value in values {
            self.write(RegisterAddress::ApRegister(address), value)?;
        }
        Ok(())
    }
}

struct ArmWire<'a>(&'a mut HpmProbe);

impl DebugPortWire for ArmWire<'_> {
    fn active_protocol(&self) -> Option<WireProtocol> {
        self.0.active_protocol()
    }

    fn swj_sequence(&mut self, bits: &BitSequence) -> Result<(), ArmError> {
        // ProbeX provides the complete fixed SWJ attach sequences. Recognize
        // the standard setup subsequences and defer to that command.
        let wire = self.active_protocol();
        let keyword = if wire == Some(WireProtocol::Swd) {
            0xe79e
        } else {
            0xe73c
        };
        if bits.len() == 16 && bits.iter().eq(BitSequence::from_u64(16, keyword).iter()) {
            self.0.configured = false;
        } else if bits.len() >= 50
            && bits.iter().take(50).all(|b| b)
            && bits.iter().skip_while(|b| *b).all(|b| !b)
        {
            self.0.configured = false;
        } else if wire != Some(WireProtocol::Jtag) || bits.len() != 6 || !bits.iter().all(|b| b) {
            return Err(unsupported("custom SWJ sequence"));
        }
        Ok(())
    }

    fn jtag_sequence(&mut self, tms: bool, tdi: &BitSequence) -> Result<(), ArmError> {
        if self.active_protocol() == Some(WireProtocol::Jtag) && !tms && tdi.len() == 1 {
            return self
                .0
                .ensure_configured()
                .map_err(|e| ArmError::Probe(e.into()));
        }
        Err(unsupported("custom JTAG sequence"))
    }

    fn configure_jtag(&mut self, _: bool) -> Result<(), ArmError> {
        if self.active_protocol() == Some(WireProtocol::Jtag) {
            return self
                .0
                .ensure_configured()
                .map_err(|e| ArmError::Probe(e.into()));
        }
        Err(unsupported("JTAG configuration"))
    }

    fn swj_pins(&mut self, _: Pins, _: Pins, _: Duration) -> Result<Option<Pins>, ArmError> {
        Err(unsupported("SWJ pin control"))
    }

    fn target_reset(&mut self) -> Result<(), ArmError> {
        self.0.target_reset().map_err(ArmError::Probe)
    }
    fn target_reset_assert(&mut self) -> Result<(), ArmError> {
        self.0.target_reset_assert().map_err(ArmError::Probe)
    }
    fn target_reset_deassert(&mut self) -> Result<(), ArmError> {
        self.0.target_reset_deassert().map_err(ArmError::Probe)
    }
    fn raw_flush(&mut self) -> Result<(), ArmError> {
        Ok(())
    }

    fn raw_read_register(&mut self, port: Port, addr: u8) -> Result<u32, ArmError> {
        self.0
            .arm_register((addr & 12) | 2 | u8::from(port == Port::Ap), None)
    }

    fn raw_write_register(&mut self, port: Port, addr: u8, value: u32) -> Result<(), ArmError> {
        self.0
            .arm_register((addr & 12) | u8::from(port == Port::Ap), Some(value))?;
        Ok(())
    }

    fn try_jtag_chain(&mut self) -> Option<JtagChain<'_>> {
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn arm_attach_uses_the_right_opcode_and_jtag_ir_length() {
        assert_eq!(
            attach_request(WireProtocol::Swd, 1_000_000, 0),
            [0x01, 0x40, 0x42, 0x0f, 0]
        );
        assert_eq!(
            attach_request(WireProtocol::Jtag, 1_000_000, 18),
            [0x06, 0x40, 0x42, 0x0f, 0, 18, 0, 0, 0]
        );
    }
}
