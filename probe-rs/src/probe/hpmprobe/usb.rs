//! USB transport for the HPM Prober vendor tunnel.

use std::fmt;
use std::io::{Read, Write};
use std::time::Duration;

use nusb::io::{EndpointRead, EndpointWrite};
use nusb::transfer::{Bulk, In, Out};
use nusb::{Device, Interface, MaybeFuture};

use super::protocol::{
    self, HpmProbeError, LEGACY_PRODUCT_ID, MAX_PAYLOAD, PRODUCT_ID, USB_BUFFER_SIZE, VENDOR_ID,
};

const INTERFACE: u8 = 0;
const EP_OUT: u8 = 0x02;
const EP_IN: u8 = 0x81;
const IO_TIMEOUT: Duration = Duration::from_secs(5);

pub(crate) struct HpmUsbTransport {
    _device: Device,
    _interface: Interface,
    reader: EndpointRead<Bulk>,
    writer: EndpointWrite<Bulk>,
    max_payload: usize,
    max_response_payload: usize,
    failed: bool,
    request_tag: u16,
}

impl fmt::Debug for HpmUsbTransport {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("HpmUsbTransport")
            .field("max_payload", &self.max_payload)
            .finish()
    }
}

impl HpmUsbTransport {
    pub(crate) fn open(info: &nusb::DeviceInfo) -> Result<Self, nusb::Error> {
        let device = info.open().wait()?;

        #[cfg(target_os = "macos")]
        if device.active_configuration().is_err() {
            device.set_configuration(1).wait()?;
        }

        #[cfg(target_os = "linux")]
        let interface = device.detach_and_claim_interface(INTERFACE).wait()?;
        #[cfg(not(target_os = "linux"))]
        let interface = device.claim_interface(INTERFACE).wait()?;

        let reader = interface
            .endpoint::<Bulk, In>(EP_IN)?
            .reader(USB_BUFFER_SIZE)
            .with_num_transfers(4)
            .with_read_timeout(IO_TIMEOUT);
        let writer = interface
            .endpoint::<Bulk, Out>(EP_OUT)?
            .writer(USB_BUFFER_SIZE)
            .with_num_transfers(4)
            .with_write_timeout(IO_TIMEOUT);

        Ok(Self {
            _device: device,
            _interface: interface,
            reader,
            writer,
            max_payload: MAX_PAYLOAD,
            failed: false,
            request_tag: 0,
            max_response_payload: MAX_PAYLOAD,
        })
    }

    pub(crate) fn set_limits(&mut self, request: usize, response: usize) {
        self.max_payload = request;
        self.max_response_payload = response;
    }

    pub(crate) fn max_payload(&self) -> usize {
        self.max_payload
    }

    pub(crate) fn exchange(
        &mut self,
        tunnel: u8,
        payload: &[u8],
    ) -> Result<Vec<u8>, HpmProbeError> {
        if self.failed {
            return Err(HpmProbeError::SessionLost);
        }
        let tag = self.request_tag.wrapping_add(1).max(1);
        let frame = protocol::encode_frame(tunnel, payload, tag, self.max_payload)?;
        self.request_tag = tag;
        let result = self.exchange_inner(tunnel, payload[0], &frame);
        if let Err(error) = &result
            && !matches!(error, HpmProbeError::Firmware { .. })
        {
            // A late reply after an I/O error could otherwise be mistaken for
            // the next request's response. Reopen instead of replaying it.
            self.failed = true;
        }
        result
    }

    fn exchange_inner(
        &mut self,
        tunnel: u8,
        opcode: u8,
        frame: &[u8],
    ) -> Result<Vec<u8>, HpmProbeError> {
        self.writer.write_all(frame)?;
        self.writer.submit_end();
        self.writer.flush()?;

        let mut frame = [0; USB_BUFFER_SIZE];
        let mut received = 0;
        let mut expected = protocol::FRAME_HEADER_SIZE;
        while received < expected {
            received += self.read(&mut frame[received..])?;
            if received >= protocol::FRAME_HEADER_SIZE {
                let body_len = usize::from(u16::from_le_bytes([frame[4], frame[5]]));
                if body_len > self.max_response_payload {
                    return Err(HpmProbeError::Protocol(format!(
                        "response body of {body_len} bytes exceeds negotiated limit {}",
                        self.max_response_payload
                    )));
                }
                expected = protocol::FRAME_HEADER_SIZE + body_len;
            }
        }
        if received != expected {
            return Err(HpmProbeError::Protocol(
                "bytes after the response frame".into(),
            ));
        }

        let response_tunnel = frame[0];
        let flags = frame[1];
        let response = &frame[6..received];
        if u16::from_le_bytes([frame[2], frame[3]]) != self.request_tag {
            return Err(HpmProbeError::Protocol("response tag mismatch".into()));
        }
        if response_tunnel != tunnel {
            return Err(HpmProbeError::Protocol(format!(
                "response tunnel 0x{response_tunnel:02x}, expected 0x{tunnel:02x}"
            )));
        }
        if response[1] > 0x0f || flags != if response[1] == 0 { 1 } else { 5 } {
            return Err(HpmProbeError::Protocol(format!(
                "unexpected response flags 0x{flags:02x}"
            )));
        }
        if response[0] != opcode {
            return Err(HpmProbeError::Protocol(format!(
                "response opcode 0x{:02x}, expected 0x{:02x}",
                response[0], opcode
            )));
        }
        if response[1] != protocol::STATUS_OK {
            return Err(HpmProbeError::Firmware {
                tunnel,
                opcode: response[0],
                status: response[1],
                status_name: protocol::status_name(response[1]),
            });
        }

        Ok(response.to_vec())
    }

    fn read(&mut self, buf: &mut [u8]) -> Result<usize, HpmProbeError> {
        loop {
            match self.reader.read(buf) {
                Ok(0) => return Err(HpmProbeError::SessionLost),
                Ok(read) => return Ok(read),
                Err(error) if error.kind() == std::io::ErrorKind::Interrupted => {}
                Err(error)
                    if matches!(
                        error.kind(),
                        std::io::ErrorKind::TimedOut | std::io::ErrorKind::WouldBlock
                    ) =>
                {
                    return Err(HpmProbeError::Timeout);
                }
                Err(error) => return Err(HpmProbeError::Usb(error)),
            }
        }
    }
}

pub(crate) fn is_probe(info: &nusb::DeviceInfo) -> bool {
    info.vendor_id() == VENDOR_ID && matches!(info.product_id(), PRODUCT_ID | LEGACY_PRODUCT_ID)
}
