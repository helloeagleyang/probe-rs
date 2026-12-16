//! Native Probe X JTAG sequence packets.

use std::ops::Range;

use bitvec::{
    field::BitField, order::Lsb0, slice::BitSlice, store::BitStore, vec::BitVec, view::BitView,
};

use super::{HpmProbe, HpmProbeTransport, protocol};
use crate::probe::{
    BatchExecutionError, BitSequence, DebugProbeError, JtagBatch, JtagChainAccess, JtagChainState,
    JtagProbe, Results, TapState,
    jtag::{Step, distribute_captures, tms_runs, walk_batch},
};

#[derive(Debug, Default)]
struct Packet {
    request: Vec<u8>,
    captures: Vec<Range<usize>>,
    reply_len: usize,
    clocks: usize,
    records: usize,
    last: Option<(usize, usize, bool)>,
}

impl Packet {
    fn new() -> Self {
        Self {
            request: vec![protocol::JTAG_SEQUENCE, 0],
            captures: Vec::new(),
            reply_len: 2,
            clocks: 0,
            records: 0,
            last: None,
        }
    }

    fn dr41() -> Self {
        Self {
            request: vec![protocol::JTAG_DR41_BATCH, 0, 0, 0],
            captures: Vec::new(),
            reply_len: 2,
            clocks: 0,
            records: 0,
            last: None,
        }
    }

    fn packed() -> Self {
        Self {
            request: vec![protocol::JTAG_EXECUTE, 0, 0, 0],
            reply_len: 4,
            ..Self::default()
        }
    }

    fn push_dr41(&mut self, data: &BitSequence, capture: bool, idle: u16) {
        let bits = data.as_bits().load_le::<u64>().to_le_bytes();
        self.request.extend_from_slice(&bits[..6]);
        self.request.extend_from_slice(&idle.to_le_bytes());
        if capture {
            let offset = self.reply_len * 8;
            self.captures.push(offset..offset + 41);
        }
        self.records += 1;
        self.request[2..4].copy_from_slice(&(self.records as u16).to_le_bytes());
        self.reply_len += 6;
    }
}

#[derive(Debug)]
enum Action {
    Packet(Packet),
    Reacquire,
}

struct Encoder {
    actions: Vec<Action>,
    packet: Packet,
    max_payload: usize,
    max_clocks: usize,
}

impl Encoder {
    fn new(max_payload: usize, max_clocks: usize) -> Self {
        Self {
            actions: Vec::new(),
            packet: Packet::new(),
            max_payload,
            max_clocks,
        }
    }

    fn packed(max_payload: usize, max_clocks: usize) -> Self {
        Self {
            actions: Vec::new(),
            packet: Packet::packed(),
            max_payload,
            max_clocks: max_clocks.min(max_payload.saturating_sub(4) * 4),
        }
    }

    fn flush(&mut self) {
        if self.packet.clocks == 0 {
            return;
        }
        let next = if self.packet.request[0] == protocol::JTAG_EXECUTE {
            self.packet.request[2..4].copy_from_slice(&(self.packet.clocks as u16).to_le_bytes());
            Packet::packed()
        } else {
            self.packet.request[1] = self.packet.records as u8;
            Packet::new()
        };
        self.actions
            .push(Action::Packet(std::mem::replace(&mut self.packet, next)));
    }

    fn push_packed<T: BitStore>(
        &mut self,
        tms: bool,
        capture: bool,
        bits: &BitSlice<T>,
    ) -> Result<(), DebugProbeError> {
        if self.max_clocks == 0 {
            return Err(DebugProbeError::Other(
                "Probe X packed-cycle limit is too small".into(),
            ));
        }
        let mut offset = 0;
        while offset < bits.len() {
            if self.packet.clocks == self.max_clocks {
                self.flush();
            }
            let start = self.packet.clocks;
            let count = (bits.len() - offset).min(self.max_clocks - start);
            let end = start + count;
            self.packet.request.resize(4 + end.div_ceil(4), 0);
            // Each logical clock has TDI in bit 0 and TMS in bit 1. The
            // response includes every TDO sample, even when uncaptured.
            for (clock, tdi) in (start..end).zip(bits[offset..offset + count].iter().by_vals()) {
                let symbol = (u8::from(tms) << 1) | u8::from(tdi);
                self.packet.request[4 + clock / 4] |= symbol << (2 * (clock % 4));
            }
            if capture {
                self.packet.captures.push(32 + start..32 + end);
            }
            self.packet.clocks = end;
            self.packet.reply_len = 4 + end.div_ceil(8);
            offset += count;
        }
        Ok(())
    }

    fn push_packed_idle(&mut self, mut clocks: usize) {
        while clocks != 0 {
            if self.packet.clocks == self.max_clocks {
                self.flush();
            }
            let count = clocks.min(self.max_clocks - self.packet.clocks);
            self.packet.clocks += count;
            self.packet
                .request
                .resize(4 + self.packet.clocks.div_ceil(4), 0);
            self.packet.reply_len = 4 + self.packet.clocks.div_ceil(8);
            clocks -= count;
        }
    }

    fn push<T: BitStore>(
        &mut self,
        tms: bool,
        capture: bool,
        bits: &BitSlice<T>,
    ) -> Result<(), DebugProbeError> {
        if self.packet.request[0] == protocol::JTAG_EXECUTE {
            return self.push_packed(tms, capture, bits);
        }
        let mut offset = 0;
        while offset < bits.len() {
            let merge = !capture
                && self
                    .packet
                    .last
                    .is_some_and(|(_, len, last_tms)| len < 64 && last_tms == tms);
            let (old_offset, old_bits) = if merge {
                let (pos, len, _) = self.packet.last.unwrap();
                (pos, len)
            } else {
                (self.packet.request.len(), 0)
            };
            let count = (bits.len() - offset)
                .min(64 - old_bits)
                .min(self.max_clocks.saturating_sub(self.packet.clocks));
            let old_bytes = old_bits.div_ceil(8);
            let new_bytes = (old_bits + count).div_ceil(8);
            let request_bytes = usize::from(!merge) + new_bytes - old_bytes;
            let response_bytes = if capture { count.div_ceil(8) } else { 0 };
            if count == 0
                || (!merge && self.packet.records == u8::MAX as usize)
                || self.packet.request.len() + request_bytes > self.max_payload
                || self.packet.reply_len + response_bytes > self.max_payload
            {
                if self.packet.records == 0 {
                    return Err(DebugProbeError::Other(
                        "Probe X sequence limits are too small".into(),
                    ));
                }
                self.flush();
                continue;
            }
            if !merge {
                self.packet.request.push(0);
                self.packet.records += 1;
                if capture {
                    let offset = self.packet.reply_len * 8;
                    self.packet.captures.push(offset..offset + count);
                }
            }
            self.packet
                .request
                .resize(self.packet.request.len() + new_bytes - old_bytes, 0);
            for i in 0..count {
                if bits[offset + i] {
                    self.packet.request[old_offset + 1 + (old_bits + i) / 8] |=
                        1 << ((old_bits + i) % 8);
                }
            }
            let length = old_bits + count;
            self.packet.request[old_offset] =
                (length as u8 & 0x3f) | if tms { 0x40 } else { 0 } | if capture { 0x80 } else { 0 };
            self.packet.last = (!capture).then_some((old_offset, length, tms));
            self.packet.reply_len += response_bytes;
            self.packet.clocks += count;
            offset += count;
        }
        Ok(())
    }

    fn push_step(&mut self, step: &Step<'_>) -> Result<(), DebugProbeError> {
        match step {
            Step::Tms { path, tdi, .. } => {
                for (tms, count) in tms_runs(path) {
                    self.push(tms, false, &BitVec::<usize, Lsb0>::repeat(*tdi, count))?;
                }
            }
            Step::Shift {
                data,
                exit,
                capture,
            } => {
                let bits = data.as_bits();
                let normal = bits.len() - usize::from(*exit);
                self.push(false, *capture, &bits[..normal])?;
                if *exit {
                    self.push(true, *capture, &bits[normal..])?;
                }
            }
            Step::Clock { count, tms } => {
                let mut remaining = *count as usize;
                while remaining != 0 {
                    let count = remaining.min(64);
                    self.push(*tms, false, &BitVec::<usize, Lsb0>::repeat(false, count))?;
                    remaining -= count;
                }
            }
        }
        Ok(())
    }
}

/* A DR41 packet is equivalent only for the complete Idle -> Shift-DR ->
 * Idle path. Keep the original sequence for all other TAP operations. */
fn dr41_scan<'a>(
    steps: &'a [Step<'a>],
    index: usize,
) -> Option<(&'a BitSequence, bool, u16, usize)> {
    match steps.get(index)? {
        Step::Tms {
            path,
            tdi: false,
            target: TapState::ShiftDr,
        } if *path == [true, false, false] => {}
        _ => return None,
    }
    let (data, capture) = match steps.get(index + 1)? {
        Step::Shift {
            data,
            exit: true,
            capture,
        } if data.len() == 41 => (*data, *capture),
        _ => return None,
    };
    match steps.get(index + 2)? {
        Step::Tms {
            path,
            tdi: false,
            target: TapState::RunTestIdle,
        } if *path == [true, false] => {}
        _ => return None,
    }
    let mut idle = 0u32;
    let mut next = index + 3;
    while let Some(Step::Clock { count, tms: false }) = steps.get(next) {
        idle = idle.checked_add(*count)?;
        if idle > 512 {
            return None;
        }
        next += 1;
    }
    Some((data, capture, idle as u16, next))
}

fn encode_dr41_batch(
    start: TapState,
    batch: &JtagBatch,
    max_payload: usize,
    max_clocks: usize,
) -> Result<(TapState, Vec<Action>), DebugProbeError> {
    let max_scans = 256
        .min(max_payload.saturating_sub(4) / 8)
        .min(max_payload.saturating_sub(2) / 6);
    if max_scans == 0 {
        return encode_batch(
            start,
            batch,
            max_payload,
            max_clocks,
            HpmProbeTransport::Jtag,
        );
    }
    let mut state = start;
    let mut steps = Vec::new();
    walk_batch(&mut state, batch, |step| {
        steps.push(step);
        Ok(())
    })?;
    let mut encoder = Encoder::new(max_payload, max_clocks);
    let mut packed: Option<Packet> = None;
    let mut index = 0;
    while index < steps.len() {
        if let Some((data, capture, idle, next)) = dr41_scan(&steps, index) {
            encoder.flush();
            if packed
                .as_ref()
                .is_some_and(|packet| packet.records == max_scans)
            {
                encoder.actions.push(Action::Packet(packed.take().unwrap()));
            }
            packed
                .get_or_insert_with(Packet::dr41)
                .push_dr41(data, capture, idle);
            index = next;
        } else {
            if let Some(packet) = packed.take() {
                encoder.actions.push(Action::Packet(packet));
            }
            encoder.push_step(&steps[index])?;
            index += 1;
        }
    }
    if let Some(packet) = packed {
        encoder.actions.push(Action::Packet(packet));
    }
    encoder.flush();
    Ok((state, encoder.actions))
}

fn packet_cost(actions: &[Action]) -> (usize, usize) {
    (
        actions.len(),
        actions
            .iter()
            .map(|action| match action {
                Action::Packet(packet) => packet.request.len() + packet.reply_len,
                Action::Reacquire => 0,
            })
            .sum(),
    )
}

// A long uninterrupted run of captured scans cannot fit in fewer sequence
// packets: every scan needs at least six sequence records. Avoid building
// that expensive encoding just to discard it for the compact form.
fn long_captured_dr41_run(actions: &[Action]) -> bool {
    let mut prefix_packets = 0;
    let mut in_run = false;
    let mut scans = 0;
    for action in actions {
        match action {
            Action::Packet(packet) if packet.request[0] == protocol::JTAG_DR41_BATCH => {
                if packet.captures.len() != packet.records {
                    return false;
                }
                in_run = true;
                scans += packet.records;
            }
            Action::Packet(_) if !in_run => prefix_packets += 1,
            _ => return false,
        }
    }
    prefix_packets <= 1 && scans >= 64
}

fn encode_batch(
    start: TapState,
    batch: &JtagBatch,
    max_payload: usize,
    max_clocks: usize,
    physical_transport: HpmProbeTransport,
) -> Result<(TapState, Vec<Action>), DebugProbeError> {
    encode_steps(
        start,
        batch,
        physical_transport,
        Encoder::new(max_payload, max_clocks),
    )
}

fn encode_steps(
    start: TapState,
    batch: &JtagBatch,
    physical_transport: HpmProbeTransport,
    mut encoder: Encoder,
) -> Result<(TapState, Vec<Action>), DebugProbeError> {
    let mut state = start;
    // Probe X cJTAG reacquisition resets the TAP and leaves it in Idle. Treat
    // that as the logical reset state until the next requested transition.
    let mut reset_in_idle =
        physical_transport == HpmProbeTransport::Cjtag && start == TapState::TestLogicReset;
    walk_batch(&mut state, batch, |step| match step {
        Step::Tms { path, tdi, target } => {
            if physical_transport == HpmProbeTransport::Cjtag && target == TapState::TestLogicReset
            {
                // Reacquisition performs the physical reset and OScan1 entry.
                // Sending ordinary reset clocks afterwards exits OScan1 on HPM5100.
                encoder.flush();
                encoder.actions.push(Action::Reacquire);
                reset_in_idle = true;
                return Ok(());
            }
            let path = if reset_in_idle {
                reset_in_idle = false;
                TapState::RunTestIdle.path_to(target)
            } else {
                path
            };
            for (tms, count) in tms_runs(path) {
                encoder.push(tms, false, &BitVec::<usize, Lsb0>::repeat(tdi, count))?;
            }
            Ok(())
        }
        Step::Shift {
            data,
            exit,
            capture,
        } => {
            let bits = data.as_bits();
            let normal = bits.len() - usize::from(exit);
            encoder.push(false, capture, &bits[..normal])?;
            if exit {
                encoder.push(true, capture, &bits[normal..])?;
            }
            Ok(())
        }
        Step::Clock { count, tms } => {
            if reset_in_idle && count != 0 {
                return Err(DebugProbeError::Other(
                    "Probe X cJTAG cannot hold the TAP in reset while clocking".into(),
                ));
            }
            if !tms
                && encoder.max_clocks != 0
                && encoder.packet.request[0] == protocol::JTAG_EXECUTE
            {
                encoder.push_packed_idle(count as usize);
                return Ok(());
            }
            // Keep large clock requests bounded without allocating their entire length.
            let mut remaining = count as usize;
            while remaining != 0 {
                let count = remaining.min(64);
                encoder.push(tms, false, &BitVec::<usize, Lsb0>::repeat(false, count))?;
                remaining -= count;
            }
            Ok(())
        }
    })?;
    encoder.flush();
    Ok((state, encoder.actions))
}

fn raw_jtag_clock_limit(
    info: &[u8],
    physical_transport: HpmProbeTransport,
) -> Result<usize, protocol::HpmProbeError> {
    if info.len() < 10 || info[2] != 1 {
        return Err(protocol::HpmProbeError::Protocol(
            "invalid JTAG interface information".into(),
        ));
    }
    let clocks = u16::from_le_bytes([info[4], info[5]]) as usize;
    let capabilities = u32::from_le_bytes(info[6..10].try_into().unwrap());
    if clocks == 0 || capabilities & protocol::JTAG_CAP_SEQUENCE == 0 {
        return Err(protocol::HpmProbeError::Protocol(
            "firmware does not advertise raw JTAG sequences".into(),
        ));
    }
    if physical_transport == HpmProbeTransport::Cjtag
        && capabilities & protocol::JTAG_CAP_CJTAG_RAW == 0
    {
        return Err(protocol::HpmProbeError::Protocol(
            "firmware does not advertise raw cJTAG sequences".into(),
        ));
    }
    Ok(clocks.min(255 * 64))
}

fn raw_dr41_supported(info: &[u8], physical_transport: HpmProbeTransport) -> bool {
    info.len() >= 10
        && info[2] == 1
        && info[3] >= 4
        && physical_transport == HpmProbeTransport::Jtag
        && u32::from_le_bytes(info[6..10].try_into().unwrap()) & protocol::JTAG_CAP_DR41_BATCH != 0
}

fn raw_jtag_tunnel(transport: HpmProbeTransport) -> u8 {
    if transport == HpmProbeTransport::Cjtag {
        protocol::TUNNEL_CJTAG
    } else {
        protocol::TUNNEL_JTAG
    }
}

fn raw_sequence_frequencies(reply: &[u8]) -> Result<[Vec<usize>; 2], protocol::HpmProbeError> {
    if reply.len() != 42 {
        return Err(protocol::HpmProbeError::Protocol(
            "invalid Probe X sequence frequency information".into(),
        ));
    }
    const SUB_MHZ_KHZ: [usize; 12] = [100, 125, 200, 250, 300, 400, 500, 600, 700, 750, 800, 900];
    Ok([&reply[10..26], &reply[26..42]].map(|bitmap| {
        let supported = |bit: usize| bitmap[bit / 8] & (1 << (bit % 8)) != 0;
        SUB_MHZ_KHZ
            .into_iter()
            .enumerate()
            .filter_map(|(index, khz)| supported(101 + index).then_some(khz))
            .chain(
                (1..=100)
                    .filter(|&mhz| supported(mhz))
                    .map(|mhz| mhz * 1000),
            )
            .collect()
    }))
}

fn execute_actions(
    actions: &[Action],
    mut execute: impl FnMut(&Action) -> Result<Vec<u8>, DebugProbeError>,
) -> Result<BitVec, DebugProbeError> {
    let mut captured = BitVec::new();
    for action in actions {
        let response = execute(action)?;
        if let Action::Packet(packet) = action {
            if response.len() != packet.reply_len {
                return Err(DebugProbeError::Other(
                    "invalid Probe X JTAG response length".into(),
                ));
            }
            if packet.request[0] == protocol::JTAG_EXECUTE && response[2..4] != packet.request[2..4]
            {
                return Err(DebugProbeError::Other(
                    "invalid Probe X packed-cycle response count".into(),
                ));
            }
            let response = response.view_bits::<Lsb0>();
            for range in &packet.captures {
                captured.extend_from_bitslice(&response[range.clone()]);
            }
        }
    }
    Ok(captured)
}

impl HpmProbe {
    pub(super) fn init_raw_jtag(
        &mut self,
        physical_transport: HpmProbeTransport,
    ) -> Result<(), protocol::HpmProbeError> {
        let info = self.transport.exchange(
            raw_jtag_tunnel(physical_transport),
            &[protocol::JTAG_GET_INTERFACE_INFO],
        )?;
        self.jtag_max_clocks = raw_jtag_clock_limit(&info, physical_transport)?;
        let capabilities = u32::from_le_bytes(info[6..10].try_into().unwrap());
        self.jtag_packed_cycles = physical_transport == HpmProbeTransport::Cjtag
            && capabilities & protocol::JTAG_CAP_PACKED_CYCLES != 0;
        self.jtag_dr41_batch = raw_dr41_supported(&info, physical_transport);
        if physical_transport == HpmProbeTransport::Jtag
            && !self.jtag_dr41_batch
            && capabilities & protocol::JTAG_CAP_PACKED_CYCLES != 0
        {
            // Packed cycles can use the full clock limit advertised by the
            // firmware. Sequence packets are also limited by their records.
            self.jtag_packed_cycles = true;
            self.jtag_max_clocks = u16::from_le_bytes([info[4], info[5]]) as usize;
        }
        if capabilities & protocol::JTAG_CAP_SEQUENCE_FREQUENCIES != 0 {
            let [jtag, cjtag] = raw_sequence_frequencies(&info)?;
            for (transport, rates) in [("JTAG", jtag), ("cJTAG TCKC", cjtag)] {
                if rates.is_empty() {
                    tracing::info!("Probe X {transport} sequence clocks unavailable");
                } else {
                    tracing::info!("Probe X supported {transport} sequence clocks (kHz) {rates:?}");
                }
            }
        }
        Ok(())
    }

    fn reacquire_cjtag(&mut self) -> Result<(), protocol::HpmProbeError> {
        let clock_hz = self.clock_hz;
        let actual = self.configure_transport(clock_hz)?;
        if actual != clock_hz {
            return Err(protocol::HpmProbeError::Protocol(format!(
                "cJTAG clock changed from {clock_hz} Hz to {actual} Hz during reset"
            )));
        }
        Ok(())
    }
}

impl JtagChainAccess for HpmProbe {
    fn chain_state(&mut self) -> &mut JtagChainState {
        &mut self.jtag_state
    }
    fn chain_state_ref(&self) -> &JtagChainState {
        &self.jtag_state
    }
}

impl JtagProbe for HpmProbe {
    fn run_batch(
        &mut self,
        batch: &JtagBatch,
    ) -> Result<Results, BatchExecutionError<DebugProbeError>> {
        let failed = |error| BatchExecutionError::new_from_debug_probe(error, Results::new());
        if self.jtag_failed {
            return Err(failed(DebugProbeError::Other(
                "Probe X JTAG state is unknown; reconnect".into(),
            )));
        }
        let (state, actions) = if self.jtag_packed_cycles {
            encode_steps(
                self.jtag_state.tap_state,
                batch,
                self.physical_transport,
                Encoder::packed(self.transport.max_payload(), self.jtag_max_clocks),
            )
            .map_err(failed)?
        } else if self.jtag_dr41_batch && self.physical_transport == HpmProbeTransport::Jtag {
            let (packed_state, packed) = encode_dr41_batch(
                self.jtag_state.tap_state,
                batch,
                self.transport.max_payload(),
                self.jtag_max_clocks,
            )
            .map_err(failed)?;
            if long_captured_dr41_run(&packed) {
                (packed_state, packed)
            } else {
                let (state, ordinary) = encode_batch(
                    self.jtag_state.tap_state,
                    batch,
                    self.transport.max_payload(),
                    self.jtag_max_clocks,
                    self.physical_transport,
                )
                .map_err(failed)?;
                debug_assert_eq!(state, packed_state);
                if packet_cost(&packed) < packet_cost(&ordinary) {
                    (packed_state, packed)
                } else {
                    (state, ordinary)
                }
            }
        } else {
            encode_batch(
                self.jtag_state.tap_state,
                batch,
                self.transport.max_payload(),
                self.jtag_max_clocks,
                self.physical_transport,
            )
            .map_err(failed)?
        };
        let captured = execute_actions(&actions, |action| match action {
            Action::Packet(packet) => {
                if packet.request[0] == protocol::JTAG_DR41_BATCH {
                    tracing::debug!("Probe X compact DR41 packet: {} scans", packet.records);
                }
                self.transport
                    .exchange(raw_jtag_tunnel(self.physical_transport), &packet.request)
                    .map_err(Into::into)
            }
            Action::Reacquire => {
                self.reacquire_cjtag()?;
                Ok(Vec::new())
            }
        })
        .map_err(|error| {
            self.jtag_failed = true;
            failed(error)
        })?;
        self.jtag_state.tap_state = state;
        distribute_captures(batch.iter(), &captured, Results::new())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::probe::{
        BitSequence,
        jtag::{FullTapState, golden::lowering_batch},
    };

    #[test]
    fn raw_frequency_extension_decodes_both_bitmaps() {
        let mut reply = [0; 42];
        for bit in [0, 1, 30, 101, 107] {
            reply[10 + bit / 8] |= 1 << (bit % 8);
        }
        for bit in [0, 10, 112] {
            reply[26 + bit / 8] |= 1 << (bit % 8);
        }
        let [jtag, cjtag] = raw_sequence_frequencies(&reply).unwrap();
        assert_eq!(jtag, [100, 500, 1000, 30000]);
        assert_eq!(cjtag, [900, 10000]);
        assert!(raw_sequence_frequencies(&reply[..41]).is_err());
        assert_eq!(raw_jtag_tunnel(HpmProbeTransport::Jtag), 0x02);
        assert_eq!(raw_jtag_tunnel(HpmProbeTransport::Cjtag), 0x05);
    }

    #[test]
    fn raw_cjtag_requires_both_sequence_capabilities() {
        let mut info = [1, 0, 1, 0, 0xff, 0xff, 0, 0, 0, 0];
        info[6..10].copy_from_slice(&protocol::JTAG_CAP_SEQUENCE.to_le_bytes());
        assert_eq!(
            raw_jtag_clock_limit(&info, HpmProbeTransport::Jtag).unwrap(),
            255 * 64
        );
        assert!(raw_jtag_clock_limit(&info, HpmProbeTransport::Cjtag).is_err());
        info[6..10].copy_from_slice(
            &(protocol::JTAG_CAP_SEQUENCE | protocol::JTAG_CAP_CJTAG_RAW).to_le_bytes(),
        );
        assert_eq!(
            raw_jtag_clock_limit(&info, HpmProbeTransport::Cjtag).unwrap(),
            255 * 64
        );
        info[4..6].fill(0);
        assert!(raw_jtag_clock_limit(&info, HpmProbeTransport::Cjtag).is_err());
        info[2] = 2;
        assert!(raw_jtag_clock_limit(&info, HpmProbeTransport::Jtag).is_err());
        assert!(raw_jtag_clock_limit(&info[..9], HpmProbeTransport::Jtag).is_err());
    }

    #[test]
    fn compact_dr41_requires_qualified_jtag_firmware() {
        let mut info = [1, 0, 1, 4, 0xff, 0xff, 0, 0, 0, 0];
        info[6..10].copy_from_slice(&protocol::JTAG_CAP_DR41_BATCH.to_le_bytes());
        assert!(raw_dr41_supported(&info, HpmProbeTransport::Jtag));
        assert!(!raw_dr41_supported(&info, HpmProbeTransport::Cjtag));
        info[3] = 3;
        assert!(!raw_dr41_supported(&info, HpmProbeTransport::Jtag));
        info[3] = 4;
        info[6] = 0;
        assert!(!raw_dr41_supported(&info, HpmProbeTransport::Jtag));
        assert!(!raw_dr41_supported(&info[..9], HpmProbeTransport::Jtag));
    }

    #[test]
    fn compact_dr41_preserves_clocks_captures_and_packet_limits() {
        let mut batch = JtagBatch::new();
        let mut handles = Vec::new();
        batch.enter(TapState::ShiftIr);
        batch.exchange_no_capture(BitSequence::from_u64(5, 0x11));
        batch.enter(TapState::RunTestIdle);
        for i in 0..300u64 {
            batch.enter(TapState::ShiftDr);
            let data = BitSequence::from_u64(41, (i.wrapping_mul(0x9e37_79b9)) & ((1 << 41) - 1));
            if i % 7 == 0 {
                batch.exchange_no_capture(data);
            } else {
                handles.push(batch.exchange(data));
            }
            batch.enter(TapState::RunTestIdle);
            batch.clock(if i % 13 == 0 { 512 } else { (i % 11) as u32 });
        }
        batch.enter(TapState::ShiftDr);
        handles.push(batch.exchange(BitSequence::from_u64(9, 0x153)));
        batch.enter(TapState::RunTestIdle);

        let expected = lowering_batch(TapState::RunTestIdle, &batch);
        for max_payload in [256, 8192] {
            let (end, actions) =
                encode_dr41_batch(TapState::RunTestIdle, &batch, max_payload, 16320).unwrap();
            let (_, ordinary) = encode_batch(
                TapState::RunTestIdle,
                &batch,
                max_payload,
                16320,
                HpmProbeTransport::Jtag,
            )
            .unwrap();
            assert_eq!(end, TapState::RunTestIdle);
            assert!(packet_cost(&actions) < packet_cost(&ordinary));
            assert!(actions.iter().any(|action| matches!(action, Action::Packet(packet) if packet.request[0] == protocol::JTAG_DR41_BATCH)));
            let mut actual = Vec::new();
            for action in &actions {
                let Action::Packet(packet) = action else {
                    panic!("unexpected reset")
                };
                assert!(packet.request.len() <= max_payload && packet.reply_len <= max_payload);
                if packet.request[0] == protocol::JTAG_DR41_BATCH {
                    let count =
                        u16::from_le_bytes(packet.request[2..4].try_into().unwrap()) as usize;
                    assert_eq!(count, packet.records);
                    assert!(count <= 256);
                    for i in 0..count {
                        let entry = &packet.request[4 + i * 8..12 + i * 8];
                        actual.extend([
                            (true, false, false),
                            (false, false, false),
                            (false, false, false),
                        ]);
                        for bit in 0..41 {
                            actual.push((
                                bit == 40,
                                entry[bit / 8] & (1 << (bit % 8)) != 0,
                                packet
                                    .captures
                                    .iter()
                                    .any(|range| range.start == (2 + i * 6) * 8),
                            ));
                        }
                        actual.extend([(true, false, false), (false, false, false)]);
                        let idle = u16::from_le_bytes([entry[6], entry[7]]);
                        actual.extend(std::iter::repeat_n((false, false, false), idle as usize));
                    }
                } else {
                    let mut pos = 2;
                    for _ in 0..packet.records {
                        let info = packet.request[pos];
                        pos += 1;
                        let count = match info & 0x3f {
                            0 => 64,
                            n => n as usize,
                        };
                        for bit in 0..count {
                            actual.push((
                                info & 0x40 != 0,
                                packet.request[pos + bit / 8] & (1 << (bit % 8)) != 0,
                                info & 0x80 != 0,
                            ));
                        }
                        pos += count.div_ceil(8);
                    }
                }
            }
            assert_eq!(actual, expected);

            let mut expected_capture = BitVec::<usize, Lsb0>::new();
            let mut counter = 0usize;
            let captured = execute_actions(&actions, |action| {
                let Action::Packet(packet) = action else {
                    unreachable!()
                };
                let mut response = vec![0u8; packet.reply_len];
                for range in &packet.captures {
                    for bit in range.clone() {
                        let value = counter % 3 == 0;
                        counter += 1;
                        expected_capture.push(value);
                        if value {
                            response[bit / 8] |= 1 << (bit % 8);
                        }
                    }
                }
                Ok(response)
            })
            .unwrap();
            assert_eq!(captured, expected_capture);
        }
        assert_eq!(handles.len(), 258);
    }

    #[test]
    fn packed_cjtag_preserves_clock_runs_and_capture_ranges() {
        let mut batch = JtagBatch::new();
        batch.enter(TapState::ShiftIr);
        batch.exchange_no_capture(BitSequence::from_u64(5, 0x11));
        batch.enter(TapState::RunTestIdle);
        for i in 0..300 {
            batch.enter(TapState::ShiftDr);
            let bits = BitSequence::from_u64(41, i * 0x9e37_79b9);
            if i % 7 == 0 {
                batch.exchange_no_capture(bits);
            } else {
                let _ = batch.exchange(bits);
            }
            batch.enter(TapState::RunTestIdle);
            batch.clock(if i % 13 == 0 { 513 } else { (i % 11) as u32 });
        }
        let expected = lowering_batch(TapState::RunTestIdle, &batch);
        for (max_payload, max_clocks) in [(64, 13), (256, 16320), (8192, 16320)] {
            let (end, actions) = encode_steps(
                TapState::RunTestIdle,
                &batch,
                HpmProbeTransport::Cjtag,
                Encoder::packed(max_payload, max_clocks),
            )
            .unwrap();
            assert_eq!(end, TapState::RunTestIdle);
            let mut actual = Vec::new();
            let mut check = BitVec::<usize, Lsb0>::new();
            let mut sample = 0;
            let captures = execute_actions(&actions, |action| {
                let Action::Packet(packet) = action else {
                    panic!("unexpected reset")
                };
                assert_eq!(packet.request[0], protocol::JTAG_EXECUTE);
                let clocks = u16::from_le_bytes(packet.request[2..4].try_into().unwrap()) as usize;
                assert!(clocks <= max_clocks);
                assert_eq!(packet.request.len(), 4 + clocks.div_ceil(4));
                assert_eq!(packet.reply_len, 4 + clocks.div_ceil(8));
                assert!(packet.request.len() <= max_payload && packet.reply_len <= max_payload);
                let mut response = vec![0; packet.reply_len];
                response[2..4].copy_from_slice(&packet.request[2..4]);
                for index in 0..clocks {
                    let symbol = (packet.request[4 + index / 4] >> (2 * (index % 4))) & 3;
                    let tdo = (index + sample) % 7 < 3;
                    response[4 + index / 8] |= u8::from(tdo) << (index % 8);
                    let captured = packet
                        .captures
                        .iter()
                        .any(|range| range.contains(&(32 + index)));
                    if captured {
                        check.push(tdo);
                    }
                    actual.push((symbol & 2 != 0, symbol & 1 != 0, captured));
                }
                sample += clocks;
                Ok(response)
            })
            .unwrap();
            assert_eq!(actual, expected);
            assert_eq!(captures, check);
            let mut calls = 0;
            assert!(
                execute_actions(&actions, |action| {
                    calls += 1;
                    let Action::Packet(packet) = action else {
                        unreachable!()
                    };
                    let mut response = vec![0; packet.reply_len];
                    response[2] = packet.request[2] ^ 1;
                    Ok(response)
                })
                .is_err()
            );
            assert_eq!(calls, 1);
        }
    }

    #[test]
    fn compact_dr41_rejects_nonmatching_scans_and_excess_idle() {
        let mut batch = JtagBatch::new();
        batch.enter(TapState::ShiftDr);
        let _short = batch.exchange(BitSequence::from_u64(40, 0));
        batch.enter(TapState::RunTestIdle);
        batch.enter(TapState::ShiftDr);
        let _long_idle = batch.exchange(BitSequence::from_u64(41, 0));
        batch.enter(TapState::RunTestIdle);
        batch.clock(513);
        let (_, actions) = encode_dr41_batch(TapState::RunTestIdle, &batch, 8192, 16320).unwrap();
        assert!(actions.iter().all(|action| !matches!(action, Action::Packet(packet) if packet.request[0] == protocol::JTAG_DR41_BATCH)));
    }

    #[test]
    fn long_dr41_fast_path_requires_one_fully_captured_run() {
        let mut batch = JtagBatch::new();
        let mut handles = Vec::new();
        batch.enter(TapState::ShiftIr);
        batch.exchange_no_capture(BitSequence::from_u64(5, 0x11));
        batch.enter(TapState::RunTestIdle);
        for _ in 0..80 {
            batch.enter(TapState::ShiftDr);
            handles.push(batch.exchange(BitSequence::from_u64(41, 0x123456)));
            batch.enter(TapState::RunTestIdle);
            batch.clock(15);
        }
        let (_, packed) = encode_dr41_batch(TapState::RunTestIdle, &batch, 8192, 16320).unwrap();
        assert!(long_captured_dr41_run(&packed));
        let (_, ordinary) = encode_batch(
            TapState::RunTestIdle,
            &batch,
            8192,
            16320,
            HpmProbeTransport::Jtag,
        )
        .unwrap();
        assert!(packet_cost(&packed) <= packet_cost(&ordinary));
        drop(handles.pop());
        let (_, mixed) = encode_dr41_batch(TapState::RunTestIdle, &batch, 8192, 16320).unwrap();
        assert!(!long_captured_dr41_run(&mixed));
    }

    #[test]
    fn cjtag_reacquires_between_captured_scans_and_preserves_results() {
        let mut batch = JtagBatch::new();
        batch.enter(TapState::ShiftDr);
        let _first = batch.exchange(BitSequence::from_u64(7, 0x59));
        batch.enter(TapState::TestLogicReset);
        batch.enter(TapState::ShiftIr);
        let _second = batch.exchange(BitSequence::from_u64(11, 0x35a));
        batch.enter(TapState::TestLogicReset);
        batch.enter(TapState::ShiftDr);
        let _third = batch.exchange(BitSequence::from_u64(13, 0x1234));
        batch.enter(TapState::RunTestIdle);

        for max_clocks in [4, 64] {
            let (end, actions) = encode_batch(
                TapState::RunTestIdle,
                &batch,
                64,
                max_clocks,
                HpmProbeTransport::Cjtag,
            )
            .unwrap();
            assert_eq!(end, TapState::RunTestIdle);
            let mut tap = FullTapState::RunTestIdle;
            let mut resets = 0;
            let mut after_reset = Vec::new();
            let mut tdi = BitVec::<usize, Lsb0>::new();
            let mut expected_capture = BitVec::<usize, Lsb0>::new();
            let captured = execute_actions(&actions, |action| {
                let Action::Packet(packet) = action else {
                    assert!(after_reset.is_empty());
                    assert_eq!(
                        tap,
                        if resets == 0 {
                            FullTapState::Exit1Dr
                        } else {
                            FullTapState::Exit1Ir
                        }
                    );
                    assert_eq!(tdi.len(), if resets == 0 { 7 } else { 18 });
                    resets += 1;
                    after_reset = if resets == 1 {
                        vec![true, true, false, false]
                    } else {
                        vec![true, false, false]
                    };
                    after_reset.reverse();
                    tap = FullTapState::RunTestIdle;
                    return Ok(Vec::new());
                };
                let mut response = vec![protocol::JTAG_SEQUENCE, 0];
                let mut pos = 2;
                for _ in 0..packet.records {
                    let info = packet.request[pos];
                    pos += 1;
                    let count = match info & 0x3f {
                        0 => 64,
                        n => n as usize,
                    };
                    let capture = info & 0x80 != 0;
                    let tms = info & 0x40 != 0;
                    let response_offset = response.len();
                    if capture {
                        response.resize(response_offset + count.div_ceil(8), 0);
                    }
                    for bit in 0..count {
                        let input = packet.request[pos + bit / 8] & (1 << (bit % 8)) != 0;
                        if let Some(expected_tms) = after_reset.pop() {
                            assert_eq!(tms, expected_tms);
                            assert!(!input && !capture);
                        }
                        if capture {
                            assert!(matches!(tap, FullTapState::ShiftDr | FullTapState::ShiftIr));
                            tdi.push(input);
                            let output = expected_capture.len().is_multiple_of(3);
                            expected_capture.push(output);
                            if output {
                                response[response_offset + bit / 8] |= 1 << (bit % 8);
                            }
                        }
                        tap = tap.step(tms);
                    }
                    pos += count.div_ceil(8);
                }
                Ok(response)
            })
            .unwrap();
            assert_eq!(resets, 2);
            assert!(after_reset.is_empty());
            assert_eq!(tap, FullTapState::RunTestIdle);
            assert_eq!(captured, expected_capture);
            let mut expected_tdi = BitVec::<usize, Lsb0>::new();
            for (length, value) in [(7, 0x59), (11, 0x35a), (13, 0x1234)] {
                expected_tdi.extend_from_bitslice(BitSequence::from_u64(length, value).as_bits());
            }
            assert_eq!(tdi, expected_tdi);
        }
    }

    #[test]
    fn sequence_execution_stops_on_reset_failure_or_malformed_reply() {
        let mut batch = JtagBatch::new();
        batch.enter(TapState::TestLogicReset);
        batch.enter(TapState::RunTestIdle);
        batch.clock(1);
        let (_, actions) = encode_batch(
            TapState::RunTestIdle,
            &batch,
            64,
            64,
            HpmProbeTransport::Cjtag,
        )
        .unwrap();
        let mut calls = 0;
        assert!(
            execute_actions(&actions, |_| {
                calls += 1;
                Err(DebugProbeError::Other("reset failed".into()))
            })
            .is_err()
        );
        assert_eq!(calls, 1);
        assert!(
            execute_actions(&actions, |action| match action {
                Action::Reacquire => Ok(Vec::new()),
                Action::Packet(_) => Ok(vec![protocol::JTAG_SEQUENCE]),
            })
            .is_err()
        );
    }

    #[test]
    fn cjtag_reset_state_survives_batch_boundaries_without_reset_clocks() {
        let mut reset = JtagBatch::new();
        reset.enter(TapState::TestLogicReset);
        let (end, reset_actions) = encode_batch(
            TapState::RunTestIdle,
            &reset,
            64,
            64,
            HpmProbeTransport::Cjtag,
        )
        .unwrap();
        assert_eq!(end, TapState::TestLogicReset);
        assert!(matches!(reset_actions.as_slice(), [Action::Reacquire]));

        let mut batch = JtagBatch::new();
        batch.enter(TapState::ShiftDr);
        let (_, actions) = encode_batch(end, &batch, 64, 64, HpmProbeTransport::Cjtag).unwrap();
        let [Action::Packet(packet)] = actions.as_slice() else {
            panic!("expected only the transition from Idle to Shift-DR");
        };
        assert_eq!(packet.request, [protocol::JTAG_SEQUENCE, 2, 0x41, 0, 2, 0]);

        let mut clocks = JtagBatch::new();
        clocks.clock(1);
        assert!(
            encode_batch(
                TapState::TestLogicReset,
                &clocks,
                64,
                64,
                HpmProbeTransport::Cjtag,
            )
            .is_err()
        );
        assert!(
            encode_batch(
                TapState::TestLogicReset,
                &clocks,
                64,
                64,
                HpmProbeTransport::Jtag,
            )
            .is_ok()
        );
    }

    #[test]
    fn sequence_packets_preserve_jtag_clocks_and_capture_across_limits() {
        let mut batch = JtagBatch::new();
        batch.enter(TapState::ShiftIr);
        batch.exchange_no_capture(BitSequence::from_u64(5, 0x11));
        batch.enter(TapState::RunTestIdle);
        batch.clock(71);
        batch.enter(TapState::ShiftDr);
        let _capture = batch.exchange(BitSequence::from_bytes(&[0x96; 700], 5501));
        batch.enter(TapState::RunTestIdle);
        batch.enter(TapState::TestLogicReset);

        let expected = lowering_batch(TapState::RunTestIdle, &batch);
        for (max_payload, max_clocks) in [(64, 70), (512, 512), (8192, 16320)] {
            let (end, actions) = encode_batch(
                TapState::RunTestIdle,
                &batch,
                max_payload,
                max_clocks,
                HpmProbeTransport::Jtag,
            )
            .unwrap();
            assert_eq!(end, TapState::TestLogicReset);
            let mut actual = Vec::new();
            for action in actions {
                let Action::Packet(packet) = action else {
                    panic!("unexpected cJTAG reset");
                };
                assert!(packet.request.len() <= max_payload && packet.reply_len <= max_payload);
                assert!(packet.clocks <= max_clocks && packet.records <= 255);
                let mut pos = 2;
                for _ in 0..packet.records {
                    let info = packet.request[pos];
                    pos += 1;
                    let count = match info & 0x3f {
                        0 => 64,
                        value => value as usize,
                    };
                    for bit in 0..count {
                        actual.push((
                            info & 0x40 != 0,
                            packet.request[pos + bit / 8] & (1 << (bit % 8)) != 0,
                            info & 0x80 != 0,
                        ));
                    }
                    pos += count.div_ceil(8);
                }
                assert_eq!(pos, packet.request.len());
            }
            assert_eq!(actual, expected);
        }
    }
}
