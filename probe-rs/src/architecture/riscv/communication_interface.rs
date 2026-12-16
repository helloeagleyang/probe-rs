//! Debug Module Communication
//!
//! This module implements communication with a
//! Debug Module, as described in the RISC-V debug
//! specification v0.13 and v1.0.

use crate::architecture::riscv::dtm::DtmAccess;
use crate::memory::valid_32bit_address;
use crate::probe::{CommandResult, queue::Handle};
use crate::{
    Error as ProbeRsError, architecture::riscv::*, config::Target, memory_mapped_bitfield_register,
};
use probe_rs_target::{RiscvMemoryAccessMethod, RiscvMemoryAccessOverride};
use std::any::Any;
use std::collections::{HashMap, HashSet};
use std::fmt::Debug;
use std::ops::Range;
use std::sync::Arc;

/// Some error occurred when working with the RISC-V core.
#[derive(thiserror::Error, Debug)]
pub enum RiscvError {
    /// An error occurred during transport
    #[error("Error during transport")]
    DtmOperationFailed,
    /// DMI operation is in progress
    #[error("Transport operation in progress")]
    DtmOperationInProcess,
    /// An error with operating the debug probe occurred.
    #[error("Debug Probe Error")]
    DebugProbe(#[from] DebugProbeError),
    /// A timeout occurred during DMI access.
    #[error("Timeout during DMI access.")]
    Timeout,
    /// An error occurred during the execution of an abstract command.
    #[error("Error occurred during execution of an abstract command: {0:?}")]
    AbstractCommand(AbstractCommandErrorKind),
    /// Program Buffer state could not be made safe for register access or resume.
    #[error("Program Buffer cleanup failed; the hart remains halted: {0}")]
    ProgramBufferCleanupFailed(Box<RiscvError>),
    /// Value does not fit into the abstract command argument width
    #[error("Abstract command argument value {0:#x} does not fit in 32 bits")]
    AbstractArgumentOutOfRange(u64),
    /// The request for reset, resume or halt was not acknowledged.
    #[error("The core did not acknowledge a request for reset, resume or halt")]
    RequestNotAcknowledged,
    /// This debug transport module (DTM) version is currently not supported.
    #[error("The version '{0}' of the debug transport module (DTM) is currently not supported.")]
    UnsupportedDebugTransportModuleVersion(u8),
    /// This version of the debug module is not supported.
    #[error("The version '{0:?}' of the debug module is currently not supported.")]
    UnsupportedDebugModuleVersion(DebugModuleVersion),
    /// The provided csr address was invalid/unsupported
    #[error("CSR at address '{0:x}' is unsupported.")]
    UnsupportedCsrAddress(u16),
    /// The given program buffer register is not supported.
    #[error("Program buffer register '{0}' is currently not supported.")]
    UnsupportedProgramBufferRegister(usize),
    /// The program buffer is too small for the supplied program.
    #[error(
        "Program buffer is too small for supplied program. Required: {required}, Actual: {actual}"
    )]
    ProgramBufferTooSmall {
        /// The required size of the program buffer.
        required: usize,
        /// The actual size of the program buffer.
        actual: usize,
    },
    /// Memory width larger than 32 bits is not supported yet.
    #[error("Memory width larger than 32 bits is not supported yet.")]
    UnsupportedBusAccessWidth(RiscvBusAccess),
    /// An error during system bus access occurred.
    #[error("Error using system bus")]
    SystemBusAccess,
    /// An SBA write stopped after data may already have reached the target.
    #[error("System bus write may have partially completed: {0}")]
    SystemBusWriteIncomplete(#[source] Box<RiscvError>),
    /// The given trigger type is not available for the address breakpoint.
    #[error("Unexpected trigger type {0} for address breakpoint.")]
    UnexpectedTriggerType(u32),
    /// The connected target is not a RISC-V device.
    #[error("Connected target is not a RISC-V device.")]
    NoRiscvTarget,
    /// The target does not support halt after reset.
    #[error("The target does not support halt after reset.")]
    ResetHaltRequestNotSupported,
    /// The result index of a batched command is not available.
    #[error("The requested data is not available due to a previous error.")]
    BatchedResultNotAvailable,
    /// The hart is unavailable
    #[error("The requested hart is unavailable.")]
    HartUnavailable,
}

impl From<RiscvError> for ProbeRsError {
    fn from(err: RiscvError) -> Self {
        match err {
            RiscvError::DebugProbe(e) => e.into(),
            other => ProbeRsError::Riscv(other),
        }
    }
}

/// Errors which can occur while executing an abstract command.
#[derive(Debug)]
pub enum AbstractCommandErrorKind {
    /// An abstract command was executing
    /// while command, `abstractcs`, or `abstractauto`
    /// was written, or when one of the `data` or `progbuf`
    /// registers was read or written. This status is only
    /// written if `cmderr` contains 0.
    Busy = 1,
    /// The requested command is not supported
    NotSupported = 2,
    /// An exception occurred while executing the command (e.g. while executing the Program Buffer).
    Exception = 3,
    /// The abstract command couldn’t
    /// execute because the hart wasn’t in the required
    /// state (running/halted), or unavailable.
    HaltResume = 4,
    /// The abstract command failed due to a
    /// bus error (e.g. alignment, access size, or timeout).
    Bus = 5,
    /// A reserved code. Should not occur.
    _Reserved = 6,
    /// The command failed for another reason.
    Other = 7,
}

impl From<AbstractCommandErrorKind> for RiscvError {
    fn from(err: AbstractCommandErrorKind) -> Self {
        RiscvError::AbstractCommand(err)
    }
}

impl AbstractCommandErrorKind {
    fn parse(status: Abstractcs) -> Result<(), Self> {
        let err = match status.cmderr() {
            0 => return Ok(()),
            1 => Self::Busy,
            2 => Self::NotSupported,
            3 => Self::Exception,
            4 => Self::HaltResume,
            5 => Self::Bus,
            6 => Self::_Reserved,
            7 => Self::Other,
            _ => unreachable!("cmderr is a 3 bit value, values higher than 7 should not occur."),
        };

        Err(err)
    }
}

/// List of all debug module versions.
///
/// The version of the debug module can be read from the version field of the `dmstatus`
/// register.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum DebugModuleVersion {
    /// There is no debug module present.
    NoModule,
    /// The debug module conforms to the version 0.11 of the RISC-V Debug Specification.
    Version0_11,
    /// The debug module conforms to the version 0.13 of the RISC-V Debug Specification.
    Version0_13,
    /// The debug module conforms to the version 1.0 of the RISC-V Debug Specification.
    Version1_0,
    /// The debug module is present, but does not conform to any available version of the RISC-V Debug Specification.
    NonConforming,
    /// Unknown debug module version.
    Unknown(u8),
}

impl DebugModuleVersion {
    fn is_implemented(self) -> bool {
        matches!(
            self,
            DebugModuleVersion::Version0_13 | DebugModuleVersion::Version1_0
        )
    }
}

impl From<u8> for DebugModuleVersion {
    fn from(raw: u8) -> Self {
        match raw {
            0 => Self::NoModule,
            1 => Self::Version0_11,
            2 => Self::Version0_13,
            3 => Self::Version1_0,
            15 => Self::NonConforming,
            other => Self::Unknown(other),
        }
    }
}

/// The ISA of a hart, as the `misa` CSR reports it.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub struct HartIsa {
    /// The width of the base integer ISA in bits: 32, 64 or 128. `None` when `misa.MXL` is not
    /// known.
    pub xlen: Option<u32>,
    /// The `Extensions` field of `misa`. Bit 0 is extension `A`, bit 25 is extension `Z`.
    pub extensions: u32,
}

impl HartIsa {
    /// Decodes a `misa` value that was read with a 32-bit or a 64-bit access.
    ///
    /// Returns `None` for the value 0, which tells that the hart does not implement `misa`.
    pub fn from_misa(misa: u64) -> Option<Self> {
        if misa == 0 {
            return None;
        }

        // On RV64 and RV128, bits 31:30 are in the reserved zero field. A 32-bit access on such a
        // hart returns only these bits, so MXL is not known then.
        let mxl = match (misa >> 30) & 0b11 {
            0 => (misa >> 62) & 0b11,
            mxl => mxl,
        };
        let xlen = match mxl {
            1 => Some(32),
            2 => Some(64),
            3 => Some(128),
            _ => None,
        };

        Some(Self {
            xlen,
            extensions: (misa & 0x3ff_ffff) as u32,
        })
    }

    /// Returns `true` when the hart implements the extension with the letter `extension`.
    pub fn has_extension(&self, extension: char) -> bool {
        let extension = extension.to_ascii_uppercase();
        extension.is_ascii_uppercase() && self.extensions & (1 << (extension as u8 - b'A')) != 0
    }
}

#[derive(Copy, Clone, Debug)]
struct CoreRegisterAbstractCmdSupport(pub u8);

impl CoreRegisterAbstractCmdSupport {
    const READ: Self = Self(1 << 0);
    const WRITE: Self = Self(1 << 1);
    const BOTH: Self = Self(Self::READ.0 | Self::WRITE.0);

    fn supports(&self, o: Self) -> bool {
        self.0 & o.0 == o.0
    }

    fn unset(&mut self, o: Self) {
        self.0 &= !(o.0);
    }
}

#[derive(Copy, Clone, Debug)]
struct MemoryAbstractCmdSupport(pub u8);

impl MemoryAbstractCmdSupport {
    const READ: Self = Self(1 << 0);
    const WRITE: Self = Self(1 << 1);
    const BOTH: Self = Self(Self::READ.0 | Self::WRITE.0);

    fn supports(&self, o: Self) -> bool {
        self.0 & o.0 == o.0
    }

    fn unset(&mut self, o: Self) {
        self.0 &= !(o.0);
    }
}

/// Save stack of a scratch register.
// TODO: we probably only need an Option, we don't seem to use scratch registers in nested situations.
#[derive(Debug, Default)]
struct ScratchState {
    stack: Vec<u64>,
}

impl ScratchState {
    fn push(&mut self, value: u64) {
        self.stack.push(value);
    }

    fn pop(&mut self) -> Option<u64> {
        self.stack.pop()
    }
}

/// Synchronises the caches that the debug module cannot see.
///
/// The system bus master of a debug module is not always coherent with the
/// caches of the core. Memory that the core caches then needs a write back
/// before a system bus access reads it, and an invalidation after a system bus
/// access writes it.
pub trait CacheSync: Debug + Send + Sync {
    /// Writes the caches that hold `range` back to memory.
    fn writeback(
        &self,
        interface: &mut RiscvCommunicationInterface<'_>,
        range: Range<u64>,
    ) -> Result<(), crate::Error>;

    /// Invalidates the caches that hold `range`.
    fn invalidate(
        &self,
        interface: &mut RiscvCommunicationInterface<'_>,
        range: Range<u64>,
    ) -> Result<(), crate::Error>;
}

/// Describes the method which should be used to access memory.
#[derive(Default, Debug)]
pub struct MemoryAccessConfig {
    has_program_buffer: bool,

    /// Opt in to multiword Program Buffer RAM transfers through the data
    /// window. Defaults to off because busy retries may repeat accesses.
    progbuf_multiword: bool,

    cache_sync: Option<Arc<dyn CacheSync>>,

    /// Describes, which memory access method should be used for a given access width
    default_method: HashMap<RiscvBusAccess, MemoryAccessMethod>,

    region_override: HashMap<(Range<u64>, RiscvBusAccess), MemoryAccessMethod>,

    /// Describes if the abstract command supports read or write access
    /// at the given `aamsize`.
    aamsize_info: HashMap<RiscvBusAccess, MemoryAbstractCmdSupport>,
}

impl MemoryAccessConfig {
    /// Sets the default memory access method for the given access width.
    pub fn set_default_method(&mut self, access: RiscvBusAccess, method: MemoryAccessMethod) {
        self.default_method.insert(access, method);
    }

    /// Sets a memory access method override for the given access size and address range.
    pub fn set_region_override(
        &mut self,
        access: RiscvBusAccess,
        range: Range<u64>,
        method: MemoryAccessMethod,
    ) {
        self.region_override.insert((range, access), method);
    }

    /// Applies the memory access overrides of a target description to all access widths.
    pub(crate) fn set_target_overrides(&mut self, overrides: &[RiscvMemoryAccessOverride]) {
        for o in overrides {
            for access in [
                RiscvBusAccess::A8,
                RiscvBusAccess::A16,
                RiscvBusAccess::A32,
                RiscvBusAccess::A64,
                RiscvBusAccess::A128,
            ] {
                self.set_region_override(access, o.range.clone(), o.method.into());
            }
        }
    }

    /// Installs the cache maintenance implementation of the target.
    pub fn set_cache_sync(&mut self, cache_sync: Arc<dyn CacheSync>) {
        self.cache_sync = Some(cache_sync);
    }

    /// Enables multiword Program Buffer RAM transfers through the data window.
    pub fn set_progbuf_multiword(&mut self, enabled: bool) {
        self.progbuf_multiword = enabled;
    }

    /// Whether multiword Program Buffer transfers are enabled.
    pub fn progbuf_multiword(&self) -> bool {
        self.progbuf_multiword
    }

    /// Returns the default memory access method for the given access width.
    pub fn default_method(&self, access: RiscvBusAccess) -> MemoryAccessMethod {
        self.default_method
            .get(&access)
            .copied()
            .unwrap_or(if self.has_program_buffer {
                MemoryAccessMethod::ProgramBuffer
            } else {
                MemoryAccessMethod::AbstractCommand
            })
    }

    /// Returns the memory access method for the given address and access width.
    pub fn method(&self, address: u64, access: RiscvBusAccess) -> MemoryAccessMethod {
        for ((range, method_access), method) in &self.region_override {
            if range.contains(&address) && method_access == &access {
                return *method;
            }
        }

        self.default_method(access)
    }

    /// Returns the memory access method for the given address range and access width.
    pub fn range_method(
        &self,
        address_range: Range<u64>,
        access: RiscvBusAccess,
    ) -> MemoryAccessMethod {
        fn range_overlaps(range: &Range<u64>, address_range: &Range<u64>) -> bool {
            range.start < address_range.end && address_range.start < range.end
        }

        let mut max = self.default_method(access);

        for ((range, method_access), method) in &self.region_override {
            if range_overlaps(range, &address_range) && method_access == &access {
                max = std::cmp::min(*method, max);
            }
        }

        max
    }

    /// Check if an `aamsize` is supported
    fn check_abstract_cmd_aamsize_support(
        &self,
        aamsize: RiscvBusAccess,
        rw: MemoryAbstractCmdSupport,
    ) -> bool {
        if let Some(status) = self.aamsize_info.get(&aamsize) {
            status.supports(rw)
        } else {
            // If not cached yet, assume the aamsize supported
            true
        }
    }

    /// Remember that the given `aamsize` is not supported.
    fn set_abstract_cmd_aamsize_unsupported(
        &mut self,
        aamsize: RiscvBusAccess,
        rw: MemoryAbstractCmdSupport,
    ) {
        let entry = self
            .aamsize_info
            .entry(aamsize)
            .or_insert(MemoryAbstractCmdSupport::BOTH);

        entry.unset(rw);
    }
}

/// A state to carry all the state data across multiple core switches in a session.
#[derive(Debug)]
pub struct RiscvCommunicationInterfaceState {
    /// Debug specification version
    debug_version: DebugModuleVersion,

    /// Size of the program buffer, in 32-bit words
    progbuf_size: u8,

    /// Cache for the program buffer.
    progbuf_cache: [u32; 16],

    /// Number of valid words in the program buffer cache.
    progbuf_cache_len: usize,

    /// Implicit `ebreak` instruction is present after the
    /// the program buffer.
    implicit_ebreak: bool,

    /// Number of data registers for abstract commands
    data_register_count: u8,

    /// Hart-visible address of `data0` (`hartinfo.dataaddr`).
    dataaddr: u32,

    /// Whether the data registers are memory-mapped (`hartinfo.dataaccess`).
    dataaccess: bool,

    /// Number of hart-visible data words (`hartinfo.datasize`).
    datasize: u8,

    /// Number of scratch registers
    nscratch: u8,

    /// Whether the target supports autoexecuting the program buffer
    supports_autoexec: bool,

    /// Extra JTAG idle clocks learned after autoexec busy responses.
    /// A wide count is needed when faster clocks exceed 255 cycles.
    progbuf_read_idle: u16,
    progbuf_write_idle: u16,
    progbuf_multi_read_idle: u16,
    progbuf_multi_write_idle: u16,

    /// Pointer to the configuration string
    confstrptr: Option<u128>,

    /// Width of the `hartsel` register
    hartsellen: u8,

    /// Number of harts
    num_harts: u32,

    /// describes, if the given register can be read / written with an
    /// abstract command at the given access width
    abstract_cmd_register_info:
        HashMap<(RegisterId, RiscvBusAccess), CoreRegisterAbstractCmdSupport>,

    /// First scratch register's state
    s0: ScratchState,

    /// Second scratch register's state
    s1: ScratchState,

    /// The harts that are enabled
    enabled_harts: HashSet<u32>,

    /// When 1, `allunavail` / `anyunavail` stay set until `ackunavail` is written.
    sticky_unavail: bool,

    /// The index of the last selected hart
    last_selected_hart: u32,

    /// Store the value of the `hasresethaltreq` bit of the `dmstatus` register.
    hasresethaltreq: Option<bool>,

    /// Whether the core is currently halted.
    is_halted: bool,

    /// Whether an abstract command is retried after halting the core.
    retrying_abstract_command: bool,

    /// Whether a cache maintenance operation is in progress. The memory access
    /// that carries the operation must not start another one.
    syncing_caches: bool,

    /// The current value of the `dmcontrol` register.
    current_dmcontrol: Dmcontrol,

    memory_access_config: MemoryAccessConfig,

    /// The harts that have `dcsr.ebreak*` set to enter debug mode.
    sw_breakpoint_debug_enabled: HashSet<u32>,

    /// Whether the connected core is 64-bit (RV64). When true, memory access
    /// methods will accept 64-bit addresses and CSR access uses 64-bit data registers.
    pub(super) xlen_64: bool,

    /// When true, `halted_access` will set `dcsr.prv = M` (machine mode) after
    /// every internal halt and restore the original `prv` before resuming.
    ///
    /// Use this on targets (e.g. Nuclei UX600 running Linux) whose ILM/DLM are
    /// not mapped in the supervisor page table: the program buffer must execute
    /// at M-privilege so that physical addresses are used directly.
    pub(crate) force_machine_mode_progbuf: bool,
}

/// Timeout for RISC-V operations.
const RISCV_TIMEOUT: Duration = Duration::from_secs(5);

/// RiscV only supports 12bit CSRs. See
/// [Zicsr](https://riscv.org/wp-content/uploads/2019/06/riscv-spec.pdf#chapter.9) extension
const RISCV_MAX_CSR_ADDR: u16 = 0xFFF;

impl RiscvCommunicationInterfaceState {
    /// Create a new interface state.
    pub fn new() -> Self {
        RiscvCommunicationInterfaceState {
            // Set to the minimum here, will be set to the correct value below
            progbuf_size: 0,
            progbuf_cache: [0u32; 16],
            progbuf_cache_len: 0,

            debug_version: DebugModuleVersion::NonConforming,

            // Assume the implicit ebreak is not present
            implicit_ebreak: false,

            // Set to the minimum here, will be set to the correct value below
            data_register_count: 1,
            dataaddr: 0,
            dataaccess: false,
            datasize: 0,

            nscratch: 0,

            supports_autoexec: false,
            progbuf_read_idle: 0,
            progbuf_write_idle: 0,
            progbuf_multi_read_idle: 0,
            progbuf_multi_write_idle: 0,

            confstrptr: None,

            // Assume maximum value, will be determined exactly alter.
            hartsellen: 20,

            // We assume only a singe hart exists initially
            num_harts: 1,

            abstract_cmd_register_info: HashMap::new(),

            s0: ScratchState::default(),
            s1: ScratchState::default(),
            enabled_harts: HashSet::new(),
            sticky_unavail: false,
            last_selected_hart: 0,
            hasresethaltreq: None,
            is_halted: false,
            retrying_abstract_command: false,
            syncing_caches: false,

            current_dmcontrol: Dmcontrol(0),

            memory_access_config: MemoryAccessConfig::default(),

            sw_breakpoint_debug_enabled: HashSet::new(),

            xlen_64: false,
            force_machine_mode_progbuf: false,
        }
    }

    /// Forget the contents of the program buffer, so that the next program is written again.
    fn invalidate_progbuf_cache(&mut self) {
        self.progbuf_cache_len = 0;
    }

    /// Get the memory access method which should be used for an
    /// access with the specified width.
    fn memory_access_method(
        &mut self,
        access_width: RiscvBusAccess,
        address: u64,
    ) -> MemoryAccessMethod {
        self.memory_access_config.method(address, access_width)
    }

    fn memory_range_access_method(
        &self,
        width: RiscvBusAccess,
        address_range: Range<u64>,
    ) -> MemoryAccessMethod {
        self.memory_access_config.range_method(address_range, width)
    }
}

impl Default for RiscvCommunicationInterfaceState {
    fn default() -> Self {
        Self::new()
    }
}

/// The combined state of a RISC-V debug module and its transport interface.
pub struct RiscvDebugInterfaceState {
    pub(crate) interface_state: RiscvCommunicationInterfaceState,
    pub(super) dtm_state: Box<dyn Any + Send>,
}

impl RiscvDebugInterfaceState {
    pub(crate) fn new(dtm_state: Box<dyn Any + Send>) -> Self {
        Self {
            interface_state: RiscvCommunicationInterfaceState::new(),
            dtm_state,
        }
    }
}

/// A single-use factory for creating RISC-V communication interfaces and their states.
pub trait RiscvInterfaceBuilder<'probe> {
    /// Creates a new RISC-V communication interface state object.
    ///
    /// The state object needs to be stored separately from the communication interface
    /// and can be used to restore the state of the interface at a later time.
    fn create_state(&self) -> RiscvDebugInterfaceState;

    /// Consumes the factory and creates a communication interface
    /// object initialised with the given state.
    fn attach<'state>(
        self: Box<Self>,
        state: &'state mut RiscvDebugInterfaceState,
    ) -> Result<RiscvCommunicationInterface<'state>, DebugProbeError>
    where
        'probe: 'state;

    /// Consumes the factory and creates a communication interface
    /// object using a JTAG tunnel initialised with the given state.
    fn attach_tunneled<'state>(
        self: Box<Self>,
        _tunnel_ir_id: u32,
        _tunnel_ir_width: u32,
        _state: &'state mut RiscvDebugInterfaceState,
    ) -> Result<RiscvCommunicationInterface<'state>, DebugProbeError>
    where
        'probe: 'state,
    {
        Err(DebugProbeError::InterfaceNotAvailable {
            interface_name: "Tunneled RISC-V",
        })
    }

    /// Consumes the factory and creates a communication interface
    /// object initialised with the given state.
    ///
    /// Automatically determines whether to use JTAG tunneling or not from the target.
    fn attach_auto<'state>(
        self: Box<Self>,
        target: &Target,
        state: &'state mut RiscvDebugInterfaceState,
    ) -> Result<RiscvCommunicationInterface<'state>, DebugProbeError>
    where
        'probe: 'state,
    {
        let maybe_tunnel = target.jtag.as_ref().and_then(|j| j.riscv_tunnel.as_ref());
        if let Some(tunnel) = maybe_tunnel {
            self.attach_tunneled(tunnel.ir_id, tunnel.ir_width, state)
        } else {
            self.attach(state)
        }
    }
}

/// A interface that implements controls for RISC-V cores.
#[derive(Debug)]
pub struct RiscvCommunicationInterface<'state> {
    /// The Debug Transport Module (DTM) is used to
    /// communicate with the Debug Module on the target chip.
    dtm: Box<dyn DtmAccess + 'state>,
    state: &'state mut RiscvCommunicationInterfaceState,
}

impl<'state> RiscvCommunicationInterface<'state> {
    /// Creates a new RISC-V communication interface with a given probe driver.
    pub fn new(
        dtm: Box<dyn DtmAccess + 'state>,
        state: &'state mut RiscvCommunicationInterfaceState,
    ) -> Self {
        Self { dtm, state }
    }

    /// Select current hart
    pub fn select_hart(&mut self, hart: u32) -> Result<(), RiscvError> {
        if self.hart_enabled(hart) && self.state.last_selected_hart == hart {
            return Ok(());
        }

        // Since we changed harts, we don't know the state of the Dmcontrol register anymore.
        let mut control = self.read_dm_register::<Dmcontrol>()?;
        control.set_dmactive(true);
        control.set_hartsel(hart);
        // A hart that was unavailable at attach (for example held in reset) may now
        // be running. `ackunavail` clears sticky unavail so we can observe that.
        if self.state.sticky_unavail {
            control.set_ackunavail(true);
        }
        self.write_dm_register(control)?;
        self.state.last_selected_hart = hart;
        self.state.is_halted = false;
        self.state.progbuf_read_idle = 0;
        self.state.progbuf_write_idle = 0;
        self.state.progbuf_multi_read_idle = 0;
        self.state.progbuf_multi_write_idle = 0;

        // The currently-selected hart is reflected in `dmstatus`. We selected a new hart above,
        // but if the hart isn't active then the value won't actually change. Read the value
        // back to make sure the hart is active.
        let selected: Dmcontrol = self.read_dm_register()?;
        if selected.hartsello() != control.hartsello()
            || selected.hartselhi() != control.hartselhi()
        {
            tracing::debug!(
                "hartsel did not take: asked for hart {hart}, DM reports {}:{}",
                selected.hartsello(),
                selected.hartselhi()
            );
            self.state.enabled_harts.remove(&hart);
            return Err(RiscvError::HartUnavailable);
        }

        let status: Dmstatus = self.read_dm_register()?;
        if status.anynonexistent() || status.allunavail() {
            self.state.enabled_harts.remove(&hart);
            return Err(RiscvError::HartUnavailable);
        }

        self.state.enabled_harts.insert(hart);

        if status.anyhavereset() {
            self.acknowledge_reset(hart)?;
        }

        Ok(())
    }

    /// Acknowledge that `hart` was reset, and forget the debug configuration that the reset
    /// cleared.
    ///
    /// A reset clears `dcsr`, so halt-on-`ebreak` must be enabled again. This happens when
    /// firmware starts a secondary core: without it, an `ebreak` on that hart traps into the
    /// firmware exception handler instead of entering debug mode.
    fn acknowledge_reset(&mut self, hart: u32) -> Result<(), RiscvError> {
        tracing::debug!("Hart {hart} was reset, re-applying the debug configuration");
        self.state.sw_breakpoint_debug_enabled.remove(&hart);

        let mut control = self.read_dm_register::<Dmcontrol>()?;
        control.set_dmactive(true);
        control.set_ackhavereset(true);
        self.write_dm_register(control)?;

        Ok(())
    }

    /// Check if the given hart is enabled
    pub fn hart_enabled(&self, hart: u32) -> bool {
        self.state.enabled_harts.contains(&hart)
    }

    /// Returns the number of harts that the debug module reports.
    ///
    /// The value is valid after [`Self::enter_debug_mode`].
    pub fn num_harts(&self) -> u32 {
        self.state.num_harts
    }

    /// Returns the version of the debug module.
    ///
    /// The value is valid after [`Self::enter_debug_mode`].
    pub fn debug_module_version(&self) -> DebugModuleVersion {
        self.state.debug_version
    }

    /// Reads the ISA of the selected hart from the `misa` CSR.
    ///
    /// A running hart is halted for the read, and resumed after it. Returns `None` when the hart
    /// does not implement `misa`.
    pub fn read_hart_isa(&mut self) -> Result<Option<HartIsa>, RiscvError> {
        let status: Dmstatus = self.read_dm_register()?;
        if status.anynonexistent() || status.allunavail() {
            return Err(RiscvError::HartUnavailable);
        }

        self.state.is_halted = status.allhalted();
        let was_running = !self.state.is_halted;
        if was_running {
            self.halt_selected_hart(Duration::from_millis(100))?;
        }

        let misa = self.read_misa();

        if was_running {
            self.resume_core()?;
        }

        Ok(HartIsa::from_misa(misa?))
    }

    /// Halts the selected hart.
    ///
    /// Unlike [`Self::halt`], this does not change the debug configuration of the hart.
    fn halt_selected_hart(&mut self, timeout: Duration) -> Result<(), RiscvError> {
        let mut dmcontrol = self.state.current_dmcontrol;
        dmcontrol.set_dmactive(true);
        dmcontrol.set_haltreq(true);
        self.write_dm_register(dmcontrol)?;

        let halted = self.wait_for_core_halted(timeout);

        // A halt request that stays set halts the hart again when it comes out of reset.
        dmcontrol.set_haltreq(false);
        self.write_dm_register(dmcontrol)?;

        if halted.is_err() && self.core_halted()? {
            self.resume_core()?;
        }

        halted
    }

    /// Reads `misa` of the halted hart at the width of the hart.
    fn read_misa(&mut self) -> Result<u64, RiscvError> {
        // The debug specification requires abstract access to the GPRs at XLEN, and an RV32 hart
        // rejects a 64-bit access. A program buffer access saves and restores `s0` at the XLEN
        // that is set, so a wrong XLEN corrupts `s0` of an RV64 hart.
        let xlen_64 = match self.abstract_cmd_register_read_64(registers::S0) {
            Ok(_) => true,
            Err(RiscvError::AbstractCommand(_)) => false,
            Err(error) => return Err(error),
        };

        let saved_xlen_64 = std::mem::replace(&mut self.state.xlen_64, xlen_64);
        let misa = self.read_csr(Misa::ADDRESS_OFFSET as u16);
        self.state.xlen_64 = saved_xlen_64;

        misa
    }

    /// Assert the target reset
    pub fn target_reset_assert(&mut self) -> Result<(), DebugProbeError> {
        self.dtm.target_reset_assert()
    }

    /// Deassert the target reset.
    pub fn target_reset_deassert(&mut self) -> Result<(), DebugProbeError> {
        self.dtm.target_reset_deassert()
    }

    /// Read the targets idcode used as hint for chip detection
    pub fn read_idcode(&mut self) -> Result<Option<u32>, DebugProbeError> {
        self.dtm.read_idcode()
    }

    fn save_s0(&mut self) -> Result<bool, RiscvError> {
        let s0 = self.read_register_xlen(registers::S0)?;

        self.state.s0.push(s0);

        Ok(true)
    }

    fn restore_s0(&mut self, saved: bool) -> Result<(), RiscvError> {
        if saved {
            let s0 = self.state.s0.pop().unwrap();

            self.restore_scratch(registers::S0, s0)?;
        }

        Ok(())
    }

    fn save_s1(&mut self) -> Result<bool, RiscvError> {
        let s1 = self.read_register_xlen(registers::S1)?;

        self.state.s1.push(s1);

        Ok(true)
    }

    fn restore_s1(&mut self, saved: bool) -> Result<(), RiscvError> {
        if saved {
            let s1 = self.state.s1.pop().unwrap();

            self.restore_scratch(registers::S1, s1)?;
        }

        Ok(())
    }

    /// Give a scratch register its old value back.
    ///
    /// The program buffer may still run, and the debug module rejects an abstract
    /// command while it runs. Wait for the program buffer and write again in that
    /// case, so that a memory access does not need a round trip of its own to see
    /// the program buffer finish.
    fn restore_scratch(
        &mut self,
        regno: impl Into<RegisterId>,
        value: u64,
    ) -> Result<(), RiscvError> {
        let regno = regno.into();

        match self.write_register_xlen(regno, value) {
            Err(RiscvError::AbstractCommand(AbstractCommandErrorKind::Busy)) => {
                self.clear_abstract_command_error()?;
                self.wait_for_abstract_idle(PROGBUF_TIMEOUT)?;
                self.write_register_xlen(regno, value)
            }
            other => other,
        }
    }

    /// Enable the debug module on the target and detect which features
    /// are supported.
    pub fn enter_debug_mode(&mut self) -> Result<(), RiscvError> {
        tracing::debug!("Building RISC-V interface");
        self.state.progbuf_read_idle = 0;
        self.state.progbuf_write_idle = 0;
        self.state.progbuf_multi_read_idle = 0;
        self.state.progbuf_multi_write_idle = 0;
        self.dtm.init()?;

        // Reset error bits from previous connections
        self.dtm.clear_error_state()?;

        // enable the debug module
        let mut control = Dmcontrol(0);
        control.set_dmactive(true);
        self.schedule_write_dm_register(control)?;

        // read the  version of the debug module
        let status: Dmstatus = self.read_dm_register()?;

        self.state.invalidate_progbuf_cache();
        self.state.memory_access_config = MemoryAccessConfig::default();
        self.state.debug_version = DebugModuleVersion::from(status.version() as u8);
        self.state.is_halted = status.allhalted();

        if !self.state.debug_version.is_implemented() {
            return Err(RiscvError::UnsupportedDebugModuleVersion(
                self.state.debug_version,
            ));
        }

        self.state.implicit_ebreak = status.impebreak();

        // check if the configuration string pointer is valid, and retrieve it, if valid
        self.state.confstrptr = if status.confstrptrvalid() {
            let confstrptr_0: Confstrptr0 = self.read_dm_register()?;
            let confstrptr_1: Confstrptr1 = self.read_dm_register()?;
            let confstrptr_2: Confstrptr2 = self.read_dm_register()?;
            let confstrptr_3: Confstrptr3 = self.read_dm_register()?;
            let confstrptr = (u32::from(confstrptr_0) as u128)
                | ((u32::from(confstrptr_1) as u128) << 32)
                | ((u32::from(confstrptr_2) as u128) << 64)
                | ((u32::from(confstrptr_3) as u128) << 96);
            Some(confstrptr)
        } else {
            None
        };

        tracing::debug!("dmstatus: {:?}", status);

        // Select all harts to determine the width
        // of the hartsel register.
        let mut control = Dmcontrol(0);
        control.set_dmactive(true);
        control.set_hartsel(0xffff_ffff);

        self.schedule_write_dm_register(control)?;

        let control = self.read_dm_register::<Dmcontrol>()?;

        self.state.hartsellen = control.hartsel().count_ones() as u8;

        tracing::debug!("HARTSELLEN: {}", self.state.hartsellen);

        // Determine number of harts

        let max_hart_index = 2u32.pow(self.state.hartsellen as u32);

        // Hart 0 exists on every chip
        let mut num_harts = 1;
        self.state.enabled_harts.clear();
        self.state.enabled_harts.insert(0);

        // Check if anynonexistent is available.
        // Some chips that have only one hart do not implement anynonexistent and allnonexistent.
        // So let's check max hart index to see if we can use it reliably,
        // or else we will assume only one hart exists.
        let mut control = Dmcontrol(0);
        control.set_dmactive(true);
        control.set_hartsel(max_hart_index - 1);
        self.schedule_write_dm_register(control)?;

        // Check if the anynonexistent works
        let status: Dmstatus = self.read_dm_register()?;

        // Spec 1.0: stickyunavail means allunavail/anyunavail stay set until
        // the debugger writes ackunavail=1. Check once and apply throughout.
        self.state.sticky_unavail = status.stickyunavail();

        if status.anynonexistent() {
            for hart_index in 1..max_hart_index {
                let mut control = Dmcontrol(0);
                control.set_dmactive(true);
                control.set_hartsel(hart_index);
                // Clear any sticky unavail state so we read fresh availability.
                if self.state.sticky_unavail {
                    control.set_ackunavail(true);
                }

                self.schedule_write_dm_register(control)?;

                // Check if the current hart exists
                let status: Dmstatus = self.read_dm_register()?;

                if status.anynonexistent() {
                    break;
                }

                if !status.allunavail() {
                    self.state.enabled_harts.insert(num_harts);
                }

                num_harts += 1;
            }
        } else {
            tracing::debug!("anynonexistent not supported, assuming only one hart exists")
        }

        tracing::debug!("Number of harts: {}", num_harts);

        self.state.num_harts = num_harts;

        // Select hart 0 again - assuming all harts are same in regards of discovered features.
        // For spec 1.0 DMs, set the keepalive hint to discourage the hart from
        // entering a low-power state while we are attached.
        let mut control = Dmcontrol(0);
        control.set_dmactive(true);
        control.set_hartsel(0);
        if self.state.debug_version == DebugModuleVersion::Version1_0 {
            control.set_setkeepalive(true);
        }

        self.schedule_write_dm_register(control)?;
        self.state.last_selected_hart = 0;

        // determine size of the program buffer, and number of data
        // registers for abstract commands
        let abstractcs: Abstractcs = self.read_dm_register()?;

        self.state.progbuf_size = abstractcs.progbufsize() as u8;
        self.state.memory_access_config.has_program_buffer = self.state.progbuf_size != 0;
        tracing::debug!("Program buffer size: {}", self.state.progbuf_size);

        self.state.data_register_count = abstractcs.datacount() as u8;
        tracing::debug!(
            "Number of data registers: {}",
            self.state.data_register_count
        );

        // determine more information about hart
        let hartinfo: Hartinfo = self.read_dm_register()?;

        self.state.nscratch = hartinfo.nscratch() as u8;
        self.state.dataaddr = hartinfo.dataaddr();
        self.state.dataaccess = hartinfo.dataaccess();
        self.state.datasize = hartinfo.datasize() as u8;
        tracing::debug!(
            "Number of dscratch registers: {}, data window at {:#x} (memory-mapped: {})",
            self.state.nscratch,
            self.state.dataaddr,
            self.state.dataaccess
        );

        // determine if autoexec works
        let mut abstractauto = Abstractauto(0);
        abstractauto.set_autoexecprogbuf(2u32.pow(self.state.progbuf_size as u32) - 1);
        abstractauto.set_autoexecdata(2u32.pow(self.state.data_register_count as u32) - 1);

        self.schedule_write_dm_register(abstractauto)?;

        let abstractauto_readback: Abstractauto = self.read_dm_register()?;

        self.state.supports_autoexec = abstractauto_readback == abstractauto;
        tracing::debug!("Support for autoexec: {}", self.state.supports_autoexec);

        // clear abstractauto
        abstractauto = Abstractauto(0);
        self.schedule_write_dm_register(abstractauto)?;

        // determine support system bus access
        let sbcs = self.read_dm_register::<Sbcs>()?;

        // Only version 1 is supported, this means that
        // the system bus access conforms to the debug
        // specification 13.2.
        if sbcs.sbversion() == 1 {
            // When possible, we use system bus access for memory access

            if sbcs.sbaccess8() {
                self.state
                    .memory_access_config
                    .set_default_method(RiscvBusAccess::A8, MemoryAccessMethod::SystemBus);
            }

            if sbcs.sbaccess16() {
                self.state
                    .memory_access_config
                    .set_default_method(RiscvBusAccess::A16, MemoryAccessMethod::SystemBus);
            }

            if sbcs.sbaccess32() {
                self.state
                    .memory_access_config
                    .set_default_method(RiscvBusAccess::A32, MemoryAccessMethod::SystemBus);
            }

            if sbcs.sbaccess64() {
                self.state
                    .memory_access_config
                    .set_default_method(RiscvBusAccess::A64, MemoryAccessMethod::SystemBus);
            }

            if sbcs.sbaccess128() {
                self.state
                    .memory_access_config
                    .set_default_method(RiscvBusAccess::A128, MemoryAccessMethod::SystemBus);
            }
        } else {
            tracing::debug!(
                "System bus interface version {} is not supported.",
                sbcs.sbversion()
            );
        }

        Ok(())
    }

    /// Disable debugging on the target.
    ///
    /// Always attempts to deassert `dmcontrol.dmactive` even when earlier
    /// cleanup steps (e.g. clearing software-breakpoint enable in DCSR)
    /// fail.  Without this, a stuck DM (dmistat=3) caused by an abrupt
    /// disconnect leaves the debug module active with no way to recover
    /// short of a full power cycle.
    pub fn disable_debug_module(&mut self) -> Result<(), RiscvError> {
        // Best-effort: try to clear ebreak bits in DCSR, but do not let
        // failure prevent us from deactivating the debug module below.
        if let Err(e) = self.debug_on_sw_breakpoint(false) {
            tracing::warn!(
                "disable_debug_module: could not clear sw-breakpoint state: {:?}",
                e
            );
        }

        // Clear any sticky DMI errors (dmistat=3) that may have accumulated
        // from timed-out operations, so the final dmactive=0 write can
        // actually reach the debug module.
        if let Err(e) = self.dtm.clear_error_state() {
            tracing::warn!(
                "disable_debug_module: could not clear DMI error state: {:?}",
                e
            );
        }

        let mut control = Dmcontrol(0);
        control.set_dmactive(false);
        self.write_dm_register(control)?;

        Ok(())
    }

    /// Halt all harts on the target.
    pub fn halt(&mut self, timeout: Duration) -> Result<(), RiscvError> {
        // Fast path.
        // Try to do the halt, in a single step.
        let mut dmcontrol = self.state.current_dmcontrol;
        tracing::debug!(
            "Before requesting halt, the Dmcontrol register value was: {:?}",
            dmcontrol
        );

        dmcontrol.set_dmactive(true);
        dmcontrol.set_haltreq(true);

        self.schedule_write_dm_register(dmcontrol)?;

        let result_status_idx = self.schedule_read_dm_register::<Dmstatus>()?;

        // clear the halt request
        dmcontrol.set_haltreq(false);
        self.write_dm_register(dmcontrol)?;

        let result_status = Dmstatus(self.dtm.read_deferred_result(result_status_idx)?.into_u32());

        if !result_status.allhalted() {
            // Not every core has halted in time. Let's do things slowly.

            // set the halt request again
            dmcontrol.set_haltreq(true);
            self.write_dm_register(dmcontrol)?;

            // Wait until halted state is active again.
            self.wait_for_core_halted(timeout)?;

            // clear the halt request
            dmcontrol.set_haltreq(false);
            self.write_dm_register(dmcontrol)?;
        }

        // Both paths above guarantee the core is halted here.
        self.state.is_halted = true;

        if !self
            .state
            .sw_breakpoint_debug_enabled
            .contains(&self.state.last_selected_hart)
        {
            self.debug_on_sw_breakpoint(true)?;
        }

        Ok(())
    }

    /// Halts the core and returns `true` if the core was running before the halt.
    pub(crate) fn halt_with_previous(&mut self, timeout: Duration) -> Result<bool, RiscvError> {
        let was_running = if self.state.is_halted {
            // Core is already halted, we don't need to do anything.
            false
        } else {
            // If we have not halted the core, it may still be halted on a breakpoint, for example.
            // Let's check status.
            let status_idx = self.schedule_read_dm_register::<Dmstatus>()?;
            self.halt(timeout)?;
            let before_status = Dmstatus(self.dtm.read_deferred_result(status_idx)?.into_u32());

            !before_status.allhalted()
        };

        Ok(was_running)
    }

    pub(crate) fn core_info(&mut self) -> Result<CoreInformation, RiscvError> {
        Ok(CoreInformation {
            pc: self.read_csr(super::registers::PC.id().0)?,
        })
    }

    /// Return whether or not the core is halted.
    pub fn core_halted(&mut self) -> Result<bool, RiscvError> {
        if !self.state.is_halted {
            let dmstatus: Dmstatus = self.read_dm_register()?;

            tracing::trace!("{:?}", dmstatus);

            self.state.is_halted = dmstatus.allhalted();
        }

        Ok(self.state.is_halted)
    }

    pub(crate) fn wait_for_core_halted(&mut self, timeout: Duration) -> Result<(), RiscvError> {
        // Wait until halted state is active again.
        let start = Instant::now();

        while !self.core_halted()? {
            if start.elapsed() >= timeout {
                return Err(RiscvError::Timeout);
            }
            // Wait a bit before polling again.
            std::thread::sleep(Duration::from_millis(1));
        }

        Ok(())
    }

    // DCSR register number and privilege-level constants, shared across
    // halted_access setup and restore paths.
    const DCSR_REGNO: u16 = 0x7b0;
    const PRV_MASK: u32 = 0x3;
    const PRV_M: u32 = 0x3;
    /// Bit 15: ebreakm -- when set, `ebreak` in M-mode enters debug mode
    /// rather than taking a normal M-mode exception.  Without this bit the
    /// implicit `ebreak` at the end of the program buffer would exit debug
    /// mode and set cmderr=4 (halt/resume).
    const EBREAKM: u32 = 1 << 15;

    /// Executes an operation while the core is halted.
    pub fn halted_access<R>(
        &mut self,
        op: impl FnOnce(&mut Self) -> Result<R, RiscvError>,
    ) -> Result<R, RiscvError> {
        let was_running = self.halt_with_previous(Duration::from_millis(100))?;

        // If requested, force the program buffer privilege level to machine mode
        // so that memory accesses bypass the MMU and use physical addresses.
        //
        // `dcsr.prv` is a hardware-written field: the CPU sets it to the
        // privilege level at which it halted.  When Linux halts in supervisor
        // mode (dcsr.prv = S), virtual memory is active in the program buffer,
        // and on-chip SRAMs at their physical addresses (ILM 0x80000000, DLM
        // 0x90000000) may not be mapped or may be write-protected in the
        // supervisor page table.  Forcing prv = M gives direct physical access.
        //
        // IMPORTANT: we first try abstract register commands.  If they return
        // NotSupported (e.g. FU740 DM has no abstract CSR support), fall back
        // to an *inline* program-buffer CSR read that does NOT call
        // halted_access (avoiding infinite recursion).  The inline approach
        // saves/restores s0 via abstract GPR commands (which the DM does
        // support) and uses csrr/csrw instructions in the program buffer.
        let saved_prv: Option<u32> = if self.state.force_machine_mode_progbuf {
            // Try abstract command first, then progbuf fallback.
            match self.read_dcsr_inline() {
                Ok(dcsr) => {
                    let prv = dcsr & Self::PRV_MASK;
                    let need_prv = prv != Self::PRV_M;
                    let need_ebreakm = (dcsr & Self::EBREAKM) == 0;
                    if need_prv || need_ebreakm {
                        let dcsr_new =
                            (dcsr & !Self::PRV_MASK & !Self::EBREAKM) | Self::PRV_M | Self::EBREAKM;
                        tracing::trace!(
                            "halted_access: updating DCSR {:#010x} -> {:#010x}",
                            dcsr,
                            dcsr_new,
                        );
                        if let Err(e) = self.write_dcsr_inline(dcsr_new) {
                            tracing::warn!("halted_access: could not update DCSR: {:?}", e);
                            // Write failed -- do not record prv so the restore
                            // path is skipped and op() errors are not masked.
                            None
                        } else {
                            Some(prv)
                        }
                    } else {
                        Some(prv)
                    }
                }
                Err(e) => {
                    tracing::warn!("halted_access: could not read DCSR: {:?}", e);
                    None
                }
            }
        } else {
            None
        };

        let result = op(self);

        if matches!(&result, Err(RiscvError::ProgramBufferCleanupFailed(_))) {
            return result;
        }

        // Restore the original dcsr.prv when it was not already M-mode.
        // Note: ebreakm is intentionally left set -- it must remain enabled
        // for progbuf-based debug access to work on targets like FU740.
        if let Some(prv) = saved_prv
            && prv != Self::PRV_M
        {
            match self.read_dcsr_inline() {
                Ok(dcsr) => {
                    let new_dcsr = (dcsr & !Self::PRV_MASK) | prv;
                    let _ = self.write_dcsr_inline(new_dcsr);
                }
                Err(e) => {
                    tracing::warn!(
                        "Failed to restore dcsr.prv after halted_access: {e}. \
                         Core may resume with incorrect privilege level."
                    );
                }
            }
        }

        if was_running {
            self.resume_core()?;
        }

        result
    }

    /// Read DCSR without recursing into `halted_access`.
    ///
    /// Tries abstract CSR command first.  If that returns `NotSupported`
    /// (e.g. FU740 DM), falls back to an inline program-buffer `csrr`
    /// that saves/restores s0 via abstract GPR commands.
    ///
    /// Uses the correct aarsize for the target's XLEN so that strict DM
    /// implementations do not reject the access.
    fn read_dcsr_inline(&mut self) -> Result<u32, RiscvError> {
        match self.abstract_cmd_csr_read(Self::DCSR_REGNO) {
            Ok(v) => return Ok(v),
            Err(RiscvError::AbstractCommand(AbstractCommandErrorKind::NotSupported)) => {}
            Err(e) => return Err(e),
        }

        let csrr_cmd = assembly::csrr(8, Self::DCSR_REGNO);
        self.schedule_setup_program_buffer(&[csrr_cmd])?;

        let postexec_cmd = self.postexec_command();

        self.run_with_s0_saved(|core| {
            core.execute_abstract_command(postexec_cmd.0)?;
            core.read_register_xlen(registers::S0).map(|v| v as u32)
        })
    }

    /// Write DCSR without recursing into `halted_access`.
    ///
    /// Same strategy as [`Self::read_dcsr_inline`]: abstract first, then
    /// inline progbuf.
    fn write_dcsr_inline(&mut self, value: u32) -> Result<(), RiscvError> {
        match self.abstract_cmd_csr_write(Self::DCSR_REGNO, value) {
            Ok(()) => return Ok(()),
            Err(RiscvError::AbstractCommand(AbstractCommandErrorKind::NotSupported)) => {}
            Err(e) => return Err(e),
        }

        let csrw_cmd = assembly::csrw(Self::DCSR_REGNO, 8);
        self.schedule_setup_program_buffer(&[csrw_cmd])?;

        let postexec_cmd = self.postexec_command();

        self.run_with_s0_saved(|core| {
            core.write_register_xlen(registers::S0, value as u64)?;
            core.execute_abstract_command(postexec_cmd.0)
        })
    }

    /// Read a CSR register, returning its value as a `u64`.
    ///
    /// Dispatches to a 32- or 64-bit abstract command based on the XLEN mode.  Falls back to the
    /// program buffer if abstract commands are not supported.  On RV32 the result is zero-extended
    /// to `u64`; callers that need a `u32` should truncate with `as u32`.
    pub(super) fn read_csr(&mut self, address: u16) -> Result<u64, RiscvError> {
        // We need to use the "Access Register Command", which has cmdtype 0
        // write needs to be clear, transfer has to be set
        tracing::debug!("Reading CSR {:#x}", address);
        // Always try to read register with abstract command, fallback to
        // program buffer if not supported.
        let result = if self.state.xlen_64 {
            self.abstract_cmd_register_read_64(address)
        } else {
            self.abstract_cmd_register_read(address).map(u64::from)
        };

        match result {
            Err(RiscvError::AbstractCommand(AbstractCommandErrorKind::NotSupported)) => {
                tracing::debug!(
                    "Could not read CSR {:#x} with abstract command, falling back to program buffer",
                    address
                );
                self.read_csr_progbuf(address)
            }
            other => other,
        }
    }

    /// Write a CSR register.
    ///
    /// Dispatches to a 32- or 64-bit abstract command based on the XLEN mode.  Falls back to the
    /// program buffer if abstract commands are not supported.
    pub fn write_csr(&mut self, address: u16, value: u64) -> Result<(), RiscvError> {
        tracing::debug!("Writing CSR {:#x}", address);
        let result = if self.state.xlen_64 {
            self.abstract_cmd_register_write_64(address, value)
        } else {
            self.abstract_cmd_register_write(address, value as u32)
        };
        match result {
            Err(RiscvError::AbstractCommand(AbstractCommandErrorKind::NotSupported)) => {
                tracing::debug!(
                    "Could not write CSR {:#x} with abstract command, falling back to program buffer",
                    address
                );
                self.write_csr_progbuf(address, value)
            }
            other => other,
        }
    }

    /// Read a 64-bit general-purpose or CSR register using an abstract command with aarsize=A64.
    ///
    /// On success, returns the 64-bit value assembled from `data1` (high) and `data0` (low).
    pub(super) fn abstract_cmd_register_read_64(
        &mut self,
        regno: impl Into<RegisterId>,
    ) -> Result<u64, RiscvError> {
        let regno = regno.into();

        if !self.check_abstract_cmd_register_support(
            regno,
            RiscvBusAccess::A64,
            CoreRegisterAbstractCmdSupport::READ,
        ) {
            return Err(RiscvError::AbstractCommand(
                AbstractCommandErrorKind::NotSupported,
            ));
        }

        let mut command = AccessRegisterCommand(0);
        command.set_cmd_type(0);
        command.set_transfer(true);
        command.set_aarsize(RiscvBusAccess::A64);
        command.set_regno(regno.0 as u32);

        match self.execute_abstract_command(command.0) {
            Ok(_) => (),
            err @ Err(RiscvError::AbstractCommand(AbstractCommandErrorKind::NotSupported)) => {
                self.set_abstract_cmd_register_unsupported(
                    regno,
                    RiscvBusAccess::A64,
                    CoreRegisterAbstractCmdSupport::READ,
                );
                err?;
            }
            Err(e) => return Err(e),
        }

        let data0: Data0 = self.read_dm_register()?;
        let data1: Data1 = self.read_dm_register()?;
        let low: u32 = data0.into();
        let high: u32 = data1.into();

        Ok(((high as u64) << 32) | (low as u64))
    }

    /// Write a 64-bit general-purpose or CSR register using an abstract command with aarsize=A64.
    pub(super) fn abstract_cmd_register_write_64(
        &mut self,
        regno: impl Into<RegisterId>,
        value: u64,
    ) -> Result<(), RiscvError> {
        let regno = regno.into();

        if !self.check_abstract_cmd_register_support(
            regno,
            RiscvBusAccess::A64,
            CoreRegisterAbstractCmdSupport::WRITE,
        ) {
            return Err(RiscvError::AbstractCommand(
                AbstractCommandErrorKind::NotSupported,
            ));
        }

        let low = (value & 0xffff_ffff) as u32;
        let high = (value >> 32) as u32;

        // Write data1 (high) then data0 (low); side-effects triggered by data0 write.
        self.schedule_write_dm_register(Data1(high))?;
        self.schedule_write_dm_register(Data0(low))?;

        let mut command = AccessRegisterCommand(0);
        command.set_cmd_type(0);
        command.set_transfer(true);
        command.set_write(true);
        command.set_aarsize(RiscvBusAccess::A64);
        command.set_regno(regno.0 as u32);

        match self.execute_abstract_command(command.0) {
            Ok(()) => Ok(()),
            err @ Err(RiscvError::AbstractCommand(AbstractCommandErrorKind::NotSupported)) => {
                self.set_abstract_cmd_register_unsupported(
                    regno,
                    RiscvBusAccess::A64,
                    CoreRegisterAbstractCmdSupport::WRITE,
                );
                err
            }
            Err(e) => Err(e),
        }
    }

    fn abstract_cmd_csr_read(&mut self, csr: u16) -> Result<u32, RiscvError> {
        if self.state.xlen_64 {
            self.abstract_cmd_register_read_64(csr).map(|v| v as u32)
        } else {
            self.abstract_cmd_register_read(csr)
        }
    }

    fn abstract_cmd_csr_write(&mut self, csr: u16, value: u32) -> Result<(), RiscvError> {
        if self.state.xlen_64 {
            self.abstract_cmd_register_write_64(csr, value as u64)
        } else {
            self.abstract_cmd_register_write(csr, value)
        }
    }

    /// Read a register with an abstract command of the target's XLEN width.
    fn read_register_xlen(&mut self, regno: impl Into<RegisterId>) -> Result<u64, RiscvError> {
        let regno = regno.into();

        if self.state.xlen_64 {
            self.abstract_cmd_register_read_64(regno)
        } else {
            self.abstract_cmd_register_read(regno).map(u64::from)
        }
    }

    /// Write a register with an abstract command of the target's XLEN width.
    ///
    /// On RV64 a narrow (A32) abstract write sign-extends the value, turning an address
    /// with bit 31 set (e.g. 0x8000_0000) into a large negative 64-bit value.
    fn write_register_xlen(
        &mut self,
        regno: impl Into<RegisterId>,
        value: u64,
    ) -> Result<(), RiscvError> {
        let regno = regno.into();

        if self.state.xlen_64 {
            self.abstract_cmd_register_write_64(regno, value)
        } else {
            self.abstract_cmd_register_write(regno, value as u32)
        }
    }

    /// Save S0, run `op`, restore S0 unconditionally, then return the result.
    fn run_with_s0_saved<R>(
        &mut self,
        op: impl FnOnce(&mut Self) -> Result<R, RiscvError>,
    ) -> Result<R, RiscvError> {
        let saved = self.read_register_xlen(registers::S0)?;
        let result = op(self);
        let _ = self.write_register_xlen(registers::S0, saved);
        result
    }

    /// Write an address into S0 and schedule a progbuf execution.
    ///
    /// On RV64 the abstract command used for the write cannot set `postexec` at
    /// the same time as a 64-bit register transfer (the DM would interpret it as
    /// two separate operations).  Instead we write S0 via a plain register write
    /// first, then issue a separate execute-only abstract command.
    ///
    /// On RV32 the write and execute are combined in a single `transfer=true,
    /// postexec=true` A32 command, matching the existing behaviour.
    fn schedule_write_address_to_s0_and_exec(&mut self, address: u64) -> Result<(), RiscvError> {
        if self.state.xlen_64 {
            self.abstract_cmd_register_write_64(registers::S0, address)?;
            let mut command = AccessRegisterCommand(0);
            command.set_cmd_type(0);
            command.set_transfer(false);
            command.set_postexec(true);
            command.set_regno(registers::S0.id.0 as u32);
            self.schedule_write_dm_register(command)
        } else {
            self.schedule_write_dm_register(Data0(address as u32))?;
            let mut command = AccessRegisterCommand(0);
            command.set_cmd_type(0);
            command.set_transfer(true);
            command.set_write(true);
            command.set_aarsize(RiscvBusAccess::A32);
            command.set_postexec(true);
            command.set_regno(registers::S0.id.0 as u32);
            self.schedule_write_dm_register(command)
        }
    }

    /// Mark this interface as operating in RV64 mode.
    ///
    /// In RV64 mode, memory access methods accept 64-bit addresses without
    /// the `valid_32bit_address` restriction.
    pub(crate) fn set_xlen_64(&mut self, is_64: bool) {
        self.state.xlen_64 = is_64;
    }

    /// Enable machine-mode execution inside `halted_access`.
    ///
    /// When set, `halted_access` writes `dcsr.prv = M` after every internal
    /// halt so that program-buffer instructions use physical addresses
    /// regardless of the privilege level at which the hart was interrupted.
    pub(crate) fn set_force_machine_mode_progbuf(&mut self, force: bool) {
        self.state.force_machine_mode_progbuf = force;
    }

    /// Schedules a DM register read, flushes the queue and returns the result.
    pub fn read_dm_register<R: MemoryMappedRegister<u32>>(&mut self) -> Result<R, RiscvError> {
        tracing::debug!(
            "Reading DM register '{}' at {:#010x}",
            R::NAME,
            R::get_mmio_address()
        );

        let register_value = self.read_dm_register_untyped(R::get_mmio_address())?.into();

        tracing::debug!(
            "Read DM register '{}' at {:#010x} = {:x?}",
            R::NAME,
            R::get_mmio_address(),
            register_value
        );

        Ok(register_value)
    }

    /// Schedules a DM register read, flushes the queue and returns the untyped result.
    ///
    /// Use the [`Self::read_dm_register()`] function if possible.
    fn read_dm_register_untyped(&mut self, address: u64) -> Result<u32, RiscvError> {
        let read_idx = self.schedule_read_dm_register_untyped(address)?;
        let register_value = self.dtm.read_deferred_result(read_idx)?.into_u32();

        Ok(register_value)
    }

    /// Schedules a DM register write and flushes the queue.
    pub fn write_dm_register<R: MemoryMappedRegister<u32>>(
        &mut self,
        register: R,
    ) -> Result<(), RiscvError> {
        // write write command to dmi register

        tracing::debug!(
            "Write DM register '{}' at {:#010x} = {:x?}",
            R::NAME,
            R::get_mmio_address(),
            register
        );

        self.write_dm_register_untyped(R::get_mmio_address(), register.into())
    }

    /// Write to a DM register
    ///
    /// Use the [`Self::write_dm_register()`] function if possible.
    fn write_dm_register_untyped(&mut self, address: u64, value: u32) -> Result<(), RiscvError> {
        self.cache_write(address, value);
        self.dtm.write_with_timeout(address, value, RISCV_TIMEOUT)?;

        Ok(())
    }

    fn cache_write(&mut self, address: u64, value: u32) {
        if address == Dmcontrol::ADDRESS_OFFSET {
            self.state.current_dmcontrol = Dmcontrol(value);
        }
    }

    fn schedule_write_progbuf(&mut self, index: usize, value: u32) -> Result<(), RiscvError> {
        match index {
            0 => self.schedule_write_dm_register(Progbuf0(value)),
            1 => self.schedule_write_dm_register(Progbuf1(value)),
            2 => self.schedule_write_dm_register(Progbuf2(value)),
            3 => self.schedule_write_dm_register(Progbuf3(value)),
            4 => self.schedule_write_dm_register(Progbuf4(value)),
            5 => self.schedule_write_dm_register(Progbuf5(value)),
            6 => self.schedule_write_dm_register(Progbuf6(value)),
            7 => self.schedule_write_dm_register(Progbuf7(value)),
            8 => self.schedule_write_dm_register(Progbuf8(value)),
            9 => self.schedule_write_dm_register(Progbuf9(value)),
            10 => self.schedule_write_dm_register(Progbuf10(value)),
            11 => self.schedule_write_dm_register(Progbuf11(value)),
            12 => self.schedule_write_dm_register(Progbuf12(value)),
            13 => self.schedule_write_dm_register(Progbuf13(value)),
            14 => self.schedule_write_dm_register(Progbuf14(value)),
            15 => self.schedule_write_dm_register(Progbuf15(value)),
            e => Err(RiscvError::UnsupportedProgramBufferRegister(e)),
        }
    }

    pub(crate) fn schedule_setup_program_buffer(&mut self, data: &[u32]) -> Result<(), RiscvError> {
        let required_len = if self.state.implicit_ebreak {
            data.len()
        } else {
            data.len() + 1
        };

        if required_len > self.state.progbuf_size as usize {
            return Err(RiscvError::ProgramBufferTooSmall {
                required: required_len,
                actual: self.state.progbuf_size as usize,
            });
        }

        // The length is part of the comparison. A shorter program that is a prefix of the
        // cached one needs a new `ebreak`, or the target executes the remaining words.
        if self.state.progbuf_cache_len == data.len()
            && data == &self.state.progbuf_cache[..data.len()]
        {
            tracing::debug!("Program buffer is up-to-date, skipping write.");
            return Ok(());
        }

        for (index, word) in data.iter().enumerate() {
            self.schedule_write_progbuf(index, *word)?;
        }

        // Add manual ebreak if necessary.
        //
        // This is necessary when we either don't need the full program buffer,
        // or if there is no implicit ebreak after the last program buffer word.
        if !self.state.implicit_ebreak || data.len() < self.state.progbuf_size as usize {
            self.schedule_write_progbuf(data.len(), assembly::EBREAK)?;
        }

        // Update the cache
        self.state.progbuf_cache[..data.len()].copy_from_slice(data);
        self.state.progbuf_cache_len = data.len();

        Ok(())
    }

    /// Perform a single read from a memory location, using system bus access.
    fn perform_memory_read_sysbus<V: RiscvValue32>(
        &mut self,
        address: u64,
    ) -> Result<V, RiscvError> {
        let start = Instant::now();
        loop {
            let mut sbcs = Sbcs(0);

            // Reset the systembus busy error flag.
            sbcs.set_sbbusyerror(true);
            // `sberror` is sticky and blocks all accesses until it is cleared.
            sbcs.set_sberror(0b111);

            sbcs.set_sbaccess(V::WIDTH as u32);

            sbcs.set_sbreadonaddr(true);

            self.schedule_write_dm_register(sbcs)?;
            if self.state.xlen_64 {
                self.schedule_write_dm_register(Sbaddress1((address >> 32) as u32))?;
            }
            self.schedule_write_dm_register(Sbaddress0(address as u32))?;

            let mut results = vec![];
            self.schedule_read_large_dtm_register::<V, Sbdata>(&mut results)?;

            // Check that the read was successful
            let sbcs = self.read_dm_register::<Sbcs>()?;
            if sbcs.sberror() != 0 {
                break Err(RiscvError::SystemBusAccess);
            }
            if !sbcs.sbbusyerror() {
                break V::read_scheduled_result(self, &mut results);
            }
            tracing::debug!("System bus was busy while reading, repeating operation");
            self.wait_for_sysbus_idle(sbcs, start)?;
        }
    }

    /// Perform multiple reads from consecutive memory locations
    /// using system bus access.
    /// Only reads up to a width of 32 bits are currently supported.
    fn perform_memory_read_multiple_sysbus<V: RiscvValue32>(
        &mut self,
        address: u64,
        data: &mut [V],
    ) -> Result<(), RiscvError> {
        if data.is_empty() {
            return Ok(());
        }
        let start = Instant::now();
        loop {
            let mut sbcs = Sbcs(0);

            // Reset the systembus busy error flag.
            sbcs.set_sbbusyerror(true);
            // `sberror` is sticky and blocks all accesses until it is cleared.
            sbcs.set_sberror(0b111);

            sbcs.set_sbaccess(V::WIDTH as u32);

            sbcs.set_sbreadonaddr(true);

            sbcs.set_sbreadondata(true);
            sbcs.set_sbautoincrement(true);

            self.schedule_write_dm_register(sbcs)?;

            if self.state.xlen_64 {
                self.schedule_write_dm_register(Sbaddress1((address >> 32) as u32))?;
            }
            self.schedule_write_dm_register(Sbaddress0(address as u32))?;

            let data_len = data.len();

            let mut read_results =
                self.dtm
                    .schedule_read_repeated(Sbdata0::ADDRESS_OFFSET, data_len - 1, 0)?;

            self.schedule_write_dm_register(Sbcs(0))?;

            // Read last value
            read_results.push(self.schedule_read_dm_register::<Sbdata0>()?);

            let sbcs = self.read_dm_register::<Sbcs>()?;

            // Check that the read was successful
            if sbcs.sberror() != 0 {
                break Err(RiscvError::SystemBusAccess);
            }
            if !sbcs.sbbusyerror() {
                for (out, handle) in data.iter_mut().zip(read_results) {
                    *out =
                        V::from_register_value(self.dtm.read_deferred_result(handle)?.into_u32());
                }
                break Ok(());
            }
            tracing::debug!("System bus was busy while reading, repeating operation");
            self.wait_for_sysbus_idle(sbcs, start)?;
        }
    }

    /// Wait for the abstract command to complete, then report the error of the
    /// command.
    ///
    /// `cmderr` is sticky, so the report covers every command since the last time
    /// that `cmderr` got cleared.
    // TODO: this would be best executed on the probe. RiscvCommunicationInterface should be refactored to allow that.
    fn wait_for_abstract_idle(&mut self, timeout: Duration) -> Result<(), RiscvError> {
        let start = Instant::now();
        loop {
            let status: Abstractcs = self.read_dm_register()?;
            if !status.busy() {
                AbstractCommandErrorKind::parse(status)?;
                return Ok(());
            }
            if start.elapsed() > timeout {
                return Err(RiscvError::Timeout);
            }
        }
    }

    /// Clear the sticky `cmderr` field.
    fn clear_abstract_command_error(&mut self) -> Result<(), RiscvError> {
        let mut clear = Abstractcs(0);
        clear.set_cmderr(0x7);
        self.write_dm_register(clear)
    }

    fn stop_progbuf_autoexec(&mut self) -> Result<(), RiscvError> {
        match self.wait_for_abstract_idle(PROGBUF_TIMEOUT) {
            Ok(()) | Err(RiscvError::AbstractCommand(_)) => {}
            Err(error) => return Err(error),
        }
        self.write_dm_register(Abstractauto(0))?;
        let autoexec: Abstractauto = self.read_dm_register()?;
        if autoexec.0 != 0 {
            return Err(
                DebugProbeError::Other("could not disable Program Buffer autoexec".into()).into(),
            );
        }
        self.clear_abstract_command_error()
    }

    fn verify_progbuf_cursor(&mut self, address: u64, bytes: u64) -> Result<(), RiscvError> {
        let cursor = self.read_register_xlen(registers::S0)?;
        let expected = address.wrapping_add(bytes);
        let expected = if self.state.xlen_64 {
            expected
        } else {
            u64::from(expected as u32)
        };
        if cursor != expected {
            return Err(DebugProbeError::Other(format!(
                "Program Buffer cursor {cursor:#x}, expected {expected:#x}"
            ))
            .into());
        }
        Ok(())
    }

    fn cleanup_progbuf(&mut self, s0: bool, s1: bool) -> Result<(), RiscvError> {
        self.state.invalidate_progbuf_cache();
        self.stop_progbuf_autoexec()
            .map_err(|error| RiscvError::ProgramBufferCleanupFailed(Box::new(error)))?;
        let restore_s0 = self.restore_s0(s0);
        let restore_s1 = self.restore_s1(s1);
        restore_s0
            .and(restore_s1)
            .map_err(|error| RiscvError::ProgramBufferCleanupFailed(Box::new(error)))
    }

    /// Wait until the program that the debug module started has finished.
    ///
    /// A debug module accepts the command that starts the program buffer before the
    /// program has run, and it does not always report `cmderr` for an access that
    /// arrives while the program still runs. Such an access reads the value that a
    /// register held before the program wrote it. Every access that depends on a
    /// program therefore waits for the program buffer.
    fn wait_for_progbuf(&mut self) -> Result<(), RiscvError> {
        self.wait_for_abstract_idle(PROGBUF_TIMEOUT)
    }

    /// Perform memory read from a single location using the program buffer.
    /// Only reads up to a width of 32 bits are currently supported.
    fn perform_memory_read_progbuf<V: RiscvValue32>(
        &mut self,
        address: u64,
    ) -> Result<V, RiscvError> {
        self.halted_access(|core| {
            // assemble
            //  lb s1, 0(s0)

            let s0 = core.save_s0()?;

            let lw_command = assembly::lw(0, 8, V::WIDTH as u8, 8);

            core.schedule_setup_program_buffer(&[lw_command])?;

            let value = core
                .schedule_write_address_to_s0_and_exec(address)
                .and_then(|()| core.wait_for_progbuf())
                .and_then(|()| core.abstract_cmd_register_read(registers::S0));

            // Restore s0 register
            core.restore_s0(s0)?;

            Ok(V::from_register_value(value?))
        })
    }

    /// Prime the autoexec pipeline for a batch memory read.
    ///
    /// The program buffer must already contain:
    ///   `lw/ld s1, 0(s0); addi s0, s0, width`
    ///
    /// After this returns successfully:
    /// - DATA0 contains the value at `address` (data\[0\])
    /// - S1 contains the value at `address + width` (data\[1\])
    /// - S0 = `address + 2 * width`
    /// - `abstractauto` is enabled (DATA0 reads trigger the command)
    ///
    /// Follows OpenOCD's `read_memory_progbuf_inner_startup` pattern.
    fn autoexec_prime_pipeline(&mut self, address: u64) -> Result<(), RiscvError> {
        // Step 1: Write starting address into S0.
        self.write_register_xlen(registers::S0, address)?;

        // Step 2: "Read S1 + postexec" — the command autoexec will repeat.
        // Transfers S1 -> DATA0 (garbage, old value) then executes progbuf:
        //   s1 = M[s0], s0 += width
        let aarsize = if self.state.xlen_64 {
            RiscvBusAccess::A64
        } else {
            RiscvBusAccess::A32
        };
        let mut cmd = AccessRegisterCommand(0);
        cmd.set_cmd_type(0);
        cmd.set_transfer(true);
        cmd.set_write(false);
        cmd.set_aarsize(aarsize);
        cmd.set_postexec(true);
        cmd.set_regno((registers::S1).id.0 as u32);
        self.execute_abstract_command(cmd.0)?;

        // Step 3: Enable autoexec on DATA0 reads.
        let mut abstractauto = Abstractauto(0);
        abstractauto.set_autoexecdata(1);
        self.write_dm_register(abstractauto)?;

        // Step 4: Read DATA0 (discard garbage from old S1).
        // This triggers autoexec: transfer S1->DATA0 = M[addr], then progbuf:
        //   s1 = M[addr+width], s0 = addr+2*width
        let _: Data0 = self.read_dm_register()?;

        // Step 5: Wait for the autoexec-triggered command to complete.
        self.wait_for_abstract_idle(Duration::from_millis(100))?;

        Ok(())
    }

    fn next_progbuf_idle(&self, old: u16) -> u16 {
        let max = self.dtm.max_repeated_idle();
        // Finer steps reduce overshoot of the compact packet's idle limit.
        let step = if max > u16::from(u8::MAX) {
            old / 2
        } else {
            old
        };
        old.saturating_add(step).saturating_add(1).min(max)
    }

    fn checked_progbuf_status(&mut self, handle: Handle<CommandResult>) -> Result<(), RiscvError> {
        let status = Abstractcs(self.dtm.read_deferred_result(handle)?.into_u32());
        if status.busy() {
            return Err(RiscvError::AbstractCommand(AbstractCommandErrorKind::Busy));
        }
        AbstractCommandErrorKind::parse(status)?;
        Ok(())
    }

    fn read_checked_progbuf_batch<V: RiscvValue32>(
        &mut self,
        data: &mut [V],
        words: usize,
        [command_idle, status_idle]: [u16; 2],
    ) -> Result<(), RiscvError> {
        debug_assert!(data.len().is_multiple_of(words));
        let mut requests = Vec::with_capacity(data.len() + data.len() / words);
        for _ in data.chunks_exact(words) {
            for index in 0..words {
                let idle = if index + 1 == words {
                    command_idle
                } else {
                    status_idle
                };
                requests.push((Data0::ADDRESS_OFFSET + index as u64, idle));
            }
            requests.push((Abstractcs::ADDRESS_OFFSET, status_idle));
        }
        let results = if words > 1 {
            self.dtm
                .schedule_checked_progbuf_reads(&requests, status_idle)?
        } else {
            self.dtm.schedule_read_sequence_wide(&requests)?
        };
        if results.len() != requests.len() {
            return Err(
                DebugProbeError::Other("missing Program Buffer read responses".into()).into(),
            );
        }
        self.dtm.execute_no_replay()?;
        let mut results = results.into_iter();
        for group in data.chunks_exact_mut(words) {
            for value in group {
                let result = self.dtm.read_deferred_result(results.next().unwrap())?;
                *value = V::from_register_value(result.into_u32());
            }
            self.checked_progbuf_status(results.next().unwrap())?;
        }
        Ok(())
    }

    fn write_checked_progbuf_batch<V: RiscvValue32>(
        &mut self,
        data: &[V],
        words: usize,
        pacing: [u16; 2],
    ) -> Result<(), RiscvError> {
        let values: Vec<_> = data.iter().map(|value| (*value).into()).collect();
        let statuses = self
            .dtm
            .schedule_checked_progbuf_writes(&values, words, pacing)?;
        if statuses.len() != data.len() / words {
            return Err(
                DebugProbeError::Other("missing Program Buffer write responses".into()).into(),
            );
        }
        self.dtm.execute_no_replay()?;
        for status in statuses {
            self.checked_progbuf_status(status)?;
        }
        Ok(())
    }

    fn read_multiple_autoexec<V: RiscvValue32>(
        &mut self,
        address: u64,
        data: &mut [V],
    ) -> Result<(), RiscvError> {
        let data_len = data.len();

        // Follows OpenOCD's read_memory_progbuf_inner pattern.
        //
        // Prime the pipeline.  After this returns:
        //   DATA0 = data[0], s1 = data[1], s0 = addr + 2*width
        //   abstractauto enabled (DATA0 reads fire the command)
        self.autoexec_prime_pipeline(address)?;

        // Pipeline accounting (N = data_len):
        //   After priming: DATA0 = data[0], s1 = data[1]
        //   Bulk loop: N-2 DATA0 reads yield data[0..N-2]
        //     Each read returns data[i] and triggers autoexec
        //     which advances the pipeline by one position.
        //   Teardown: read DATA0 -> data[N-2], read S1 -> data[N-1]
        let loop_count = data_len.saturating_sub(2);
        let pacing = self.dtm.checked_progbuf_pacing();
        let chunk_size = if pacing.is_some() {
            64
        } else if self.dtm.progbuf_check_each() {
            1
        } else {
            128
        };
        let mut out_idx = 0;

        while out_idx < loop_count {
            let batch_end = core::cmp::min(out_idx + chunk_size, loop_count);
            let batch_len = batch_end - out_idx;
            if let Some(pacing) = pacing {
                self.read_checked_progbuf_batch(&mut data[out_idx..batch_end], 1, pacing)?;
                out_idx = batch_end;
                continue;
            }

            let result_idxs = if self.dtm.supports_abstract_batching() {
                self.dtm.schedule_read_repeated_wide(
                    Data0::ADDRESS_OFFSET,
                    batch_len,
                    self.state.progbuf_read_idle,
                )?
            } else {
                let mut results = Vec::with_capacity(batch_len);
                for _ in 0..batch_len {
                    results.push(self.schedule_read_dm_register::<Data0>()?);
                    self.wait_for_progbuf()?;
                }
                results
            };

            let (reliable, re_prime) = match self.wait_for_abstract_idle(PROGBUF_TIMEOUT) {
                Ok(()) => (batch_end, false),
                Err(RiscvError::AbstractCommand(AbstractCommandErrorKind::Busy)) => {
                    self.clear_abstract_command_error()?;
                    self.write_dm_register(Abstractauto(0))?;

                    let current_addr = self.read_register_xlen(registers::S0)?;
                    let width = V::WIDTH.byte_width() as u64;
                    let progress = current_addr
                        .checked_sub(address)
                        .ok_or(RiscvError::AbstractCommand(AbstractCommandErrorKind::Busy))?
                        / width;
                    let progress = progress as usize;
                    let reliable = progress.saturating_sub(2);

                    tracing::warn!(
                        "Autoexec Busy during chunk [{}, {}). \
                         S0={:#x}, progress={}, reliable={}",
                        out_idx,
                        batch_end,
                        current_addr,
                        progress,
                        reliable,
                    );

                    if reliable < out_idx || reliable > batch_end {
                        return Err(RiscvError::AbstractCommand(AbstractCommandErrorKind::Busy));
                    }
                    let old_delay = self.state.progbuf_read_idle;
                    self.state.progbuf_read_idle = self.next_progbuf_idle(old_delay);
                    if reliable == out_idx && self.state.progbuf_read_idle == old_delay {
                        return Err(RiscvError::AbstractCommand(AbstractCommandErrorKind::Busy));
                    }
                    (reliable, true)
                }
                Err(e) => return Err(e),
            };

            for (i, idx) in result_idxs.into_iter().take(reliable - out_idx).enumerate() {
                let value = self.dtm.read_deferred_result(idx)?.into_u32();
                data[out_idx + i] = V::from_register_value(value);
            }
            if re_prime {
                let new_addr = address + reliable as u64 * V::WIDTH.byte_width() as u64;
                self.autoexec_prime_pipeline(new_addr)?;
            }
            out_idx = reliable;
        }

        // Teardown: disable autoexec, read final two values.
        if self.dtm.progbuf_check_each() {
            self.stop_progbuf_autoexec()?;
        } else {
            self.write_dm_register(Abstractauto(0))?;
        }

        let penult: Data0 = self.read_dm_register()?;
        data[data_len - 2] = V::from_register_value(penult.0);

        let last_val = self.read_register_xlen(registers::S1)? as u32;
        data[data_len - 1] = V::from_register_value(last_val);

        if self.dtm.progbuf_check_each() {
            self.verify_progbuf_cursor(address, data_len as u64 * V::WIDTH.byte_width() as u64)?;
        }
        Ok(())
    }

    fn read_multiple_no_autoexec<V: RiscvValue32>(
        &mut self,
        address: u64,
        data: &mut [V],
    ) -> Result<(), RiscvError> {
        let data_len = data.len();

        self.schedule_write_address_to_s0_and_exec(address)?;
        self.wait_for_progbuf()?;

        let aarsize = if self.state.xlen_64 {
            RiscvBusAccess::A64
        } else {
            RiscvBusAccess::A32
        };
        let mut result_idxs = Vec::with_capacity(data_len - 1);
        for out_idx in 0..data_len - 1 {
            let mut command = AccessRegisterCommand(0);
            command.set_cmd_type(0);
            command.set_transfer(true);
            command.set_write(false);
            command.set_aarsize(aarsize);
            command.set_postexec(true);
            command.set_regno((registers::S1).id.0 as u32);

            self.schedule_write_dm_register(command)?;
            // DATA0 cannot be accessed until the transfer/postexec command
            // has completed; otherwise some DMs latch cmderr=busy.
            self.wait_for_progbuf()?;
            let value_idx = self.schedule_read_dm_register::<Data0>()?;
            result_idxs.push((out_idx, value_idx));
        }

        let last_value = self.read_register_xlen(registers::S1)? as u32;
        data[data_len - 1] = V::from_register_value(last_value);

        for (out_idx, value_idx) in result_idxs {
            let value = self.dtm.read_deferred_result(value_idx)?.into_u32();
            data[out_idx] = V::from_register_value(value);
        }

        Ok(())
    }

    fn perform_memory_read_multiple_progbuf<V: RiscvValue32>(
        &mut self,
        address: u64,
        data: &mut [V],
    ) -> Result<(), RiscvError> {
        if data.is_empty() {
            return Ok(());
        }

        if data.len() == 1 {
            data[0] = self.perform_memory_read_progbuf(address)?;
            return Ok(());
        }

        self.halted_access(|core| {
            let s0 = core.save_s0()?;
            let s1 = core.save_s1()?;

            let read_result = core.read_multiple_progbuf_dispatch(address, data);

            core.cleanup_progbuf(s0, s1)?;

            read_result
        })
    }

    fn read_multiple_progbuf_dispatch<V: RiscvValue32>(
        &mut self,
        mut address: u64,
        data: &mut [V],
    ) -> Result<(), RiscvError> {
        let mut offset = 0;

        if address & 3 == 0
            && (data.len() as u64)
                .checked_mul(4)
                .and_then(|length| address.checked_add(length))
                .is_some_and(|end| end <= u32::MAX as u64)
            && let Some((words, compressed)) = self.progbuf_multiword_layout::<V>(data.len())?
        {
            offset = self.read_multiple_progbuf_multiword(address, data, words, compressed)?;
            if offset == data.len() {
                return Ok(());
            }
            address += (offset * std::mem::size_of::<V>()) as u64;
        }

        self.read_multiple_progbuf_single(address, &mut data[offset..])
    }

    /// Select the largest RV32 data window and the instruction encoding that fits it.
    fn progbuf_multiword_layout<V: RiscvValue32>(
        &mut self,
        count: usize,
    ) -> Result<Option<(usize, bool)>, RiscvError> {
        let checked = self.dtm.checked_progbuf_pacing().is_some();
        // Amortize the data-window setup and trigger verification on bulk transfers.
        let min_words = if checked { 128 } else { 16 };
        if self.state.xlen_64
            || (self.dtm.progbuf_check_each() && !checked)
            || std::mem::size_of::<V>() != 4
            || count < min_words
            || !self.state.dataaccess
            || !self.state.supports_autoexec
            || (!checked && !self.state.memory_access_config.progbuf_multiword())
        {
            return Ok(None);
        }

        let Some(dataaddr) = self.progbuf_data_address() else {
            return Ok(None);
        };
        let max_window = ((2048 - dataaddr) / 4) as usize;
        let max_words = (self.state.data_register_count as usize)
            .min(self.state.datasize as usize)
            .min(4)
            .min(max_window);
        let entries = self.state.progbuf_size as usize
            - usize::from(!self.state.implicit_ebreak && self.state.progbuf_size != 0);
        let full_words = max_words.min(entries.saturating_sub(1) / 2);
        let compact_words = max_words.min(entries.saturating_mul(2).saturating_sub(1) / 3);

        // Read misa only when C can increase the useful words per trigger.
        if checked && compact_words >= 2 && compact_words > full_words {
            let misa = match self.read_csr(Misa::ADDRESS_OFFSET as u16) {
                Ok(misa) => misa,
                Err(RiscvError::AbstractCommand(
                    AbstractCommandErrorKind::NotSupported | AbstractCommandErrorKind::Exception,
                )) => 0,
                Err(error) => return Err(error),
            };
            if HartIsa::from_misa(misa).is_some_and(|isa| isa.has_extension('C'))
                && self.progbuf_data_trigger_supported(compact_words)?
            {
                return Ok(Some((compact_words, true)));
            }
        }

        if full_words < 2 || (checked && !self.progbuf_data_trigger_supported(full_words)?) {
            return Ok(None);
        }
        Ok(Some((full_words, false)))
    }

    fn progbuf_multiword_program(
        dataaddr: u32,
        words: usize,
        compressed: bool,
        read: bool,
    ) -> Vec<u32> {
        let mut halfwords = Vec::with_capacity(4 * words + 2);
        let wide = |bits: u32| [bits as u16, (bits >> 16) as u16];
        for index in 0..words {
            let offset = 4 * index as u32;
            let window = dataaddr + offset;
            // The compact register numbers for s0 and s1 are 0 and 1.
            // In c.lw/c.sw, offsets 0, 4, 8, 12 use instruction bits 6 and 10.
            let compact_offset = (((index & 1) << 6) | ((index >> 1) << 10)) as u16;
            if read {
                if compressed {
                    halfwords.push(0x4004 | compact_offset); // c.lw s1, offset(s0)
                } else {
                    halfwords.extend(wide(assembly::lw(offset as u16, 8, 2, 9)));
                }
                halfwords.extend(wide(assembly::sw(window, 0, 2, 9)));
            } else {
                halfwords.extend(wide(assembly::lw(window as u16, 0, 2, 9)));
                if compressed {
                    halfwords.push(0xc004 | compact_offset); // c.sw s1, offset(s0)
                } else {
                    halfwords.extend(wide(assembly::sw(offset, 8, 2, 9)));
                }
            }
        }
        if compressed {
            halfwords.push(0x0401 | ((words as u16 * 4) << 2)); // c.addi s0, 4*words
            if !halfwords.len().is_multiple_of(2) {
                halfwords.push(0x0001); // c.nop before the normal ebreak
            }
        } else {
            halfwords.extend(wide(assembly::addi(8, 8, (4 * words) as i16)));
        }
        halfwords
            .chunks_exact(2)
            .map(|pair| u32::from(pair[0]) | (u32::from(pair[1]) << 16))
            .collect()
    }

    fn progbuf_data_address(&self) -> Option<u32> {
        let raw = self.state.dataaddr;
        let address = if raw & 0x800 != 0 { raw | !0xfff } else { raw };
        // The generated program uses signed 12-bit load/store immediates.
        if address & 3 != 0 || address > 2047 {
            return None;
        }
        Some(address)
    }

    /// Verify that the hart supports the desired data-register autoexec bit
    /// before the checked path touches any target memory.
    fn progbuf_data_trigger_supported(&mut self, words: usize) -> Result<bool, RiscvError> {
        let autoexec: Abstractauto = self.read_dm_register()?;
        if autoexec.0 != 0 {
            return Err(
                DebugProbeError::Other("Program Buffer autoexec already armed".into()).into(),
            );
        }
        let mut trigger = Abstractauto(0);
        trigger.set_autoexecdata(1 << (words - 1));
        self.write_dm_register(trigger)?;
        let active = self.read_dm_register::<Abstractauto>();
        self.stop_progbuf_autoexec()?;
        Ok(active?.0 == trigger.0)
    }

    /// Execute the Program Buffer once without transferring a register. The
    /// resulting command is what `autoexecdata` re-executes.
    fn execute_progbuf_only(&mut self) -> Result<(), RiscvError> {
        self.execute_abstract_command(self.postexec_command().0)
    }

    /// Read `words` RV32 values per Program Buffer execution through the data
    /// window. Returns how many leading elements were committed; the caller
    /// finishes the tail with the single-word path.
    fn read_multiple_progbuf_multiword<V: RiscvValue32>(
        &mut self,
        address: u64,
        data: &mut [V],
        words: usize,
        compressed: bool,
    ) -> Result<usize, RiscvError> {
        let groups = data.len() / words;
        if groups < 2 {
            return Ok(0);
        }
        let Some(dataaddr) = self.progbuf_data_address() else {
            return Ok(0);
        };

        let program = Self::progbuf_multiword_program(dataaddr, words, compressed, true);
        self.schedule_setup_program_buffer(&program)?;

        // Prime group 0: s0 = address, then run the program once.
        self.write_register_xlen(registers::S0, address)?;
        self.execute_progbuf_only()?;

        let mut autoexec = Abstractauto(0);
        autoexec.set_autoexecdata(1 << (words - 1));
        self.write_dm_register(autoexec)?;

        if self.dtm.supports_abstract_batching() {
            return self.read_multiword_batches(address, data, words, autoexec);
        }

        let mut completed = 0;
        let result = (|| -> Result<(), RiscvError> {
            for group in 0..groups {
                if group + 1 == groups {
                    // Draining the last group must not start another read.
                    self.write_dm_register(Abstractauto(0))?;
                    self.wait_for_abstract_idle(PROGBUF_TIMEOUT)?;
                }

                for index in 0..words {
                    let value = self.read_dm_register_untyped(0x04 + index as u64)?;
                    data[group * words + index] = V::from_register_value(value);
                }
                completed = (group + 1) * words;

                if group + 1 < groups {
                    // The final data read triggered the next execution.
                    self.wait_for_progbuf()?;
                }
            }
            Ok(())
        })();

        let teardown = self.write_dm_register(Abstractauto(0));
        if let Err(error) = result {
            let _ = self.clear_abstract_command_error();
            let _ = teardown;
            return match error {
                RiscvError::AbstractCommand(AbstractCommandErrorKind::Busy) => Ok(completed),
                error => Err(error),
            };
        }
        teardown?;
        Ok(completed)
    }

    fn read_multiword_batches<V: RiscvValue32>(
        &mut self,
        address: u64,
        data: &mut [V],
        words: usize,
        autoexec: Abstractauto,
    ) -> Result<usize, RiscvError> {
        let groups = data.len() / words;
        let pacing = self.dtm.checked_progbuf_pacing();
        let max_groups = if let Some(pacing) = pacing {
            self.dtm.checked_progbuf_batch_groups(words, pacing)
        } else {
            128 / words
        };
        let mut first = 0;
        while first + 1 < groups {
            let count = (groups - first - 1).min(max_groups);
            if let Some(pacing) = pacing {
                self.read_checked_progbuf_batch(
                    &mut data[first * words..(first + count) * words],
                    words,
                    pacing,
                )?;
                first += count;
                continue;
            }
            let mut requests = Vec::with_capacity(count * words);
            for _ in 0..count {
                for reg in 0..words {
                    requests.push((
                        Data0::ADDRESS_OFFSET + reg as u64,
                        if reg + 1 == words {
                            self.state.progbuf_multi_read_idle
                        } else {
                            0
                        },
                    ));
                }
            }
            let results = self.dtm.schedule_read_sequence_wide(&requests)?;
            match self.wait_for_abstract_idle(PROGBUF_TIMEOUT) {
                Ok(()) => {
                    for (index, handle) in results.into_iter().enumerate() {
                        data[first * words + index] = V::from_register_value(
                            self.dtm.read_deferred_result(handle)?.into_u32(),
                        );
                    }
                    first += count;
                }
                Err(RiscvError::AbstractCommand(AbstractCommandErrorKind::Busy)) => {
                    // The data window is undefined after an abstract busy error.
                    // This opt-in path is for RAM, so restart the uncommitted batch.
                    self.write_dm_register(Abstractauto(0))?;
                    self.clear_abstract_command_error()?;
                    let old = self.state.progbuf_multi_read_idle;
                    self.state.progbuf_multi_read_idle = self.next_progbuf_idle(old);
                    if old == self.state.progbuf_multi_read_idle {
                        return Err(RiscvError::AbstractCommand(AbstractCommandErrorKind::Busy));
                    }
                    self.write_register_xlen(registers::S0, address + (first * words * 4) as u64)?;
                    self.execute_progbuf_only()?;
                    self.write_dm_register(autoexec)?;
                }
                Err(error) => return Err(error),
            }
        }
        // Drain the final group without triggering an out-of-range read.
        if pacing.is_some() {
            self.stop_progbuf_autoexec()?;
        } else {
            self.write_dm_register(Abstractauto(0))?;
        }
        for index in 0..words {
            data[first * words + index] = V::from_register_value(
                self.read_dm_register_untyped(Data0::ADDRESS_OFFSET + index as u64)?,
            );
        }
        if pacing.is_some() {
            self.verify_progbuf_cursor(address, (groups * words * 4) as u64)?;
        }
        Ok(groups * words)
    }

    fn read_multiple_progbuf_single<V: RiscvValue32>(
        &mut self,
        address: u64,
        data: &mut [V],
    ) -> Result<(), RiscvError> {
        self.schedule_setup_program_buffer(&[
            assembly::lw(0, 8, V::WIDTH as u8, 9),
            assembly::addi(8, 8, V::WIDTH.byte_width() as i16),
        ])?;

        if data.len() == 1 {
            self.schedule_write_address_to_s0_and_exec(address)?;
            self.wait_for_progbuf()?;
            let value = self.read_register_xlen(registers::S1)? as u32;
            data[0] = V::from_register_value(value);
            return Ok(());
        }

        let use_autoexec = self.state.supports_autoexec && data.len() >= 16;
        if use_autoexec {
            self.read_multiple_autoexec(address, data)
        } else {
            self.read_multiple_no_autoexec(address, data)
        }
    }

    /// [About DXLEN, aamsize, and Argument Width](https://github.com/riscv/riscv-debug-spec/issues/1148)
    fn check_abstract_cmd_memory_support<V: RiscvValue>(
        &self,
        rw: MemoryAbstractCmdSupport,
    ) -> Result<(), RiscvError> {
        let maximum_aamsize = if self.state.xlen_64 {
            RiscvBusAccess::A64
        } else {
            RiscvBusAccess::A32
        };

        if V::WIDTH > maximum_aamsize {
            return Err(RiscvError::AbstractCommand(
                AbstractCommandErrorKind::NotSupported,
            ));
        }

        // Using arg0 and arg1 consumes twice as much Abstract Data.
        if self.state.data_register_count < if self.state.xlen_64 { 4 } else { 2 } {
            return Err(RiscvError::AbstractCommand(
                AbstractCommandErrorKind::NotSupported,
            ));
        }

        if !self
            .state
            .memory_access_config
            .check_abstract_cmd_aamsize_support(V::WIDTH, rw)
        {
            return Err(RiscvError::AbstractCommand(
                AbstractCommandErrorKind::NotSupported,
            ));
        }

        Ok(())
    }

    fn schedule_write_abstract_cmd_arg1(&mut self, arg1: u64) -> Result<(), RiscvError> {
        if self.state.xlen_64 {
            self.schedule_write_dm_register(Data3((arg1 >> 32) as u32))?;
            self.schedule_write_dm_register(Data2(arg1 as u32))?;
        } else {
            if arg1 > u32::MAX as u64 {
                return Err(RiscvError::AbstractArgumentOutOfRange(arg1));
            }

            self.schedule_write_dm_register(Data1(arg1 as u32))?;
        }

        Ok(())
    }

    /// Perform a single read from a memory location, using abstract commands.
    fn perform_memory_read_abstract_cmd<V: RiscvValue>(
        &mut self,
        address: u64,
        aamvirtual: bool,
    ) -> Result<V, RiscvError> {
        self.check_abstract_cmd_memory_support::<V>(MemoryAbstractCmdSupport::READ)?;

        let mut command = AccessMemoryCommand(0);
        command.set_cmd_type(2);
        command.set_aamvirtual(aamvirtual);
        command.set_aamsize(V::WIDTH);

        if self.state.xlen_64 {
            self.schedule_write_abstract_cmd_arg1(address)?;
        } else {
            self.schedule_write_abstract_cmd_arg1((address as u32) as u64)?;
        }

        match self.execute_abstract_command(command.0) {
            Ok(_) => (),
            err @ Err(RiscvError::AbstractCommand(AbstractCommandErrorKind::NotSupported)) => {
                // Remember, that this aamsize is unsupported
                self.state
                    .memory_access_config
                    .set_abstract_cmd_aamsize_unsupported(V::WIDTH, MemoryAbstractCmdSupport::READ);
                err?;
            }
            Err(e) => return Err(e),
        }

        let mut results = vec![];
        self.schedule_read_large_dtm_register::<V, Arg0>(&mut results)?;

        V::read_scheduled_result(self, &mut results)
    }

    /// Perform multiple reads from consecutive memory locations
    /// using abstract commands.
    ///
    /// `aampostincrement` is not currently supported.
    fn perform_memory_read_multiple_abstract_cmd<V: RiscvValue>(
        &mut self,
        address: u64,
        data: &mut [V],
        aamvirtual: bool,
    ) -> Result<(), RiscvError> {
        if data.is_empty() {
            return Ok(());
        }

        self.check_abstract_cmd_memory_support::<V>(MemoryAbstractCmdSupport::READ)?;

        let mut command = AccessMemoryCommand(0);
        command.set_cmd_type(2);
        command.set_aamvirtual(aamvirtual);
        command.set_aamsize(V::WIDTH);

        let mut address = address;
        for out in data {
            if self.state.xlen_64 {
                self.schedule_write_abstract_cmd_arg1(address)?;
            } else {
                self.schedule_write_abstract_cmd_arg1((address as u32) as u64)?;
            }

            match self.execute_abstract_command(command.0) {
                Ok(_) => (),
                err @ Err(RiscvError::AbstractCommand(AbstractCommandErrorKind::NotSupported)) => {
                    // Remember, that this aamsize is unsupported
                    self.state
                        .memory_access_config
                        .set_abstract_cmd_aamsize_unsupported(
                            V::WIDTH,
                            MemoryAbstractCmdSupport::READ,
                        );
                    err?;
                }
                Err(e) => return Err(e),
            }

            let mut results = vec![];
            self.schedule_read_large_dtm_register::<V, Arg0>(&mut results)?;

            *out = V::read_scheduled_result(self, &mut results)?;

            address = address.wrapping_add(V::WIDTH.byte_width() as u64);
        }

        Ok(())
    }

    /// Memory write using system bus
    fn perform_memory_write_sysbus<V: RiscvValue>(
        &mut self,
        address: u64,
        data: &[V],
    ) -> Result<(), RiscvError> {
        if data.is_empty() {
            return Ok(());
        }

        let start = Instant::now();
        let status = self.read_dm_register::<Sbcs>()?;
        self.wait_for_sysbus_idle(status, start)?;

        let mut sbcs = Sbcs(0);
        sbcs.set_sbbusyerror(true);
        sbcs.set_sberror(0b111);
        sbcs.set_sbaccess(V::WIDTH as u32);
        sbcs.set_sbautoincrement(true);
        let packed = self.dtm.supports_sba_write_setup_in_batch();
        self.dtm.schedule_sba_batch_guard()?;
        self.schedule_sba_write_setup(sbcs, address)?;
        let mut setup_scans = if packed {
            3 + usize::from(self.state.xlen_64)
        } else {
            self.dtm.execute()?;
            0
        };

        let width = V::WIDTH.byte_width() as u64;
        let mut written = 0;
        let mut finish = || -> Result<(), RiscvError> {
            loop {
                for value in &data[written..] {
                    self.schedule_write_large_dtm_register::<V, Sbdata>(*value)?;
                }

                let retry = match self.dtm.execute_sba_write_batch(setup_scans) {
                    Ok(true) => false,
                    Ok(false) => {
                        // Setup did not complete and no data write was accepted.
                        // Confirm setup separately before trusting SBADDRESS.
                        let status = self.read_dm_register::<Sbcs>()?;
                        self.wait_for_sysbus_idle(status, start)?;
                        self.schedule_sba_write_setup(sbcs, address)?;
                        self.dtm.execute()?;
                        setup_scans = 0;
                        continue;
                    }
                    Err(RiscvError::DtmOperationInProcess) => true,
                    Err(error) => return Err(error),
                };
                setup_scans = 0;
                let status = self.read_dm_register::<Sbcs>()?;
                let status = self.wait_for_sysbus_idle(status, start)?;
                if status.sberror() != 0 || (!retry && status.sbbusyerror()) {
                    return Err(RiscvError::SystemBusAccess);
                }
                if !retry {
                    return Ok(());
                }

                // A successful SBA write advances SBADDRESS. Resume there
                // after DMI BUSY instead of replaying accepted writes.
                let bits = status.sbasize();
                if !(1..=64).contains(&bits) {
                    return Err(RiscvError::DtmOperationInProcess);
                }
                let mask = u64::MAX >> (64 - bits);
                if data.len() as u64 > mask / width {
                    return Err(RiscvError::DtmOperationInProcess);
                }
                let mut cursor = u64::from(self.read_dm_register::<Sbaddress0>()?.0);
                if bits > 32 {
                    cursor |= u64::from(self.read_dm_register::<Sbaddress1>()?.0) << 32;
                }
                let offset = cursor.wrapping_sub(address) & mask;
                let index = offset / width;
                if offset % width != 0 || !(written as u64..=data.len() as u64).contains(&index) {
                    return Err(RiscvError::DtmOperationInProcess);
                }
                written = index as usize;
                if status.sbbusyerror() {
                    self.write_dm_register(sbcs)?;
                }
                if written == data.len() {
                    return Ok(());
                }
            }
        };
        finish().map_err(|error| RiscvError::SystemBusWriteIncomplete(Box::new(error)))
    }

    fn schedule_sba_write_setup(&mut self, sbcs: Sbcs, address: u64) -> Result<(), RiscvError> {
        self.schedule_write_dm_register(sbcs)?;
        if self.state.xlen_64 {
            self.schedule_write_dm_register(Sbaddress1((address >> 32) as u32))?;
        }
        self.schedule_write_dm_register(Sbaddress0(address as u32))?;
        Ok(())
    }

    /// Wait until `sbbusy` is clear, so that a system bus access can start again.
    /// Returns the last value of `sbcs`.
    ///
    /// Fails if the access that started at `start` takes longer than `RISCV_TIMEOUT`.
    fn wait_for_sysbus_idle(&mut self, mut sbcs: Sbcs, start: Instant) -> Result<Sbcs, RiscvError> {
        loop {
            if start.elapsed() > RISCV_TIMEOUT {
                tracing::warn!("System bus access timed out, sbcs: {:?}", sbcs);
                return Err(RiscvError::Timeout);
            }
            if !sbcs.sbbusy() {
                return Ok(sbcs);
            }
            std::thread::sleep(Duration::from_millis(1));
            sbcs = self.read_dm_register::<Sbcs>()?;
        }
    }

    /// Perform memory write to a single location using the program buffer.
    /// Only writes up to a width of 32 bits are currently supported.
    fn perform_memory_write_progbuf<V: RiscvValue32>(
        &mut self,
        address: u64,
        data: V,
    ) -> Result<(), RiscvError> {
        self.halted_access(|core| {
            tracing::debug!(
                "Memory write using progbuf - {:#010x} = {:#?}",
                address,
                data
            );

            // Backup registers s0 and s1
            let s0 = core.save_s0()?;
            let s1 = core.save_s1()?;

            let sw_command = assembly::sw(0, 8, V::WIDTH as u32, 9);

            core.schedule_setup_program_buffer(&[sw_command])?;

            // Write the target address into S0 with XLEN-correct width.
            core.write_register_xlen(registers::S0, address)?;

            // write data into data 0
            core.schedule_write_dm_register(Data0(data.into()))?;

            // Write s1, then execute program buffer
            let mut command = AccessRegisterCommand(0);
            command.set_cmd_type(0);
            command.set_transfer(true);
            command.set_write(true);

            // registers are 32 bit, so we have size 2 here
            command.set_aarsize(RiscvBusAccess::A32);
            command.set_postexec(true);

            // register s1, ie. 0x1009
            command.set_regno((registers::S1).id.0 as u32);

            core.schedule_write_dm_register(command)?;

            // The restore of s0 and s1 would change the address and the value of a
            // store that still runs.
            let write_result = core.wait_for_progbuf();

            core.restore_s0(s0)?;
            core.restore_s1(s1)?;

            write_result
        })
    }

    /// Memory write using abstract commands.
    ///
    /// `aampostincrement` is not currently supported.
    fn perform_memory_write_abstract_cmd<V: RiscvValue>(
        &mut self,
        address: u64,
        data: &[V],
        aamvirtual: bool,
    ) -> Result<(), RiscvError> {
        if data.is_empty() {
            return Ok(());
        }

        self.check_abstract_cmd_memory_support::<V>(MemoryAbstractCmdSupport::WRITE)?;

        let mut command = AccessMemoryCommand(0);
        command.set_cmd_type(2);
        command.set_aamvirtual(aamvirtual);
        command.set_aamsize(V::WIDTH);

        command.set_write(true);

        let mut address = address;
        for value in data {
            self.schedule_write_large_dtm_register::<V, Arg0>(*value)?;
            if self.state.xlen_64 {
                self.schedule_write_abstract_cmd_arg1(address)?;
            } else {
                self.schedule_write_abstract_cmd_arg1((address as u32) as u64)?;
            }

            match self.execute_abstract_command(command.0) {
                Ok(_) => (),
                err @ Err(RiscvError::AbstractCommand(AbstractCommandErrorKind::NotSupported)) => {
                    // Remember, that this aamsize is unsupported
                    self.state
                        .memory_access_config
                        .set_abstract_cmd_aamsize_unsupported(
                            V::WIDTH,
                            MemoryAbstractCmdSupport::WRITE,
                        );
                    err?;
                }
                Err(e) => return Err(e),
            }

            address = address.wrapping_add(V::WIDTH.byte_width() as u64);
        }

        Ok(())
    }

    /// The abstract command that transfers DATA0 into S1 and then executes the program buffer.
    ///
    /// `abstractauto` repeats the last command, so a write of DATA0 stores one more word.
    fn write_transfer_command() -> AccessRegisterCommand {
        let mut command = AccessRegisterCommand(0);
        command.set_cmd_type(0);
        command.set_transfer(true);
        command.set_write(true);

        // registers are 32 bit, so we have size 2 here
        command.set_aarsize(RiscvBusAccess::A32);
        command.set_postexec(true);

        command.set_regno((registers::S1).id.0 as u32);

        command
    }

    /// Prime the autoexec pipeline for a batch memory write.
    ///
    /// The program buffer must already contain:
    ///   `sw/sd s1, 0(s0); addi s0, s0, width`
    ///
    /// This function writes `first` to `address`. After this returns successfully:
    /// - S0 = `address + width`
    /// - `abstractauto` is enabled, thus a write of DATA0 stores one more word
    fn autoexec_prime_write_pipeline(
        &mut self,
        address: u64,
        first: u32,
    ) -> Result<(), RiscvError> {
        self.write_register_xlen(registers::S0, address)?;

        // Store the first word with an explicit command. `abstractauto` repeats this command.
        // `execute_abstract_command` waits for the command and it tests the result.
        self.schedule_write_dm_register(Data0(first))?;
        self.execute_abstract_command(Self::write_transfer_command().0)?;

        let mut abstractauto = Abstractauto(0);
        abstractauto.set_autoexecdata(1);
        self.write_dm_register(abstractauto)?;

        Ok(())
    }

    /// Write multiple words with one DM transaction for each word.
    fn write_multiple_autoexec<V: RiscvValue32>(
        &mut self,
        address: u64,
        data: &[V],
    ) -> Result<(), RiscvError> {
        let width = V::WIDTH.byte_width() as u64;

        self.autoexec_prime_write_pipeline(address, data[0].into())?;

        // A write of DATA0 that arrives while the debug module is busy makes a `Busy` error
        // and it does not store the word. The status of the command therefore gets a test
        // after each group of words, and the group that lost a word runs again.
        // ProbeX Raw JTAG can reach DATA0 again before autoexec completes.
        // Separate triggers so a late or lost command cannot shift later writes.
        let pacing = self.dtm.checked_progbuf_pacing();
        let chunk_size = if pacing.is_some() {
            64
        } else if self.dtm.progbuf_check_each() {
            1
        } else {
            128
        };
        let mut index = 1;

        while index < data.len() {
            let chunk_end = core::cmp::min(index + chunk_size, data.len());
            if let Some(pacing) = pacing {
                self.write_checked_progbuf_batch(&data[index..chunk_end], 1, pacing)?;
                index = chunk_end;
                continue;
            }

            if self.dtm.supports_abstract_batching() {
                let values: Vec<u32> = data[index..chunk_end]
                    .iter()
                    .map(|value| (*value).into())
                    .collect();
                self.dtm.schedule_write_repeated_wide(
                    Data0::ADDRESS_OFFSET,
                    &values,
                    self.state.progbuf_write_idle,
                )?;
            } else {
                for value in &data[index..chunk_end] {
                    self.schedule_write_dm_register(Data0((*value).into()))?;
                    self.wait_for_progbuf()?;
                }
            }

            match self.wait_for_abstract_idle(PROGBUF_TIMEOUT) {
                Ok(()) => index = chunk_end,
                Err(RiscvError::AbstractCommand(AbstractCommandErrorKind::Busy)) => {
                    self.clear_abstract_command_error()?;
                    self.write_dm_register(Abstractauto(0))?;

                    // S0 shows the number of words that the target stored.
                    let current_addr = self.read_register_xlen(registers::S0)?;
                    let written = (current_addr
                        .checked_sub(address)
                        .ok_or(RiscvError::AbstractCommand(AbstractCommandErrorKind::Busy))?
                        / width) as usize;

                    tracing::warn!(
                        "Autoexec Busy during chunk [{}, {}). S0={:#x}, written={}",
                        index,
                        chunk_end,
                        current_addr,
                        written,
                    );

                    if written < index || written > chunk_end {
                        return Err(RiscvError::AbstractCommand(AbstractCommandErrorKind::Busy));
                    }

                    let old_delay = self.state.progbuf_write_idle;
                    self.state.progbuf_write_idle = self.next_progbuf_idle(old_delay);
                    if written == index && old_delay == self.state.progbuf_write_idle {
                        return Err(RiscvError::AbstractCommand(AbstractCommandErrorKind::Busy));
                    }
                    if written == data.len() {
                        return Ok(());
                    }

                    self.autoexec_prime_write_pipeline(
                        address + written as u64 * width,
                        data[written].into(),
                    )?;
                    index = written + 1;
                }
                Err(e) => return Err(e),
            }
        }

        if self.dtm.progbuf_check_each() {
            self.stop_progbuf_autoexec()?;
        } else {
            self.write_dm_register(Abstractauto(0))?;
        }
        if self.dtm.progbuf_check_each() {
            self.verify_progbuf_cursor(address, data.len() as u64 * width)?;
        }
        Ok(())
    }

    fn write_multiple_no_autoexec<V: RiscvValue32>(
        &mut self,
        data: &[V],
    ) -> Result<(), RiscvError> {
        for value in data {
            // write data into data 0
            self.schedule_write_dm_register(Data0((*value).into()))?;

            // Write s0, then execute program buffer
            self.schedule_write_dm_register(Self::write_transfer_command())?;

            self.wait_for_progbuf()?;
        }

        if let Err(error) = self.wait_for_abstract_idle(PROGBUF_TIMEOUT) {
            tracing::error!(
                "Executing the abstract command for write_multiple_{} failed: {:?}",
                V::WIDTH.byte_width() * 8,
                error,
            );

            return Err(error);
        }

        Ok(())
    }

    /// Perform multiple memory writes to consecutive locations using the program buffer.
    /// Only writes up to a width of 32 bits are currently supported.
    fn perform_memory_write_multiple_progbuf<V: RiscvValue32>(
        &mut self,
        address: u64,
        data: &[V],
    ) -> Result<(), RiscvError> {
        if data.is_empty() {
            return Ok(());
        }

        if data.len() == 1 {
            self.perform_memory_write_progbuf(address, data[0])?;
            return Ok(());
        }

        self.halted_access(|core| {
            let s0 = core.save_s0()?;
            let s1 = core.save_s1()?;

            let write_result = core.write_multiple_progbuf_dispatch(address, data);

            core.cleanup_progbuf(s0, s1)?;

            write_result
        })
    }

    fn write_multiple_progbuf_dispatch<V: RiscvValue32>(
        &mut self,
        mut address: u64,
        data: &[V],
    ) -> Result<(), RiscvError> {
        let mut offset = 0;

        if address & 3 == 0
            && (data.len() as u64)
                .checked_mul(4)
                .and_then(|length| address.checked_add(length))
                .is_some_and(|end| end <= u32::MAX as u64)
            && let Some((words, compressed)) = self.progbuf_multiword_layout::<V>(data.len())?
        {
            offset = self.write_multiple_progbuf_multiword(address, data, words, compressed)?;
            if offset == data.len() {
                return Ok(());
            }
            address += (offset * std::mem::size_of::<V>()) as u64;
        }

        self.write_multiple_progbuf_single(address, &data[offset..])
    }

    /// Write `words` RV32 values per Program Buffer execution through the data
    /// window. Returns how many leading elements were committed.
    fn write_multiple_progbuf_multiword<V: RiscvValue32>(
        &mut self,
        address: u64,
        data: &[V],
        words: usize,
        compressed: bool,
    ) -> Result<usize, RiscvError> {
        let groups = data.len() / words;
        if groups < 2 {
            return Ok(0);
        }
        let Some(dataaddr) = self.progbuf_data_address() else {
            return Ok(0);
        };

        let program = Self::progbuf_multiword_program(dataaddr, words, compressed, false);
        self.schedule_setup_program_buffer(&program)?;

        // Prime group 0: s0 first (clobbers data0), then reload the payload.
        self.write_register_xlen(registers::S0, address)?;
        for (index, value) in data.iter().take(words).enumerate() {
            let value: u32 = (*value).into();
            self.schedule_write_dm_register_untyped(0x04 + index as u64, value)?;
        }
        self.execute_progbuf_only()?;
        self.wait_for_abstract_idle(PROGBUF_TIMEOUT)?;

        let mut autoexec = Abstractauto(0);
        autoexec.set_autoexecdata(1 << (words - 1));
        self.write_dm_register(autoexec)?;

        if self.dtm.supports_abstract_batching() {
            return self.write_multiword_batches(address, data, words, autoexec);
        }

        let mut completed = words;
        let result = (|| -> Result<(), RiscvError> {
            for group in 1..groups {
                for index in 0..words {
                    let value: u32 = data[group * words + index].into();
                    self.schedule_write_dm_register_untyped(0x04 + index as u64, value)?;
                }
                // Writing the last data register triggers the program.
                self.wait_for_progbuf()?;
                completed = (group + 1) * words;
            }
            Ok(())
        })();

        if let Err(error) = result {
            let _ = self.write_dm_register(Abstractauto(0));
            let _ = self.clear_abstract_command_error();
            return match error {
                RiscvError::AbstractCommand(AbstractCommandErrorKind::Busy) => {
                    let current = self.read_register_xlen(registers::S0)?;
                    let done = current.saturating_sub(address) / (4 * words) as u64;
                    Ok((done as usize * words).min(data.len()))
                }
                error => Err(error),
            };
        }

        self.write_dm_register(Abstractauto(0))?;
        Ok(completed)
    }

    fn write_multiword_batches<V: RiscvValue32>(
        &mut self,
        address: u64,
        data: &[V],
        words: usize,
        autoexec: Abstractauto,
    ) -> Result<usize, RiscvError> {
        let groups = data.len() / words;
        let group_bytes = (words * 4) as u64;
        let pacing = self.dtm.checked_progbuf_pacing();
        let max_groups = if let Some(pacing) = pacing {
            self.dtm.checked_progbuf_batch_groups(words, pacing)
        } else {
            128 / words
        };
        let mut first = 1;
        while first < groups {
            let count = (groups - first).min(max_groups);
            if let Some(pacing) = pacing {
                self.write_checked_progbuf_batch(
                    &data[first * words..(first + count) * words],
                    words,
                    pacing,
                )?;
                first += count;
                continue;
            }
            let mut requests = Vec::with_capacity(count * words);
            for group in first..first + count {
                for reg in 0..words {
                    requests.push((
                        Data0::ADDRESS_OFFSET + reg as u64,
                        data[group * words + reg].into(),
                        if reg + 1 == words {
                            self.state.progbuf_multi_write_idle
                        } else {
                            0
                        },
                    ));
                }
            }
            self.dtm.schedule_write_sequence_wide(&requests)?;
            match self.wait_for_abstract_idle(PROGBUF_TIMEOUT) {
                Ok(()) => first += count,
                Err(RiscvError::AbstractCommand(AbstractCommandErrorKind::Busy)) => {
                    self.write_dm_register(Abstractauto(0))?;
                    self.clear_abstract_command_error()?;
                    let cursor = self.read_register_xlen(registers::S0)?;
                    let Some(offset) = cursor.checked_sub(address) else {
                        return Err(RiscvError::AbstractCommand(AbstractCommandErrorKind::Busy));
                    };
                    if !offset.is_multiple_of(group_bytes) {
                        return Err(RiscvError::AbstractCommand(AbstractCommandErrorKind::Busy));
                    }
                    let next = (offset / group_bytes) as usize;
                    if next < first || next > first + count {
                        return Err(RiscvError::AbstractCommand(AbstractCommandErrorKind::Busy));
                    }
                    let old = self.state.progbuf_multi_write_idle;
                    self.state.progbuf_multi_write_idle = self.next_progbuf_idle(old);
                    if next == first && old == self.state.progbuf_multi_write_idle {
                        return Err(RiscvError::AbstractCommand(AbstractCommandErrorKind::Busy));
                    }
                    first = next;
                    if first < groups {
                        self.write_register_xlen(
                            registers::S0,
                            address + first as u64 * group_bytes,
                        )?;
                        for reg in 0..words {
                            self.schedule_write_dm_register_untyped(
                                Data0::ADDRESS_OFFSET + reg as u64,
                                data[first * words + reg].into(),
                            )?;
                        }
                        self.execute_progbuf_only()?;
                        first += 1;
                        if first < groups {
                            self.write_dm_register(autoexec)?;
                        }
                    }
                }
                Err(error) => return Err(error),
            }
        }
        if pacing.is_some() {
            self.stop_progbuf_autoexec()?;
        } else {
            self.write_dm_register(Abstractauto(0))?;
        }
        let cursor = self.read_register_xlen(registers::S0)?;
        if cursor != address + groups as u64 * group_bytes {
            return Err(RiscvError::AbstractCommand(AbstractCommandErrorKind::Busy));
        }
        Ok(groups * words)
    }

    fn write_multiple_progbuf_single<V: RiscvValue32>(
        &mut self,
        address: u64,
        data: &[V],
    ) -> Result<(), RiscvError> {
        self.schedule_setup_program_buffer(&[
            assembly::sw(0, 8, V::WIDTH as u32, 9),
            assembly::addi(8, 8, V::WIDTH.byte_width() as i16),
        ])?;

        let use_autoexec = self.state.supports_autoexec && data.len() >= 16;
        if use_autoexec {
            self.write_multiple_autoexec(address, data)
        } else {
            self.write_register_xlen(registers::S0, address)
                .and_then(|()| self.write_multiple_no_autoexec(data))
        }
    }

    fn postexec_command(&self) -> AccessRegisterCommand {
        let mut cmd = AccessRegisterCommand(0);
        cmd.set_cmd_type(0);
        cmd.set_postexec(true);
        cmd.set_transfer(false);
        cmd.set_aarsize(if self.state.xlen_64 {
            RiscvBusAccess::A64
        } else {
            RiscvBusAccess::A32
        });
        cmd.set_regno(0x1000); // x0
        cmd
    }

    pub(crate) fn execute_abstract_command(&mut self, command: u32) -> Result<(), RiscvError> {
        // ensure that preconditions are fulfilled
        // haltreq      = 0
        // resumereq    = 0
        // ackhavereset = 0

        let mut dmcontrol = self.state.current_dmcontrol;
        dmcontrol.set_dmactive(true);
        dmcontrol.set_haltreq(false);
        dmcontrol.set_resumereq(false);
        dmcontrol.set_ackhavereset(false);
        self.schedule_write_dm_register(dmcontrol)?;

        fn do_execute_abstract_command(
            core: &mut RiscvCommunicationInterface,
            command: Command,
        ) -> Result<(), RiscvError> {
            // Clear any previous command errors.
            let mut abstractcs_clear = Abstractcs(0);
            abstractcs_clear.set_cmderr(0x7);

            core.schedule_write_dm_register(abstractcs_clear)?;
            core.schedule_write_dm_register(command)?;

            let start_time = Instant::now();

            // Poll busy flag in abstractcs.
            let mut abstractcs;
            loop {
                abstractcs = core.read_dm_register::<Abstractcs>()?;

                if !abstractcs.busy() {
                    break;
                }

                if start_time.elapsed() > RISCV_TIMEOUT {
                    return Err(RiscvError::Timeout);
                }
            }

            tracing::debug!("abstracts: {:?}", abstractcs);

            // Check command result for error.
            AbstractCommandErrorKind::parse(abstractcs)?;

            Ok(())
        }

        match do_execute_abstract_command(self, Command(command)) {
            err @ Err(RiscvError::AbstractCommand(AbstractCommandErrorKind::HaltResume)) => {
                // Re-query the hardware; cached `is_halted` may be stale after
                // a self-reboot (e.g. watchdog reset).
                self.state.is_halted = false;
                // A debug module that reports the hart as running while it rejects the
                // command would recurse through `halted_access` without an end, so retry
                // only once.
                if !self.state.retrying_abstract_command && !self.core_halted()? {
                    // This command requires the core to be halted.
                    // We can do that, so let's try again.
                    self.state.retrying_abstract_command = true;
                    let result = self
                        .halted_access(|core| do_execute_abstract_command(core, Command(command)));
                    self.state.retrying_abstract_command = false;

                    result
                } else {
                    // This command requires the core to be resumed. This is a bit more drastic than
                    // what we want to do here, so we bubble up the error.
                    err
                }
            }
            other => other,
        }
    }

    /// Check if a register can be accessed via abstract commands at the given access width
    fn check_abstract_cmd_register_support(
        &self,
        regno: RegisterId,
        width: RiscvBusAccess,
        rw: CoreRegisterAbstractCmdSupport,
    ) -> bool {
        if let Some(status) = self.state.abstract_cmd_register_info.get(&(regno, width)) {
            status.supports(rw)
        } else {
            // If not cached yet, assume the register is accessible
            true
        }
    }

    /// Remember, that the given register can not be accessed via abstract commands
    /// at the given access width.
    ///
    /// A debug module may implement one `aarsize` but not another for the same register,
    /// so a rejected access must not disable the widths that were not tried.
    fn set_abstract_cmd_register_unsupported(
        &mut self,
        regno: RegisterId,
        width: RiscvBusAccess,
        rw: CoreRegisterAbstractCmdSupport,
    ) {
        let entry = self
            .state
            .abstract_cmd_register_info
            .entry((regno, width))
            .or_insert(CoreRegisterAbstractCmdSupport::BOTH);

        entry.unset(rw);
    }

    // Read a core register using an abstract command
    pub(crate) fn abstract_cmd_register_read(
        &mut self,
        regno: impl Into<RegisterId>,
    ) -> Result<u32, RiscvError> {
        let regno = regno.into();

        // Check if the register was already tried via abstract cmd
        if !self.check_abstract_cmd_register_support(
            regno,
            RiscvBusAccess::A32,
            CoreRegisterAbstractCmdSupport::READ,
        ) {
            return Err(RiscvError::AbstractCommand(
                AbstractCommandErrorKind::NotSupported,
            ));
        }

        // read from data0
        let mut command = AccessRegisterCommand(0);
        command.set_cmd_type(0);
        command.set_transfer(true);
        command.set_aarsize(RiscvBusAccess::A32);

        command.set_regno(regno.0 as u32);

        match self.execute_abstract_command(command.0) {
            Ok(_) => (),
            err @ Err(RiscvError::AbstractCommand(AbstractCommandErrorKind::NotSupported)) => {
                // Remember, that this register is unsupported
                self.set_abstract_cmd_register_unsupported(
                    regno,
                    RiscvBusAccess::A32,
                    CoreRegisterAbstractCmdSupport::READ,
                );
                err?;
            }
            Err(e) => return Err(e),
        }

        let register_value: Data0 = self.read_dm_register()?;

        Ok(register_value.into())
    }

    pub(crate) fn abstract_cmd_register_write<V: RiscvValue>(
        &mut self,
        regno: impl Into<RegisterId>,
        value: V,
    ) -> Result<(), RiscvError> {
        let regno = regno.into();

        // Check if the register was already tried via abstract cmd
        if !self.check_abstract_cmd_register_support(
            regno,
            V::WIDTH,
            CoreRegisterAbstractCmdSupport::WRITE,
        ) {
            return Err(RiscvError::AbstractCommand(
                AbstractCommandErrorKind::NotSupported,
            ));
        }

        // write to data0
        let mut command = AccessRegisterCommand(0);
        command.set_cmd_type(0);
        command.set_transfer(true);
        command.set_write(true);
        command.set_aarsize(V::WIDTH);

        command.set_regno(regno.0 as u32);

        self.schedule_write_large_dtm_register::<V, Arg0>(value)?;

        match self.execute_abstract_command(command.0) {
            Ok(_) => Ok(()),
            err @ Err(RiscvError::AbstractCommand(AbstractCommandErrorKind::NotSupported)) => {
                // Remember, that this register is unsupported
                self.set_abstract_cmd_register_unsupported(
                    regno,
                    V::WIDTH,
                    CoreRegisterAbstractCmdSupport::WRITE,
                );
                err
            }
            Err(e) => Err(e),
        }
    }

    /// Read a CSR value via the program buffer (fallback when abstract commands are unsupported).
    ///
    /// Executes `csrr s0, addr` in the program buffer, then reads back S0. Width is selected
    /// automatically based on the XLEN mode of the interface.
    pub fn read_csr_progbuf(&mut self, address: u16) -> Result<u64, RiscvError> {
        self.halted_access(|core| {
            // Validate that the CSR address is valid
            if address > RISCV_MAX_CSR_ADDR {
                return Err(RiscvError::UnsupportedCsrAddress(address));
            }
            // Read CSR value into register 8 (s0)
            let csrr_cmd = assembly::csrr(8, address);
            core.schedule_setup_program_buffer(&[csrr_cmd])?;
            let postexec_cmd = core.postexec_command();
            core.run_with_s0_saved(|c| {
                c.execute_abstract_command(postexec_cmd.0)?;
                c.read_register_xlen(registers::S0)
            })
        })
    }

    /// Read a CSR via the program buffer, forcing 64-bit abstract-command width.
    ///
    /// Unlike [`Self::read_csr_progbuf`], which uses the XLEN mode that has already been
    /// detected, this method temporarily sets `xlen_64 = true` so that S0 is saved and
    /// read back with 64-bit abstract commands.  This is necessary when reading CSRs
    /// (such as MISA) before XLEN has been determined, e.g. in a vendor `on_connect`
    /// sequence.
    ///
    /// On RV32 targets the underlying 64-bit abstract command will fail with
    /// [`AbstractCommandErrorKind::NotSupported`], which is propagated as an error so that
    /// callers can handle RV32/RV64 detection gracefully.
    pub(crate) fn read_csr_progbuf_64(&mut self, address: u16) -> Result<u64, RiscvError> {
        let saved_xlen = self.state.xlen_64;
        self.state.xlen_64 = true;
        let result = self.read_csr_progbuf(address);
        self.state.xlen_64 = saved_xlen;
        result
    }

    /// Write a CSR value via the program buffer (fallback when abstract commands are unsupported).
    ///
    /// Writes `value` into S0 then executes `csrw addr, s0` in the program buffer. Width is
    /// selected automatically based on the XLEN mode of the interface.
    pub fn write_csr_progbuf(&mut self, address: u16, value: u64) -> Result<(), RiscvError> {
        self.halted_access(|core| {
            if address > RISCV_MAX_CSR_ADDR {
                return Err(RiscvError::UnsupportedCsrAddress(address));
            }
            let csrw_cmd = assembly::csrw(address, 8);
            core.schedule_setup_program_buffer(&[csrw_cmd])?;
            let postexec_cmd = core.postexec_command();
            core.run_with_s0_saved(|c| {
                c.write_register_xlen(registers::S0, value)?;
                c.execute_abstract_command(postexec_cmd.0)
            })
        })
    }

    /// Runs a cache maintenance operation of the target, if it has one.
    fn sync_caches(
        &mut self,
        range: Range<u64>,
        operation: impl FnOnce(&Arc<dyn CacheSync>, &mut Self, Range<u64>) -> Result<(), crate::Error>,
    ) -> Result<(), crate::Error> {
        if self.state.syncing_caches {
            return Ok(());
        }
        let Some(cache_sync) = self.state.memory_access_config.cache_sync.clone() else {
            return Ok(());
        };

        self.state.syncing_caches = true;
        let result = operation(&cache_sync, self, range);
        self.state.syncing_caches = false;

        result
    }

    fn writeback_caches(&mut self, range: Range<u64>) -> Result<(), crate::Error> {
        self.sync_caches(range, |cache_sync, interface, range| {
            cache_sync.writeback(interface, range)
        })
    }

    fn invalidate_caches(&mut self, range: Range<u64>) -> Result<(), crate::Error> {
        self.sync_caches(range, |cache_sync, interface, range| {
            cache_sync.invalidate(interface, range)
        })
    }

    /// Probe-side bulk read, if the DTM advertises one for this access engine.
    fn try_read_multiple_block<V: RiscvValue32>(
        &mut self,
        address: u64,
        data: &mut [V],
        progbuf: bool,
    ) -> Option<Result<(), RiscvError>> {
        if !self.can_offload_memory(address, data.len(), std::mem::size_of::<V>(), progbuf) {
            return None;
        }
        let element_size = std::mem::size_of::<V>();
        let mut bytes = vec![0u8; std::mem::size_of_val(data)];
        let result = if progbuf {
            self.dtm.read_memory_progbuf(
                self.state.last_selected_hart,
                element_size as u8,
                address,
                &mut bytes,
            )?
        } else {
            self.dtm
                .read_memory_sba(element_size as u8, address, &mut bytes)?
        };
        let result = if progbuf {
            self.finish_progbuf_offload(result)
        } else {
            result
        };
        if let Err(error) = result {
            return Some(Err(error));
        }

        for (value, chunk) in data.iter_mut().zip(bytes.chunks_exact(element_size)) {
            let mut raw = 0u32;
            for (index, byte) in chunk.iter().enumerate() {
                raw |= (*byte as u32) << (8 * index);
            }
            *value = V::from_register_value(raw);
        }

        Some(Ok(()))
    }

    /// Probe-side bulk write, if the DTM advertises one for this access engine.
    fn try_write_multiple_block<V: RiscvValue32>(
        &mut self,
        address: u64,
        data: &[V],
        progbuf: bool,
    ) -> Option<Result<(), RiscvError>> {
        if !self.can_offload_memory(address, data.len(), std::mem::size_of::<V>(), progbuf) {
            return None;
        }
        let element_size = std::mem::size_of::<V>();
        let mut bytes = Vec::with_capacity(std::mem::size_of_val(data));
        for value in data {
            let raw: u32 = (*value).into();
            bytes.extend_from_slice(&raw.to_le_bytes()[..element_size]);
        }

        let result = if progbuf {
            self.dtm.write_memory_progbuf(
                self.state.last_selected_hart,
                element_size as u8,
                address,
                &bytes,
            )?
        } else {
            self.dtm
                .write_memory_sba(element_size as u8, address, &bytes)?
        };
        Some(if progbuf {
            self.finish_progbuf_offload(result)
        } else {
            result
        })
    }

    fn can_offload_memory(&self, address: u64, count: usize, size: usize, progbuf: bool) -> bool {
        let Some(length) = count.checked_mul(size) else {
            return false;
        };
        let Some(end) = address.checked_add(length.saturating_sub(1) as u64) else {
            return false;
        };
        count != 0
            && (count > 1 || size == std::mem::size_of::<u32>())
            && self.dtm.supports_memory_access(progbuf)
            && address.is_multiple_of(size as u64)
            && (self.state.xlen_64 || end <= u32::MAX as u64)
            && (!progbuf
                || (self.state.is_halted
                    && !self.state.current_dmcontrol.hasel()
                    && self.state.current_dmcontrol.hartsel() == self.state.last_selected_hart
                    && !self.state.force_machine_mode_progbuf
                    && !self.state.syncing_caches
                    && self.state.s0.stack.is_empty()
                    && self.state.s1.stack.is_empty()
                    && self.state.data_register_count >= 2
                    && self.state.progbuf_size >= 2))
    }

    fn finish_progbuf_offload(&mut self, result: Result<(), RiscvError>) -> Result<(), RiscvError> {
        // Firmware owns the buffer and may have changed DMCONTROL even on failure.
        self.state.invalidate_progbuf_cache();
        if result.is_err() {
            self.stop_progbuf_autoexec()
                .map_err(|error| RiscvError::ProgramBufferCleanupFailed(Box::new(error)))?;
        }
        let control: Dmcontrol = self.read_dm_register()?;
        self.state.current_dmcontrol = control;
        if self.state.last_selected_hart != control.hartsel() {
            self.state.last_selected_hart = control.hartsel();
            self.state.is_halted = false;
        }
        result
    }

    fn checked_memory_range(
        &self,
        address: u64,
        count: usize,
        width: usize,
    ) -> Result<Range<u64>, crate::Error> {
        let length = (count as u64)
            .checked_mul(width as u64)
            .ok_or_else(|| crate::Error::Other("memory transfer length overflows".into()))?;
        let end = address
            .checked_add(length)
            .ok_or_else(|| crate::Error::Other("memory transfer address overflows".into()))?;
        if !self.state.xlen_64 {
            valid_32bit_address(address)?;
            if length != 0 {
                valid_32bit_address(end - 1)?;
            }
        }
        Ok(address..end)
    }

    fn read_word<V: RiscvValue32>(&mut self, address: u64) -> Result<V, crate::Error> {
        if !self.state.xlen_64 {
            valid_32bit_address(address)?;
        }
        let method = self.state.memory_access_method(V::WIDTH, address);
        if method == MemoryAccessMethod::SystemBus {
            self.writeback_caches(address..address + V::WIDTH.byte_width() as u64)?;
        }

        let mut word = V::from_register_value(0);
        if method != MemoryAccessMethod::AbstractCommand
            && let Some(result) = self.try_read_multiple_block(
                address,
                std::slice::from_mut(&mut word),
                method == MemoryAccessMethod::ProgramBuffer,
            )
        {
            result?;
            return Ok(word);
        }

        Ok(match method {
            MemoryAccessMethod::ProgramBuffer => self.perform_memory_read_progbuf(address)?,
            MemoryAccessMethod::SystemBus => self.perform_memory_read_sysbus(address)?,
            MemoryAccessMethod::AbstractCommand => {
                self.perform_memory_read_abstract_cmd(address, false)?
            }
        })
    }

    fn read_multiple<V: RiscvValue32>(
        &mut self,
        address: u64,
        data: &mut [V],
    ) -> Result<(), crate::Error> {
        let address_range =
            self.checked_memory_range(address, data.len(), V::WIDTH.byte_width())?;
        let access_method = self
            .state
            .memory_range_access_method(V::WIDTH, address_range.clone());
        tracing::debug!(
            "read_multiple({:?}) from {:#08x} using {:?}",
            V::WIDTH,
            address,
            access_method
        );

        match access_method {
            MemoryAccessMethod::ProgramBuffer => {
                if let Some(result) = self.try_read_multiple_block(address, data, true) {
                    result?;
                } else {
                    self.perform_memory_read_multiple_progbuf(address, data)?;
                }
            }
            MemoryAccessMethod::SystemBus => {
                self.writeback_caches(address_range)?;

                if let Some(result) = self.try_read_multiple_block(address, data, false) {
                    result?;
                } else {
                    self.perform_memory_read_multiple_sysbus(address, data)?;
                }
            }
            MemoryAccessMethod::AbstractCommand => {
                self.perform_memory_read_multiple_abstract_cmd(address, data, false)?;
            }
        };

        Ok(())
    }

    fn write_word<V: RiscvValue32>(&mut self, address: u64, data: V) -> Result<(), crate::Error> {
        if !self.state.xlen_64 {
            valid_32bit_address(address)?;
        }
        let word = std::slice::from_ref(&data);
        match self.state.memory_access_method(V::WIDTH, address) {
            MemoryAccessMethod::ProgramBuffer => {
                if let Some(result) = self.try_write_multiple_block(address, word, true) {
                    result?;
                } else {
                    self.perform_memory_write_progbuf(address, data)?;
                }
            }
            MemoryAccessMethod::SystemBus => {
                let range = address..address + V::WIDTH.byte_width() as u64;

                self.writeback_caches(range.clone())?;
                if let Some(result) = self.try_write_multiple_block(address, word, false) {
                    result?;
                } else {
                    self.perform_memory_write_sysbus(address, word)?;
                }
                self.invalidate_caches(range)?;
            }
            MemoryAccessMethod::AbstractCommand => {
                self.perform_memory_write_abstract_cmd(address, word, false)?
            }
        };

        Ok(())
    }

    fn write_multiple<V: RiscvValue32>(
        &mut self,
        address: u64,
        data: &[V],
    ) -> Result<(), crate::Error> {
        let address_range =
            self.checked_memory_range(address, data.len(), V::WIDTH.byte_width())?;
        let access_method = self
            .state
            .memory_range_access_method(V::WIDTH, address_range.clone());
        match access_method {
            MemoryAccessMethod::SystemBus => {
                self.writeback_caches(address_range.clone())?;

                if let Some(result) = self.try_write_multiple_block(address, data, false) {
                    result?;
                } else {
                    self.perform_memory_write_sysbus(address, data)?;
                }

                self.invalidate_caches(address_range)?;
            }
            MemoryAccessMethod::ProgramBuffer => {
                if let Some(result) = self.try_write_multiple_block(address, data, true) {
                    result?;
                } else {
                    self.perform_memory_write_multiple_progbuf(address, data)?;
                }
            }
            MemoryAccessMethod::AbstractCommand => {
                self.perform_memory_write_abstract_cmd(address, data, false)?
            }
        }

        Ok(())
    }

    pub(crate) fn schedule_write_dm_register<R: MemoryMappedRegister<u32>>(
        &mut self,
        register: R,
    ) -> Result<(), RiscvError> {
        // write write command to dmi register

        tracing::debug!(
            "Write DM register '{}' at {:#010x} = {:x?}",
            R::NAME,
            R::get_mmio_address(),
            register
        );

        self.schedule_write_dm_register_untyped(R::get_mmio_address(), register.into())?;
        Ok(())
    }

    /// Write to a DM register
    ///
    /// Use the [`Self::schedule_write_dm_register()`] function if possible.
    fn schedule_write_dm_register_untyped(
        &mut self,
        address: u64,
        value: u32,
    ) -> Result<Option<Handle<CommandResult>>, RiscvError> {
        self.cache_write(address, value);
        self.dtm.schedule_write(address, value)
    }

    pub(super) fn schedule_read_dm_register<R: MemoryMappedRegister<u32>>(
        &mut self,
    ) -> Result<Handle<CommandResult>, RiscvError> {
        tracing::debug!(
            "Reading DM register '{}' at {:#010x}",
            R::NAME,
            R::get_mmio_address()
        );

        self.schedule_read_dm_register_untyped(R::get_mmio_address())
    }

    /// Read from a DM register
    ///
    /// Use the [`Self::schedule_read_dm_register()`] function if possible.
    fn schedule_read_dm_register_untyped(
        &mut self,
        address: u64,
    ) -> Result<Handle<CommandResult>, RiscvError> {
        // Prepare the read by sending a read request with the register address
        self.dtm.schedule_read(address)
    }

    fn schedule_read_large_dtm_register<V, R>(
        &mut self,
        results: &mut Vec<Handle<CommandResult>>,
    ) -> Result<(), RiscvError>
    where
        V: RiscvValue,
        R: LargeRegister,
    {
        V::schedule_read_from_register::<R>(self, results)
    }

    fn schedule_write_large_dtm_register<V, R>(
        &mut self,
        value: V,
    ) -> Result<Option<Handle<CommandResult>>, RiscvError>
    where
        V: RiscvValue,
        R: LargeRegister,
    {
        V::schedule_write_to_register::<R>(self, value)
    }

    /// Check if the connected device supports halt after reset.
    ///
    /// Returns a cached value if available, otherwise queries the
    /// `hasresethaltreq` bit in the `dmstatus` register.
    pub(crate) fn supports_reset_halt_req(&mut self) -> Result<bool, RiscvError> {
        if let Some(has_reset_halt_req) = self.state.hasresethaltreq {
            Ok(has_reset_halt_req)
        } else {
            let dmstatus: Dmstatus = self.read_dm_register()?;

            self.state.hasresethaltreq = Some(dmstatus.hasresethaltreq());

            Ok(dmstatus.hasresethaltreq())
        }
    }

    /// Resume the core.
    pub fn resume_core(&mut self) -> Result<(), RiscvError> {
        self.state.is_halted = false; // `false` will re-query the DM, so it's safe to write

        // set resume request.
        let mut dmcontrol = self.state.current_dmcontrol;
        dmcontrol.set_dmactive(true);
        dmcontrol.set_resumereq(true);
        self.schedule_write_dm_register(dmcontrol)?;

        // check if request has been acknowledge.
        let status_idx = self.schedule_read_dm_register::<Dmstatus>()?;

        // clear resume request.
        dmcontrol.set_resumereq(false);
        self.write_dm_register(dmcontrol)?;

        let status = Dmstatus(self.dtm.read_deferred_result(status_idx)?.into_u32());
        if status.allresumeack() || status.allrunning() {
            return Ok(());
        }
        self.wait_for_resume_ack(Duration::from_millis(50))
    }

    /// Some cores (WCH Qingke) update dmstatus only after a brief delay; poll
    /// for the ack bit or for the hart actually running.
    fn wait_for_resume_ack(&mut self, timeout: Duration) -> Result<(), RiscvError> {
        let start = Instant::now();
        loop {
            let dmstatus: Dmstatus = self.read_dm_register()?;
            if dmstatus.allresumeack() || dmstatus.allrunning() {
                return Ok(());
            }
            if start.elapsed() >= timeout {
                return Err(RiscvError::RequestNotAcknowledged);
            }
            std::thread::sleep(Duration::from_millis(1));
        }
    }

    /// Perform a reset of all harts on the target and halt them at the first instruction.
    pub fn reset_hart_and_halt(&mut self, timeout: Duration) -> Result<(), RiscvError> {
        tracing::debug!("Resetting core, setting hartreset bit");

        let mut dmcontrol = self.state.current_dmcontrol;
        dmcontrol.set_dmactive(true);
        dmcontrol.set_hartreset(true);
        dmcontrol.set_haltreq(true);

        self.write_dm_register(dmcontrol)?;

        // Read back register to verify reset is supported
        let readback: Dmcontrol = self.read_dm_register()?;

        if readback.hartreset() {
            tracing::debug!("Clearing hartreset bit");
            // Reset is performed by setting the bit high, and then low again
            dmcontrol = readback;
            dmcontrol.set_dmactive(true);
            dmcontrol.set_haltreq(true);
            dmcontrol.set_hartreset(false);

            self.write_dm_register(dmcontrol)?;
        } else {
            // Hartreset is not supported, whole core needs to be reset
            //
            // TODO: Cache this
            tracing::debug!("Hartreset bit not supported, using ndmreset");
            dmcontrol.set_hartreset(false);
            dmcontrol.set_ndmreset(true);
            dmcontrol.set_haltreq(true);

            self.write_dm_register(dmcontrol)?;

            // Some reset controllers sample ndmreset asynchronously; a short DMI
            // transaction alone may not hold it long enough to be observed.
            std::thread::sleep(Duration::from_millis(1));

            tracing::debug!("Clearing ndmreset bit");
            dmcontrol.set_ndmreset(false);
            dmcontrol.set_haltreq(true);

            self.write_dm_register(dmcontrol)?;
        }

        let start = Instant::now();

        loop {
            // check that cores have reset
            let readback: Dmstatus = self.read_dm_register()?;

            // Spec 1.0: poll ndmresetpending until the system finishes resetting.
            if self.state.debug_version == DebugModuleVersion::Version1_0
                && readback.ndmresetpending()
            {
                if start.elapsed() > timeout {
                    return Err(RiscvError::RequestNotAcknowledged);
                }
                std::thread::sleep(Duration::from_millis(1));
                continue;
            }

            if readback.allhavereset() && readback.allhalted() {
                break;
            }

            if start.elapsed() > timeout {
                return Err(RiscvError::RequestNotAcknowledged);
            }

            // Request the halt again. `dmcontrol` must no longer assert a reset here, or the
            // hart returns to reset on every iteration and never reports itself as halted.
            self.write_dm_register(dmcontrol)?;
            std::thread::sleep(Duration::from_millis(1));
        }

        // clear the reset request
        dmcontrol.set_haltreq(false);
        dmcontrol.set_ackhavereset(true);
        dmcontrol.set_hartreset(false);
        dmcontrol.set_ndmreset(false);

        self.write_dm_register(dmcontrol)?;

        // Reenable halt on breakpoint because this gets disabled if we reset the core
        self.debug_on_sw_breakpoint(true)?;

        Ok(())
    }

    fn debug_on_sw_breakpoint(&mut self, enabled: bool) -> Result<(), RiscvError> {
        let raw = self.read_csr(0x7b0)?;
        let mut dcsr = Dcsr(raw as u32);
        tracing::debug!(
            "debug_on_sw_breakpoint({}): DCSR before = {:#010x}",
            enabled,
            raw
        );

        dcsr.set_ebreakm(enabled);
        dcsr.set_ebreaks(enabled);
        dcsr.set_ebreaku(enabled);

        tracing::debug!(
            "debug_on_sw_breakpoint({}): DCSR to write = {:#010x}",
            enabled,
            dcsr.0
        );

        self.write_csr(0x7b0, u64::from(dcsr.0))?;
        let hart = self.state.last_selected_hart;
        if enabled {
            self.state.sw_breakpoint_debug_enabled.insert(hart);
        } else {
            self.state.sw_breakpoint_debug_enabled.remove(&hart);
        }
        Ok(())
    }

    /// Enable halt-on-`ebreak` for the selected hart if it is not enabled yet.
    ///
    /// `dcsr` is per-hart. A shared flag would skip this on a second hart after
    /// the first hart was configured. A running hart is halted, configured, and
    /// resumed. A hart that is already halted is left halted.
    pub(crate) fn ensure_debug_on_sw_breakpoint(&mut self) -> Result<(), RiscvError> {
        if self
            .state
            .sw_breakpoint_debug_enabled
            .contains(&self.state.last_selected_hart)
        {
            return Ok(());
        }

        self.state.is_halted = false;
        let was_running = self.halt_with_previous(Duration::from_millis(100))?;
        self.debug_on_sw_breakpoint(true)?;
        if was_running {
            self.resume_core()?;
        }

        Ok(())
    }

    /// Returns a mutable reference to the memory access configuration.
    pub fn memory_access_config(&mut self) -> &mut MemoryAccessConfig {
        &mut self.state.memory_access_config
    }

    /// Clear the abstractauto register to disable any auto-execution,
    /// clear cmderr, and invalidate the progbuf cache.
    ///
    /// This should be called during session setup to prevent stale autoexec
    /// state from a previous crashed session from interfering.
    pub fn clear_abstractauto(&mut self) {
        if let Err(e) = self.write_dm_register(Abstractauto(0)) {
            tracing::debug!("Failed to clear abstractauto: {:?}", e);
        }
        // Clear any cmderr that may have been caused by stale autoexec.
        let mut abstractcs_clear = Abstractcs(0);
        abstractcs_clear.set_cmderr(0x7);
        if let Err(e) = self.write_dm_register(abstractcs_clear) {
            tracing::debug!("Failed to clear abstractcs cmderr: {:?}", e);
        }
        // Invalidate the progbuf cache so the next operation fully rewrites it.
        self.state.invalidate_progbuf_cache();
    }
}

pub(crate) trait LargeRegister {
    const R0_ADDRESS: u8;
    const R1_ADDRESS: u8;
    const R2_ADDRESS: u8;
    const R3_ADDRESS: u8;
}

struct Sbdata {}

impl LargeRegister for Sbdata {
    const R0_ADDRESS: u8 = Sbdata0::ADDRESS_OFFSET as u8;
    const R1_ADDRESS: u8 = Sbdata1::ADDRESS_OFFSET as u8;
    const R2_ADDRESS: u8 = Sbdata2::ADDRESS_OFFSET as u8;
    const R3_ADDRESS: u8 = Sbdata3::ADDRESS_OFFSET as u8;
}

struct Arg0 {}

impl LargeRegister for Arg0 {
    const R0_ADDRESS: u8 = Data0::ADDRESS_OFFSET as u8;
    const R1_ADDRESS: u8 = Data1::ADDRESS_OFFSET as u8;
    const R2_ADDRESS: u8 = Data2::ADDRESS_OFFSET as u8;
    const R3_ADDRESS: u8 = Data3::ADDRESS_OFFSET as u8;
}

/// Helper trait, limited to RiscvValue no larger than 32 bits
pub(crate) trait RiscvValue32: RiscvValue + Into<u32> {
    fn from_register_value(value: u32) -> Self;
}

impl RiscvValue32 for u8 {
    fn from_register_value(value: u32) -> Self {
        value as u8
    }
}
impl RiscvValue32 for u16 {
    fn from_register_value(value: u32) -> Self {
        value as u16
    }
}
impl RiscvValue32 for u32 {
    fn from_register_value(value: u32) -> Self {
        value
    }
}

/// Marker trait for different values which
/// can be read / written using the debug module.
pub(crate) trait RiscvValue: std::fmt::Debug + Copy + Sized {
    const WIDTH: RiscvBusAccess;

    fn schedule_read_from_register<R>(
        interface: &mut RiscvCommunicationInterface,
        results: &mut Vec<Handle<CommandResult>>,
    ) -> Result<(), RiscvError>
    where
        R: LargeRegister;

    fn read_scheduled_result(
        interface: &mut RiscvCommunicationInterface,
        results: &mut Vec<Handle<CommandResult>>,
    ) -> Result<Self, RiscvError>;

    fn schedule_write_to_register<R>(
        interface: &mut RiscvCommunicationInterface,
        value: Self,
    ) -> Result<Option<Handle<CommandResult>>, RiscvError>
    where
        R: LargeRegister;
}

impl RiscvValue for u8 {
    const WIDTH: RiscvBusAccess = RiscvBusAccess::A8;

    fn schedule_read_from_register<R>(
        interface: &mut RiscvCommunicationInterface,
        results: &mut Vec<Handle<CommandResult>>,
    ) -> Result<(), RiscvError>
    where
        R: LargeRegister,
    {
        results.push(interface.schedule_read_dm_register_untyped(R::R0_ADDRESS as u64)?);
        Ok(())
    }

    fn read_scheduled_result(
        interface: &mut RiscvCommunicationInterface,
        results: &mut Vec<Handle<CommandResult>>,
    ) -> Result<Self, RiscvError> {
        let result = interface.dtm.read_deferred_result(results.remove(0))?;

        Ok(result.into_u32() as u8)
    }

    fn schedule_write_to_register<R>(
        interface: &mut RiscvCommunicationInterface,
        value: Self,
    ) -> Result<Option<Handle<CommandResult>>, RiscvError>
    where
        R: LargeRegister,
    {
        interface.schedule_write_dm_register_untyped(R::R0_ADDRESS as u64, value as u32)
    }
}

impl RiscvValue for u16 {
    const WIDTH: RiscvBusAccess = RiscvBusAccess::A16;

    fn schedule_read_from_register<R>(
        interface: &mut RiscvCommunicationInterface,
        results: &mut Vec<Handle<CommandResult>>,
    ) -> Result<(), RiscvError>
    where
        R: LargeRegister,
    {
        results.push(interface.schedule_read_dm_register_untyped(R::R0_ADDRESS as u64)?);
        Ok(())
    }

    fn read_scheduled_result(
        interface: &mut RiscvCommunicationInterface,
        results: &mut Vec<Handle<CommandResult>>,
    ) -> Result<Self, RiscvError> {
        let result = interface.dtm.read_deferred_result(results.remove(0))?;

        Ok(result.into_u32() as u16)
    }

    fn schedule_write_to_register<R>(
        interface: &mut RiscvCommunicationInterface,
        value: Self,
    ) -> Result<Option<Handle<CommandResult>>, RiscvError>
    where
        R: LargeRegister,
    {
        interface.schedule_write_dm_register_untyped(R::R0_ADDRESS as u64, value as u32)
    }
}

impl RiscvValue for u32 {
    const WIDTH: RiscvBusAccess = RiscvBusAccess::A32;

    fn schedule_read_from_register<R>(
        interface: &mut RiscvCommunicationInterface,
        results: &mut Vec<Handle<CommandResult>>,
    ) -> Result<(), RiscvError>
    where
        R: LargeRegister,
    {
        results.push(interface.schedule_read_dm_register_untyped(R::R0_ADDRESS as u64)?);
        Ok(())
    }

    fn read_scheduled_result(
        interface: &mut RiscvCommunicationInterface,
        results: &mut Vec<Handle<CommandResult>>,
    ) -> Result<Self, RiscvError> {
        let result = interface.dtm.read_deferred_result(results.remove(0))?;

        Ok(result.into_u32())
    }

    fn schedule_write_to_register<R>(
        interface: &mut RiscvCommunicationInterface,
        value: Self,
    ) -> Result<Option<Handle<CommandResult>>, RiscvError>
    where
        R: LargeRegister,
    {
        interface.schedule_write_dm_register_untyped(R::R0_ADDRESS as u64, value)
    }
}

impl RiscvValue for u64 {
    const WIDTH: RiscvBusAccess = RiscvBusAccess::A64;

    fn schedule_read_from_register<R>(
        interface: &mut RiscvCommunicationInterface,
        results: &mut Vec<Handle<CommandResult>>,
    ) -> Result<(), RiscvError>
    where
        R: LargeRegister,
    {
        results.push(interface.schedule_read_dm_register_untyped(R::R1_ADDRESS as u64)?);
        results.push(interface.schedule_read_dm_register_untyped(R::R0_ADDRESS as u64)?);
        Ok(())
    }

    fn read_scheduled_result(
        interface: &mut RiscvCommunicationInterface,
        results: &mut Vec<Handle<CommandResult>>,
    ) -> Result<Self, RiscvError> {
        let r1 = interface.dtm.read_deferred_result(results.remove(0))?;
        let r0 = interface.dtm.read_deferred_result(results.remove(0))?;

        Ok(((r1.into_u32() as u64) << 32) | (r0.into_u32() as u64))
    }

    fn schedule_write_to_register<R>(
        interface: &mut RiscvCommunicationInterface,
        value: Self,
    ) -> Result<Option<Handle<CommandResult>>, RiscvError>
    where
        R: LargeRegister,
    {
        let upper_bits = (value >> 32) as u32;
        let lower_bits = (value & 0xffff_ffff) as u32;

        // R0 has to be written last, side effects are triggered by writes from
        // this register.

        interface.schedule_write_dm_register_untyped(R::R1_ADDRESS as u64, upper_bits)?;
        interface.schedule_write_dm_register_untyped(R::R0_ADDRESS as u64, lower_bits)
    }
}

impl RiscvValue for u128 {
    const WIDTH: RiscvBusAccess = RiscvBusAccess::A128;

    fn schedule_read_from_register<R>(
        interface: &mut RiscvCommunicationInterface,
        results: &mut Vec<Handle<CommandResult>>,
    ) -> Result<(), RiscvError>
    where
        R: LargeRegister,
    {
        results.push(interface.schedule_read_dm_register_untyped(R::R3_ADDRESS as u64)?);
        results.push(interface.schedule_read_dm_register_untyped(R::R2_ADDRESS as u64)?);
        results.push(interface.schedule_read_dm_register_untyped(R::R1_ADDRESS as u64)?);
        results.push(interface.schedule_read_dm_register_untyped(R::R0_ADDRESS as u64)?);
        Ok(())
    }

    fn read_scheduled_result(
        interface: &mut RiscvCommunicationInterface,
        results: &mut Vec<Handle<CommandResult>>,
    ) -> Result<Self, RiscvError> {
        let r3 = interface.dtm.read_deferred_result(results.remove(0))?;
        let r2 = interface.dtm.read_deferred_result(results.remove(0))?;
        let r1 = interface.dtm.read_deferred_result(results.remove(0))?;
        let r0 = interface.dtm.read_deferred_result(results.remove(0))?;

        Ok(((r3.into_u32() as u128) << 96)
            | ((r2.into_u32() as u128) << 64)
            | ((r1.into_u32() as u128) << 32)
            | (r0.into_u32() as u128))
    }

    fn schedule_write_to_register<R>(
        interface: &mut RiscvCommunicationInterface,
        value: Self,
    ) -> Result<Option<Handle<CommandResult>>, RiscvError>
    where
        R: LargeRegister,
    {
        let bits_3 = (value >> 96) as u32;
        let bits_2 = (value >> 64) as u32;
        let bits_1 = (value >> 32) as u32;
        let bits_0 = (value & 0xffff_ffff) as u32;

        // R0 has to be written last, side effects are triggered by writes from
        // this register.

        interface.schedule_write_dm_register_untyped(R::R3_ADDRESS as u64, bits_3)?;
        interface.schedule_write_dm_register_untyped(R::R2_ADDRESS as u64, bits_2)?;
        interface.schedule_write_dm_register_untyped(R::R1_ADDRESS as u64, bits_1)?;
        interface.schedule_write_dm_register_untyped(R::R0_ADDRESS as u64, bits_0)
    }
}

impl MemoryInterface for RiscvCommunicationInterface<'_> {
    fn supports_native_64bit_access(&mut self) -> bool {
        self.state.xlen_64
    }

    fn read_word_64(&mut self, address: u64) -> Result<u64, crate::error::Error> {
        let mut ret = self.read_word::<u32>(address)? as u64;
        ret |= (self.read_word::<u32>(address + 4)? as u64) << 32;

        Ok(ret)
    }

    fn read_word_32(&mut self, address: u64) -> Result<u32, crate::Error> {
        tracing::debug!("read_word_32 from {:#08x}", address);
        self.read_word(address)
    }

    fn read_word_16(&mut self, address: u64) -> Result<u16, crate::Error> {
        tracing::debug!("read_word_16 from {:#08x}", address);
        self.read_word(address)
    }

    fn read_word_8(&mut self, address: u64) -> Result<u8, crate::Error> {
        tracing::debug!("read_word_8 from {:#08x}", address);
        self.read_word(address)
    }

    fn read_64(&mut self, address: u64, data: &mut [u64]) -> Result<(), crate::error::Error> {
        tracing::debug!("read_64 from {:#08x}", address);

        for (i, d) in data.iter_mut().enumerate() {
            *d = self.read_word_64(address + i as u64 * 8)?;
        }

        Ok(())
    }

    fn read_32(&mut self, address: u64, data: &mut [u32]) -> Result<(), crate::Error> {
        tracing::debug!("read_32 from {:#08x}", address);
        self.read_multiple(address, data)
    }

    fn read_16(&mut self, address: u64, data: &mut [u16]) -> Result<(), crate::Error> {
        tracing::debug!("read_16 from {:#08x}", address);
        self.read_multiple(address, data)
    }

    fn read_8(&mut self, address: u64, data: &mut [u8]) -> Result<(), crate::Error> {
        tracing::debug!("read_8 from {:#08x}", address);
        self.read_multiple(address, data)
    }

    fn write_word_64(&mut self, address: u64, data: u64) -> Result<(), crate::error::Error> {
        self.write_word(address, data as u32)?;
        self.write_word(address + 4, (data >> 32) as u32)
    }

    fn write_word_32(&mut self, address: u64, data: u32) -> Result<(), crate::Error> {
        self.write_word(address, data)
    }

    fn write_word_16(&mut self, address: u64, data: u16) -> Result<(), crate::Error> {
        self.write_word(address, data)
    }

    fn write_word_8(&mut self, address: u64, data: u8) -> Result<(), crate::Error> {
        self.write_word(address, data)
    }

    fn write_64(&mut self, address: u64, data: &[u64]) -> Result<(), crate::error::Error> {
        tracing::debug!("write_64 to {:#08x}", address);

        for (i, d) in data.iter().enumerate() {
            self.write_word_64(address + i as u64 * 8, *d)?;
        }

        Ok(())
    }

    fn write_32(&mut self, address: u64, data: &[u32]) -> Result<(), crate::Error> {
        tracing::debug!("write_32 to {:#08x}", address);
        self.write_multiple(address, data)
    }

    fn write_16(&mut self, address: u64, data: &[u16]) -> Result<(), crate::Error> {
        tracing::debug!("write_16 to {:#08x}", address);
        self.write_multiple(address, data)
    }

    fn write_8(&mut self, address: u64, data: &[u8]) -> Result<(), crate::Error> {
        tracing::debug!("write_8 to {:#08x}", address);
        self.write_multiple(address, data)
    }

    fn supports_8bit_transfers(&self) -> Result<bool, crate::Error> {
        Ok(true)
    }

    fn flush(&mut self) -> Result<(), crate::Error> {
        Ok(())
    }
}

/// Access width for bus access.
/// This is used both for system bus access (`sbcs` register),
/// as well for abstract commands.
#[derive(Copy, Clone, PartialEq, PartialOrd, Hash, Eq, Debug)]
pub enum RiscvBusAccess {
    /// 1 byte
    A8 = 0,
    /// 2 bytes
    A16 = 1,
    /// 4 bytes
    A32 = 2,
    /// 8 bytes
    A64 = 3,
    /// 16 bytes.
    A128 = 4,
}

impl RiscvBusAccess {
    /// Width of an access in bytes
    const fn byte_width(&self) -> usize {
        match self {
            RiscvBusAccess::A8 => 1,
            RiscvBusAccess::A16 => 2,
            RiscvBusAccess::A32 => 4,
            RiscvBusAccess::A64 => 8,
            RiscvBusAccess::A128 => 16,
        }
    }
}

impl From<RiscvBusAccess> for u8 {
    fn from(value: RiscvBusAccess) -> Self {
        value as u8
    }
}

/// Different methods of memory access,
/// which can be supported by a debug module.
#[derive(Debug, Copy, Clone, PartialEq, Eq, PartialOrd, Ord)]
pub enum MemoryAccessMethod {
    /// Memory access using an abstract command is supported
    AbstractCommand,
    /// Memory access using the program buffer is supported
    ProgramBuffer,
    /// Memory access using system bus access supported
    SystemBus,
}

impl From<RiscvMemoryAccessMethod> for MemoryAccessMethod {
    fn from(method: RiscvMemoryAccessMethod) -> Self {
        match method {
            RiscvMemoryAccessMethod::AbstractCommand => MemoryAccessMethod::AbstractCommand,
            RiscvMemoryAccessMethod::ProgramBuffer => MemoryAccessMethod::ProgramBuffer,
        }
    }
}

/// Timeout for the execution of the program buffer.
const PROGBUF_TIMEOUT: Duration = Duration::from_millis(100);

memory_mapped_bitfield_register! {
    /// Abstract command register, located at address 0x17
    /// This is not for all commands, only for the ones
    /// from the debug spec.
    pub struct AccessRegisterCommand(pub u32);
    0x17, "command",
    impl From;
    /// This is 0 to indicate Access Register Command.
    pub _, set_cmd_type: 31, 24;
    /// 2: Access the lowest 32 bits of the register.\
    /// 3: Access the lowest 64 bits of the register.\
    /// 4: Access the lowest 128 bits of the register.
    ///
    /// If `aarsize` specifies a size larger than the register’s
    /// actual size, then the access must fail. If a register is accessible, then reads of `aarsize` less than
    /// or equal to the register’s actual size must be supported.
    ///
    /// This field controls the Argument Width as referenced in Table 3.1.
    pub u8, from into RiscvBusAccess, _, set_aarsize: 22, 20;
    /// 0: No effect. This variant must be supported.\
    /// 1: After a successful register access, `regno` is incremented (wrapping around to 0). Supporting
    /// this variant is optional.
    pub _, set_aarpostincrement: 19;
    /// 0: No effect. This variant must be supported, and
    /// is the only supported one if `progbufsize` is 0.\
    /// 1: Execute the program in the Program Buffer
    /// exactly once after performing the transfer, if any.
    /// Supporting this variant is optional.
    pub _, set_postexec: 18;
    /// 0: Don’t do the operation specified by write.\
    /// 1: Do the operation specified by write.
    /// This bit can be used to just execute the Program Buffer without having to worry about placing valid values into `aarsize` or `regno`
    pub _, set_transfer: 17;
    /// When transfer is set: 0: Copy data from the specified register into arg0 portion of data.
    /// 1: Copy data from arg0 portion of data into the
    /// specified register.
    pub _, set_write: 16;
    /// Number of the register to access, as described in
    /// Table 3.3. dpc may be used as an alias for PC if
    /// this command is supported on a non-halted hart.
    pub _, set_regno: 15, 0;
}

memory_mapped_bitfield_register! {
    /// System Bus Access Control and Status (see 3.12.18)
    pub struct Sbcs(pub u32);
    0x38, "sbcs",
    impl From;
    /// 0: The System Bus interface conforms to mainline
    /// drafts of this spec older than 1 January, 2018.\
    /// 1: The System Bus interface conforms to this version of the spec.
    ///
    /// Other values are reserved for future versions
    sbversion, _: 31, 29;
    /// Set when the debugger attempts to read data
    /// while a read is in progress, or when the debugger initiates a new access while one is already in
    /// progress (while `sbbusy` is set). It remains set until
    /// it’s explicitly cleared by the debugger.
    /// While this field is set, no more system bus accesses
    /// can be initiated by the Debug Module.
    sbbusyerror, set_sbbusyerror: 22;
    /// When 1, indicates the system bus master is busy.
    /// (Whether the system bus itself is busy is related,
    /// but not the same thing.) This bit goes high immediately when a read or write is requested for
    /// any reason, and does not go low until the access
    /// is fully completed.
    ///
    /// Writes to `sbcs` while `sbbusy` is high result in undefined behavior. A debugger must not write to
    /// sbcs until it reads `sbbusy` as 0.
    sbbusy, _: 21;
    /// When 1, every write to `sbaddress0` automatically
    /// triggers a system bus read at the new address.
    sbreadonaddr, set_sbreadonaddr: 20;
    /// Select the access size to use for system bus accesses.
    ///
    /// 0: 8-bit\
    /// 1: 16-bit\
    /// 2: 32-bit\
    /// 3: 64-bit\
    /// 4: 128-bit
    ///
    /// If `sbaccess` has an unsupported value when the
    /// DM starts a bus access, the access is not performed and `sberror` is set to 4.
    sbaccess, set_sbaccess: 19, 17;
    /// When 1, `sbaddress` is incremented by the access
    /// size (in bytes) selected in `sbaccess` after every system bus access.
    sbautoincrement, set_sbautoincrement: 16;
    /// When 1, every read from `sbdata0` automatically
    /// triggers a system bus read at the (possibly autoincremented) address.
    sbreadondata, set_sbreadondata: 15;
    /// When the Debug Module’s system bus master encounters an error, this field gets set. The bits in
    /// this field remain set until they are cleared by writing 1 to them. While this field is non-zero, no
    /// more system bus accesses can be initiated by the
    /// Debug Module.
    /// An implementation may report “Other” (7) for any error condition.
    ///
    /// 0: There was no bus error.\
    /// 1: There was a timeout.\
    /// 2: A bad address was accessed.\
    /// 3: There was an alignment error.\
    /// 4: An access of unsupported size was requested.\
    /// 7: Other.
    sberror, set_sberror: 14, 12;
    /// Width of system bus addresses in bits. (0 indicates there is no bus access support.)
    sbasize, _: 11, 5;
    /// 1 when 128-bit system bus accesses are supported.
    sbaccess128, _: 4;
    /// 1 when 64-bit system bus accesses are supported.
    sbaccess64, _: 3;
    /// 1 when 32-bit system bus accesses are supported.
    sbaccess32, _: 2;
    /// 1 when 16-bit system bus accesses are supported.
    sbaccess16, _: 1;
    /// 1 when 8-bit system bus accesses are supported.
    sbaccess8, _: 0;
}

memory_mapped_bitfield_register! {
    /// Abstract Command Autoexec (see 3.12.8)
    #[derive(Eq, PartialEq)]
    pub struct Abstractauto(pub u32);
    0x18, "abstractauto",
    impl From;
    /// When a bit in this field is 1, read or write accesses to the corresponding `progbuf` word cause
    /// the command in command to be executed again.
    autoexecprogbuf, set_autoexecprogbuf: 31, 16;
    /// When a bit in this field is 1, read or write accesses to the corresponding data word cause the
    /// command in command to be executed again.
    autoexecdata, set_autoexecdata: 11, 0;
}

memory_mapped_bitfield_register! {
    /// Abstract command register, located at address 0x17
    /// This is not for all commands, only for the ones
    /// from the debug spec. (see 3.6.1.3)
    pub struct AccessMemoryCommand(pub u32);
    0x17, "command",
    /// This is 2 to indicate Access Memory Command.
    _, set_cmd_type: 31, 24;
    /// An implementation does not have to implement
    /// both virtual and physical accesses, but it must
    /// fail accesses that it doesn’t support.
    ///
    /// 0: Addresses are physical (to the hart they are
    /// performed on).\
    /// 1: Addresses are virtual, and translated the way
    /// they would be from M-mode, with `MPRV` set.
    pub _, set_aamvirtual: 23;
    /// 0: Access the lowest 8 bits of the memory location.\
    /// 1: Access the lowest 16 bits of the memory location.\
    /// 2: Access the lowest 32 bits of the memory location.\
    /// 3: Access the lowest 64 bits of the memory location.\
    /// 4: Access the lowest 128 bits of the memory location.
    pub u8, from into RiscvBusAccess, _, set_aamsize: 22,20;
    /// After a memory access has completed, if this bit
    /// is 1, increment arg1 (which contains the address
    /// used) by the number of bytes encoded in `aamsize`.
    pub _, set_aampostincrement: 19;
    /// 0: Copy data from the memory location specified
    /// in arg1 into arg0 portion of data.\
    /// 1: Copy data from arg0 portion of data into the
    /// memory location specified in arg1.
    pub _, set_write: 16;
    /// These bits are reserved for target-specific uses.
    pub _, set_target_specific: 15, 14;
}

impl From<AccessMemoryCommand> for u32 {
    fn from(register: AccessMemoryCommand) -> Self {
        let mut reg = register;
        reg.set_cmd_type(2);
        reg.0
    }
}

impl From<u32> for AccessMemoryCommand {
    fn from(value: u32) -> Self {
        Self(value)
    }
}

memory_mapped_bitfield_register! { pub struct Sbaddress0(pub u32); 0x39, "sbaddress0", impl From; }
memory_mapped_bitfield_register! { pub struct Sbaddress1(pub u32); 0x3a, "sbaddress1", impl From; }
memory_mapped_bitfield_register! { pub struct Sbaddress2(pub u32); 0x3b, "sbaddress2", impl From; }
memory_mapped_bitfield_register! { pub struct Sbaddress3(pub u32); 0x37, "sbaddress3", impl From; }

memory_mapped_bitfield_register! { pub struct Sbdata0(pub u32); 0x3c, "sbdata0", impl From; }
memory_mapped_bitfield_register! { pub struct Sbdata1(pub u32); 0x3d, "sbdata1", impl From; }
memory_mapped_bitfield_register! { pub struct Sbdata2(pub u32); 0x3e, "sbdata2", impl From; }
memory_mapped_bitfield_register! { pub struct Sbdata3(pub u32); 0x3f, "sbdata3", impl From; }

memory_mapped_bitfield_register! { pub struct Confstrptr0(pub u32); 0x19, "confstrptr0", impl From; }
memory_mapped_bitfield_register! { pub struct Confstrptr1(pub u32); 0x1a, "confstrptr1", impl From; }
memory_mapped_bitfield_register! { pub struct Confstrptr2(pub u32); 0x1b, "confstrptr2", impl From; }
memory_mapped_bitfield_register! { pub struct Confstrptr3(pub u32); 0x1c, "confstrptr3", impl From; }

#[cfg(test)]
mod tests {
    use super::*;
    use probe_rs_target::{RiscvMemoryAccessMethod, RiscvMemoryAccessOverride};

    #[test]
    fn target_override_selects_method_in_range() {
        let mut config = MemoryAccessConfig::default();
        config.set_default_method(RiscvBusAccess::A8, MemoryAccessMethod::SystemBus);
        config.set_default_method(RiscvBusAccess::A32, MemoryAccessMethod::SystemBus);
        config.set_target_overrides(&[RiscvMemoryAccessOverride {
            range: 0x0..0x10000,
            method: RiscvMemoryAccessMethod::ProgramBuffer,
        }]);

        for access in [RiscvBusAccess::A8, RiscvBusAccess::A32] {
            assert_eq!(
                config.method(0x1000, access),
                MemoryAccessMethod::ProgramBuffer
            );
            assert_eq!(
                config.method(0x10000, access),
                MemoryAccessMethod::SystemBus
            );
            assert_eq!(
                config.range_method(0xfff0..0x10010, access),
                MemoryAccessMethod::ProgramBuffer
            );
            assert_eq!(
                config.range_method(0x2000_0000..0x2000_0100, access),
                MemoryAccessMethod::SystemBus
            );
        }
    }

    #[derive(Debug)]
    struct UnusedDtm;

    impl DtmAccess for UnusedDtm {
        fn target_reset_assert(&mut self) -> Result<(), DebugProbeError> {
            unreachable!()
        }
        fn target_reset_deassert(&mut self) -> Result<(), DebugProbeError> {
            unreachable!()
        }
        fn clear_error_state(&mut self) -> Result<(), RiscvError> {
            unreachable!()
        }
        fn read_deferred_result(
            &mut self,
            _: Handle<CommandResult>,
        ) -> Result<CommandResult, RiscvError> {
            unreachable!()
        }
        fn execute(&mut self) -> Result<(), RiscvError> {
            unreachable!()
        }
        fn schedule_write(
            &mut self,
            _: u64,
            _: u32,
        ) -> Result<Option<Handle<CommandResult>>, RiscvError> {
            unreachable!()
        }
        fn schedule_read(&mut self, _: u64) -> Result<Handle<CommandResult>, RiscvError> {
            unreachable!()
        }
        fn read_with_timeout(&mut self, _: u64, _: Duration) -> Result<u32, RiscvError> {
            unreachable!()
        }
        fn write_with_timeout(
            &mut self,
            _: u64,
            _: u32,
            _: Duration,
        ) -> Result<Option<u32>, RiscvError> {
            unreachable!()
        }
        fn read_idcode(&mut self) -> Result<Option<u32>, DebugProbeError> {
            unreachable!()
        }
    }

    #[test]
    fn multiword_program_buffer_respects_hart_data_window_size() {
        let mut state = RiscvCommunicationInterfaceState::new();
        state.memory_access_config.set_progbuf_multiword(true);
        state.dataaccess = true;
        state.dataaddr = 0x40;
        state.data_register_count = 4;
        state.progbuf_size = 8;
        state.supports_autoexec = true;
        let mut interface = RiscvCommunicationInterface::new(Box::new(UnusedDtm), &mut state);
        interface.state.datasize = 1;
        assert_eq!(
            interface.progbuf_multiword_layout::<u32>(128).unwrap(),
            None
        );
        interface.state.datasize = 2;
        assert_eq!(
            interface.progbuf_multiword_layout::<u32>(128).unwrap(),
            Some((2, false))
        );
        interface.state.datasize = 4;
        assert_eq!(
            interface.progbuf_multiword_layout::<u32>(128).unwrap(),
            Some((3, false))
        );
    }

    #[test]
    fn bulk_memory_range_rejects_address_wraparound() {
        let mut state = RiscvCommunicationInterfaceState::new();
        let interface = RiscvCommunicationInterface::new(Box::new(UnusedDtm), &mut state);
        assert_eq!(
            interface.checked_memory_range(0xffff_fffc, 1, 4).unwrap(),
            0xffff_fffc..0x1_0000_0000
        );
        assert!(interface.checked_memory_range(0xffff_fffc, 2, 4).is_err());
        assert!(interface.checked_memory_range(u64::MAX, 1, 1).is_err());
    }

    #[derive(Debug, Default)]
    struct HaltDtm {
        results: crate::probe::queue::Results,
        reads: usize,
        writes: std::sync::Arc<std::sync::Mutex<Vec<u32>>>,
    }

    impl DtmAccess for HaltDtm {
        fn target_reset_assert(&mut self) -> Result<(), DebugProbeError> {
            unreachable!()
        }
        fn target_reset_deassert(&mut self) -> Result<(), DebugProbeError> {
            unreachable!()
        }
        fn clear_error_state(&mut self) -> Result<(), RiscvError> {
            unreachable!()
        }
        fn read_deferred_result(
            &mut self,
            handle: Handle<CommandResult>,
        ) -> Result<CommandResult, RiscvError> {
            self.results
                .take(handle)
                .map_err(|_| RiscvError::BatchedResultNotAvailable)
        }
        fn execute(&mut self) -> Result<(), RiscvError> {
            Ok(())
        }
        fn schedule_write(
            &mut self,
            _: u64,
            value: u32,
        ) -> Result<Option<Handle<CommandResult>>, RiscvError> {
            self.writes.lock().unwrap().push(value);
            Ok(None)
        }
        fn schedule_read(&mut self, address: u64) -> Result<Handle<CommandResult>, RiscvError> {
            assert_eq!(address, Dmstatus::ADDRESS_OFFSET);
            let id = crate::probe::queue::HandleId::new();
            let value = if self.reads == 0 { 0 } else { 1 << 9 };
            self.reads += 1;
            self.results.push(&id, CommandResult::U32(value));
            Ok(Handle::from_id(id))
        }
        fn read_with_timeout(&mut self, _: u64, _: Duration) -> Result<u32, RiscvError> {
            unreachable!()
        }
        fn write_with_timeout(
            &mut self,
            _: u64,
            value: u32,
            _: Duration,
        ) -> Result<Option<u32>, RiscvError> {
            self.writes.lock().unwrap().push(value);
            Ok(None)
        }
        fn read_idcode(&mut self) -> Result<Option<u32>, DebugProbeError> {
            unreachable!()
        }
    }

    #[derive(Debug, Default)]
    struct TimedResetDtm {
        results: crate::probe::queue::Results,
        reset_asserted_at: Option<Instant>,
        reset_observed: bool,
    }

    impl TimedResetDtm {
        fn write(&mut self, address: u64, value: u32) {
            if address != Dmcontrol::ADDRESS_OFFSET {
                return;
            }
            let control = Dmcontrol(value);
            if control.ndmreset() {
                self.reset_asserted_at.get_or_insert_with(Instant::now);
            } else if let Some(start) = self.reset_asserted_at.take() {
                // Model a reset controller that does not sample shorter pulses.
                self.reset_observed = start.elapsed() >= Duration::from_millis(1);
            }
        }
    }

    impl DtmAccess for TimedResetDtm {
        fn target_reset_assert(&mut self) -> Result<(), DebugProbeError> {
            unreachable!()
        }
        fn target_reset_deassert(&mut self) -> Result<(), DebugProbeError> {
            unreachable!()
        }
        fn clear_error_state(&mut self) -> Result<(), RiscvError> {
            unreachable!()
        }
        fn read_deferred_result(
            &mut self,
            handle: Handle<CommandResult>,
        ) -> Result<CommandResult, RiscvError> {
            self.results
                .take(handle)
                .map_err(|_| RiscvError::BatchedResultNotAvailable)
        }
        fn execute(&mut self) -> Result<(), RiscvError> {
            Ok(())
        }
        fn schedule_write(
            &mut self,
            address: u64,
            value: u32,
        ) -> Result<Option<Handle<CommandResult>>, RiscvError> {
            self.write(address, value);
            Ok(None)
        }
        fn schedule_read(&mut self, address: u64) -> Result<Handle<CommandResult>, RiscvError> {
            let value = match address {
                Dmcontrol::ADDRESS_OFFSET => 1, // hartreset is not supported
                Dmstatus::ADDRESS_OFFSET => {
                    (0b11 << 8) | if self.reset_observed { 0b11 << 18 } else { 0 }
                }
                Abstractcs::ADDRESS_OFFSET | Data0::ADDRESS_OFFSET => 0,
                _ => panic!("unexpected DMI read at {address:#x}"),
            };
            let id = crate::probe::queue::HandleId::new();
            self.results.push(&id, CommandResult::U32(value));
            Ok(Handle::from_id(id))
        }
        fn read_with_timeout(&mut self, _: u64, _: Duration) -> Result<u32, RiscvError> {
            unreachable!()
        }
        fn write_with_timeout(
            &mut self,
            address: u64,
            value: u32,
            _: Duration,
        ) -> Result<Option<u32>, RiscvError> {
            self.write(address, value);
            Ok(None)
        }
        fn read_idcode(&mut self) -> Result<Option<u32>, DebugProbeError> {
            unreachable!()
        }
    }

    #[test]
    fn ndmreset_is_held_long_enough_for_target_to_observe_it() {
        let mut state = RiscvCommunicationInterfaceState::new();
        let mut interface =
            RiscvCommunicationInterface::new(Box::new(TimedResetDtm::default()), &mut state);

        interface
            .reset_hart_and_halt(Duration::from_millis(20))
            .unwrap();
    }

    #[test]
    fn failed_progbuf_cleanup_does_not_resume_a_previously_running_hart() {
        let dtm = HaltDtm::default();
        let writes = dtm.writes.clone();
        let mut state = RiscvCommunicationInterfaceState::new();
        state.sw_breakpoint_debug_enabled.insert(0);
        let mut interface = RiscvCommunicationInterface::new(Box::new(dtm), &mut state);
        let result = interface.halted_access(|_| -> Result<(), RiscvError> {
            Err(RiscvError::ProgramBufferCleanupFailed(Box::new(
                RiscvError::Timeout,
            )))
        });
        assert!(matches!(
            result,
            Err(RiscvError::ProgramBufferCleanupFailed(_))
        ));
        assert!(interface.state.is_halted);
        assert!(
            writes
                .lock()
                .unwrap()
                .iter()
                .all(|value| value & (1 << 30) == 0)
        );
    }

    #[test]
    fn hart_isa_from_rv32_misa() {
        // RV32IMAC
        let isa = HartIsa::from_misa(0x4000_1105).unwrap();
        assert_eq!(isa.xlen, Some(32));
        for extension in ['I', 'M', 'A', 'C'] {
            assert!(isa.has_extension(extension));
        }
        assert!(!isa.has_extension('F'));
    }

    #[test]
    fn hart_isa_from_rv64_misa() {
        // RV64IMAFDC with S and U modes
        let isa = HartIsa::from_misa(0x8000_0000_0014_112d).unwrap();
        assert_eq!(isa.xlen, Some(64));
        assert!(isa.has_extension('d'));
        assert!(isa.has_extension('S'));
    }

    #[test]
    fn hart_isa_from_rv64_misa_low_word() {
        let isa = HartIsa::from_misa(0x0014_112d).unwrap();
        assert_eq!(isa.xlen, None);
        assert!(isa.has_extension('F'));
    }

    #[test]
    fn hart_isa_prefers_rv32_mxl_over_upper_bits() {
        let isa = HartIsa::from_misa(0xdead_beef_4000_1105).unwrap();
        assert_eq!(isa.xlen, Some(32));
        assert_eq!(isa.extensions, 0x1105);
    }

    #[test]
    fn hart_isa_without_misa() {
        assert_eq!(HartIsa::from_misa(0), None);
    }
}
