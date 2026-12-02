//! The controller, polled: reset, power, clock, bus width, and one command with or without a data
//! phase. Adapted from OpenBSD's `dwmmc_attach`, `dwmmc_bus_clock`, `dwmmc_bus_width`,
//! `dwmmc_pio_mode`, `dwmmc_exec_command` and `dwmmc_transfer_data` (the crate root carries the
//! notice), with deliberate differences: every wait is a deadline on a clock the caller supplies
//! rather than a count of `delay(100)`s, nothing sleeps, the interrupt line stays masked, and a
//! 64-bit FIFO is refused (the `VisionFive` 2's is measured on the board before anything depends on it).
//! `HostController<R>` moves every word through the FIFO by memory-mapped input and output (MMIO); `HostController<R, D>`, from
//! [`HostController::with_internal_direct_memory_access`], hands each data phase to the controller's DMA
//! engine ([`crate::internal_direct_memory_access`]). Commands and identification are the same on
//! both.
//!
//! # Example
//!
//! Take the controller, see what it is, and check the slot. The example runs against the crate's
//! simulator, which the `simulator` feature turns on; on a board the register window is the
//! controller's own.
//!
//! ```
//! # #[cfg(not(feature = "simulator"))] fn main() {}
//! # #[cfg(feature = "simulator")] fn main() {
//! use designware_mobile_storage::SimulatedHostController;
//! use designware_mobile_storage::host_controller::{Deadlines, HostController};
//! use designware_mobile_storage::sd::CardKind;
//!
//! let registers = SimulatedHostController::new(CardKind::SdHighCapacity, 8192);
//! // A 50 megahertz base clock, and the FIFO depth read from the controller.
//! let (mut host, identity) = HostController::new(registers, 50_000_000, None).unwrap();
//! assert_eq!(identity.card_detect() & 1, 0, "bit 0 clear: a card is present");
//! assert!(host.is_card_present());
//! // A slow card may take longer to answer than the defaults allow.
//! let mut deadlines = Deadlines::default();
//! deadlines.busy_microseconds = 2_000_000;
//! host.set_deadlines(deadlines);
//! host.reset().unwrap();
//! let card_hertz = host.set_clock(400_000).unwrap();
//! assert!(card_hertz <= 400_000);
//! # }
//! ```

use crate::command::{Command, Data, Response, STOP_TRANSMISSION, UPDATE_CLOCK};
use crate::internal_direct_memory_access::{
    DirectMemoryAccessRegion, InternalDirectMemoryAccess, NoDirectMemoryAccess, PAGE_BYTES,
};
use crate::registers;

/// **The register window, and a clock**: everything the driver needs from the machine.
///
/// A kernel implements it over a mapped device window and the architecture's counter; the tests
/// implement it over `simulator`. The driver is handed a window and knows nothing about where it
/// is.
///
/// # Contract
///
/// - Each [`read`](Self::read) and [`write`](Self::write) is one 32-bit access at the window's base
///   plus `offset`, made when the call is made: never merged with another, split, repeated, dropped,
///   or reordered against any other access to the window. A read of the data FIFO's offset takes a
///   word out of the FIFO, and several writes start the controller, so an access the compiler or
///   the bus merges or drops loses a word or a command. Volatile accesses to a device mapping meet
///   this.
/// - Every `offset` the driver passes is a multiple of 4 below
///   [`USED_REGISTER_WINDOW_BYTES`](crate::registers::USED_REGISTER_WINDOW_BYTES).
/// - The window orders its own accesses. Ordering them against the DMA region's is
///   [`DirectMemoryAccessRegion::barrier`]'s job, which the driver calls where it matters.
/// - [`now_microseconds`](Self::now_microseconds) counts microseconds from any fixed point and may
///   wrap past `u64::MAX`; the driver uses only wrapping differences. It must keep advancing:
///   every wait ends only when the clock passes its deadline, so a clock that stands still hangs
///   the wait.
pub trait RegisterWindowAndClock {
    /// Read the 32-bit register at `offset` bytes from the base.
    fn read(&mut self, offset: u32) -> u32;
    /// Write the 32-bit register at `offset`.
    fn write(&mut self, offset: u32, value: u32);
    /// Microseconds since some fixed point. Only differences are used.
    fn now_microseconds(&mut self) -> u64;
}

/// What went wrong, with enough to say where.
///
/// Each variant with fields names them, and a later release may add a field to any of them, so a
/// caller matches with `{ .. }`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum Error {
    /// A reset bit in `CONTROL_REGISTER` (the controller's, the FIFO's or the DMA interface's)
    /// did not clear.
    #[non_exhaustive]
    ControlResetStuck {
        /// The `CONTROL_REGISTER` word last read, with the reset bit still set.
        last_read: u32,
    },
    /// The IDMAC's software reset bit in `BUS_MODE_REGISTER` did not clear.
    #[non_exhaustive]
    BusModeResetStuck {
        /// The `BUS_MODE_REGISTER` word last read, with the reset bit still set.
        last_read: u32,
    },
    /// The controller did not take a clock update (the start bit stayed set).
    ClockUpdate,
    /// The controller did not take a command.
    #[non_exhaustive]
    CommandNotTaken {
        /// The command's index.
        command: u8,
    },
    /// No command-done within the deadline.
    #[non_exhaustive]
    CommandTimeout {
        /// The command's index.
        command: u8,
        /// `RINTSTS`, the raw interrupt status.
        status: u32,
    },
    /// No card answered (`RTO`).
    #[non_exhaustive]
    NoResponse {
        /// The command's index.
        command: u8,
    },
    /// The response failed its CRC or was malformed.
    #[non_exhaustive]
    BadResponse {
        /// The command's index.
        command: u8,
        /// `RINTSTS`, the raw interrupt status.
        status: u32,
    },
    /// The data phase failed.
    #[non_exhaustive]
    Data {
        /// The command's index.
        command: u8,
        /// `RINTSTS`, the raw interrupt status.
        status: u32,
    },
    /// The data phase did not finish.
    #[non_exhaustive]
    DataTimeout {
        /// The command's index.
        command: u8,
        /// `RINTSTS`, the raw interrupt status.
        status: u32,
        /// The bytes the data phase still owed.
        bytes_owed: u32,
    },
    /// [`send_command`](HostController::send_command) was given a command with a data phase.
    #[non_exhaustive]
    UnexpectedDataPhase {
        /// The command's index.
        command: u8,
    },
    /// [`read_data`](HostController::read_data) or [`write_data`](HostController::write_data) was
    /// given a command with no data phase.
    #[non_exhaustive]
    NoDataPhase {
        /// The command's index.
        command: u8,
    },
    /// [`read_data`](HostController::read_data) was given a write command, or
    /// [`write_data`](HostController::write_data) a read command.
    #[non_exhaustive]
    WrongDirection {
        /// The command's index.
        command: u8,
    },
    /// The buffer is not the length of the command's data phase.
    #[non_exhaustive]
    BufferLength {
        /// The command's index.
        command: u8,
        /// The bytes the data phase moves.
        data_bytes: u32,
        /// The bytes the buffer holds.
        buffer_bytes: usize,
    },
    /// The data phase is not a whole number of 32-bit words, which is all the controller moves.
    #[non_exhaustive]
    PartialWord {
        /// The command's index.
        command: u8,
        /// The bytes the data phase moves.
        data_bytes: u32,
    },
    /// The data phase is larger than the IDMAC region's data pages.
    #[non_exhaustive]
    RegionTooSmall {
        /// The command's index.
        command: u8,
        /// The bytes the data phase moves.
        data_bytes: u32,
        /// The bytes the region's data pages hold.
        capacity_bytes: u32,
    },
    /// The card still held `DAT0` busy past the deadline when a command was due: an earlier
    /// command had not finished.
    #[non_exhaustive]
    BusyBeforeCommand {
        /// The index of the command that was not sent.
        command: u8,
    },
    /// The card held `DAT0` busy past the deadline after a command: it did not finish
    /// programming a write, or the busy of an R1b command.
    #[non_exhaustive]
    BusyAfterCommand {
        /// The command's index.
        command: u8,
    },
    /// The IDMAC stopped on a bus error or a descriptor it did not own.
    #[non_exhaustive]
    DirectMemoryAccess {
        /// The command's index.
        command: u8,
        /// `IDSTS`, the IDMAC's status.
        status: u32,
    },
}

impl core::fmt::Display for Error {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::ControlResetStuck { last_read } => {
                write!(f, "a control reset bit did not clear (read {last_read:#x})")
            }
            Self::BusModeResetStuck { last_read } => write!(
                f,
                "the internal DMA controller's reset bit did not clear (read {last_read:#x})"
            ),
            Self::ClockUpdate => f.write_str("the controller did not take a clock update"),
            Self::CommandNotTaken { command } => write!(f, "command {command} was not taken"),
            Self::CommandTimeout { command, status } => {
                write!(f, "command {command} timed out (status {status:#x})")
            }
            Self::NoResponse { command } => write!(f, "no card answered command {command}"),
            Self::BadResponse { command, status } => {
                write!(
                    f,
                    "command {command} got a bad response (status {status:#x})"
                )
            }
            Self::Data { command, status } => {
                write!(
                    f,
                    "the data phase of command {command} failed (status {status:#x})"
                )
            }
            Self::DataTimeout {
                command,
                status,
                bytes_owed,
            } => write!(
                f,
                "the data phase of command {command} timed out (status {status:#x}, {bytes_owed} bytes owed)"
            ),
            Self::UnexpectedDataPhase { command } => {
                write!(f, "command {command} has a data phase")
            }
            Self::NoDataPhase { command } => write!(f, "command {command} has no data phase"),
            Self::WrongDirection { command } => {
                write!(f, "command {command} moves its data the other way")
            }
            Self::BufferLength {
                command,
                data_bytes,
                buffer_bytes,
            } => write!(
                f,
                "the data phase of command {command} moves {data_bytes} bytes, not {buffer_bytes}"
            ),
            Self::PartialWord {
                command,
                data_bytes,
            } => write!(
                f,
                "the data phase of command {command} moves {data_bytes} bytes, not whole words"
            ),
            Self::RegionTooSmall {
                command,
                data_bytes,
                capacity_bytes,
            } => write!(
                f,
                "the data phase of command {command} moves {data_bytes} bytes, more than the {capacity_bytes} the region holds"
            ),
            Self::BusyBeforeCommand { command } => write!(
                f,
                "the card stayed busy past the deadline before command {command}"
            ),
            Self::BusyAfterCommand { command } => write!(
                f,
                "the card stayed busy past the deadline after command {command}"
            ),
            Self::DirectMemoryAccess { command, status } => write!(
                f,
                "the internal DMA controller stopped during command {command} (status {status:#x})"
            ),
        }
    }
}

impl core::error::Error for Error {}

/// **Why [`HostController::new`] refused a controller**, holding the register window it was
/// given, which [`into_inner`](Self::into_inner) hands back.
///
/// `HCON` named a FIFO width this driver does not move: only a 32-bit FIFO is driven, so every
/// depth the driver holds counts 32-bit words. Only the identity registers were read, which
/// changes nothing in the controller, so a caller may try the window again.
///
/// Its `Debug` prints the width alone, never the window, so it is an error whatever the window.
#[derive(Clone, PartialEq, Eq)]
pub struct NewControllerError<R> {
    width_field: u32,
    registers: R,
}

impl<R> NewControllerError<R> {
    /// The raw `HCON` FIFO width field: 0 for a 16-bit FIFO, 2 for a 64-bit one.
    #[must_use]
    pub const fn width_field(&self) -> u32 {
        self.width_field
    }

    /// The register window, as it was passed in.
    #[must_use]
    pub fn into_inner(self) -> R {
        self.registers
    }
}

impl<R> core::fmt::Debug for NewControllerError<R> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("NewControllerError")
            .field("width_field", &self.width_field)
            .finish_non_exhaustive()
    }
}

impl<R> core::fmt::Display for NewControllerError<R> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "unsupported FIFO width field {}", self.width_field)
    }
}

impl<R> core::error::Error for NewControllerError<R> {}

/// The controller's identity, read before anything is written: what a board transcript prints.
///
/// Only [`HostController::new`] makes one, from the registers it read; a caller reads its values
/// through the methods named after them.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Identity {
    /// `VERID`, the version identification.
    pub(crate) version_identification: u32,
    /// `HCON`, the hardware configuration.
    pub(crate) hardware_configuration: u32,
    /// `USRID`, the user identification.
    pub(crate) user_identification: u32,
    /// `FIFOTH` as found, whose receive watermark is `depth - 1` out of reset.
    pub(crate) queue_threshold: u32,
    /// `CDETECT` as found: bit 0 clear means a card is present.
    pub(crate) card_detect: u32,
    /// `SDMMC_CTRL` in OpenBSD and FreeBSD, the control register, as the firmware left it.
    pub(crate) host_control: u32,
    /// `SDMMC_PWREN` in OpenBSD and FreeBSD, the power enable register, as the firmware left it.
    pub(crate) power_enable: u32,
    /// `SDMMC_CLKDIV` in OpenBSD and FreeBSD, the clock divider register, as the firmware left it.
    pub(crate) clock_divider: u32,
    /// `SDMMC_CLKENA` in OpenBSD and FreeBSD, the clock enable register, as the firmware left it.
    pub(crate) clock_enable: u32,
    /// `SDMMC_CTYPE` in OpenBSD and FreeBSD, the card type register, as the firmware left it.
    pub(crate) card_type: u32,
}

impl Identity {
    /// `VERID`, the version identification.
    #[doc(alias = "verid")]
    #[must_use]
    pub const fn version_identification(&self) -> u32 {
        self.version_identification
    }

    /// `HCON`, the hardware configuration.
    #[doc(alias = "hcon")]
    #[must_use]
    pub const fn hardware_configuration(&self) -> u32 {
        self.hardware_configuration
    }

    /// `USRID`, the user identification.
    #[doc(alias = "usrid")]
    #[must_use]
    pub const fn user_identification(&self) -> u32 {
        self.user_identification
    }

    /// `FIFOTH` as found, whose receive watermark is `depth - 1` out of reset.
    #[doc(alias = "fifoth")]
    #[must_use]
    pub const fn queue_threshold(&self) -> u32 {
        self.queue_threshold
    }

    /// `CDETECT` as found: bit 0 clear means a card is present.
    #[doc(alias = "cdetect")]
    #[must_use]
    pub const fn card_detect(&self) -> u32 {
        self.card_detect
    }

    /// `SDMMC_CTRL` in OpenBSD and FreeBSD, the control register, as the firmware left it.
    #[doc(alias = "CTRL")]
    #[must_use]
    pub const fn host_control(&self) -> u32 {
        self.host_control
    }

    /// `SDMMC_PWREN` in OpenBSD and FreeBSD, the power enable register, as the firmware left it.
    #[doc(alias = "PWREN")]
    #[must_use]
    pub const fn power_enable(&self) -> u32 {
        self.power_enable
    }

    /// `SDMMC_CLKDIV` in OpenBSD and FreeBSD, the clock divider register, as the firmware left it.
    #[doc(alias = "CLKDIV")]
    #[must_use]
    pub const fn clock_divider(&self) -> u32 {
        self.clock_divider
    }

    /// `SDMMC_CLKENA` in OpenBSD and FreeBSD, the clock enable register, as the firmware left it.
    #[doc(alias = "CLKENA")]
    #[must_use]
    pub const fn clock_enable(&self) -> u32 {
        self.clock_enable
    }

    /// `SDMMC_CTYPE` in OpenBSD and FreeBSD, the card type register, as the firmware left it.
    #[doc(alias = "CTYPE")]
    #[must_use]
    pub const fn card_type(&self) -> u32 {
        self.card_type
    }
}

/// How long a reset, a clock update or a command may take before the driver gives up, by default.
/// Generous: these are fixed costs of a few card clocks at most, and a deadline exists only so a
/// dead controller is a reported error rather than a hung boot.
pub(crate) const COMMAND_DEADLINE_MICROSECONDS: u64 = 100_000;
/// How long a data phase may go without progress before it is abandoned, by default. A card may
/// take 250 milliseconds to start a write (the SD specification's write timeout for SDHC); half a
/// second is that with slack.
pub(crate) const DATA_DEADLINE_MICROSECONDS: u64 = 500_000;
/// How long a card may hold `DAT0` busy after a write or an R1b command, by default: one second,
/// twice the SD specification's 500 milliseconds for an extended-capacity card's write,
/// since an eMMC may program for longer.
pub(crate) const BUSY_DEADLINE_MICROSECONDS: u64 = 1_000_000;

/// **How long the driver waits before it gives up**, in microseconds of
/// [`RegisterWindowAndClock::now_microseconds`]. [`Deadlines::default`] holds the driver's own
/// figures; a caller whose card programs or answers more slowly sets longer ones with
/// [`HostController::set_deadlines`]. A deadline restarts with every reading that shows progress,
/// so it bounds a stall, not a transfer's length.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub struct Deadlines {
    /// A reset, a clock update, or a command's answer. 100 milliseconds by default.
    pub command_microseconds: u64,
    /// A data phase with no progress. 500 milliseconds by default.
    pub data_microseconds: u64,
    /// The card holding `DAT0` busy after a write or an R1b command. One second by default.
    pub busy_microseconds: u64,
}

impl Default for Deadlines {
    fn default() -> Self {
        Deadlines {
            command_microseconds: COMMAND_DEADLINE_MICROSECONDS,
            data_microseconds: DATA_DEADLINE_MICROSECONDS,
            busy_microseconds: BUSY_DEADLINE_MICROSECONDS,
        }
    }
}

/// **The card clock divider** for a `target_hertz` from a `base_hertz`: the smallest `divider`
/// with `base_hertz / (2 * divider) <= target_hertz`, or 0 (bypass) when `base_hertz` itself is
/// low enough. `None` when even 255 is too fast.
///
/// OpenBSD's loop, with its edge closed: OpenBSD exits at `div = 256` and writes that to an
/// eight-bit field, which reads back as 0, the fastest setting there is.
#[must_use]
pub(crate) const fn clock_divider(base_hertz: u32, target_hertz: u32) -> Option<u8> {
    if target_hertz == 0 {
        return None;
    }
    if base_hertz <= target_hertz {
        return Some(0);
    }
    // ceil(base / (2 * target)). Saturating, and still exact: a target of 2^31 or more saturates
    // to u32::MAX, and since base > target the quotient is then 1 either way.
    let divider = base_hertz.div_ceil(target_hertz.saturating_mul(2));
    if divider > 255 {
        None
    } else {
        Some(divider as u8)
    }
}

/// The card clock, in hertz, a divider gives: `base_hertz` at 0, `base_hertz / (2 * divider)`
/// otherwise.
#[must_use]
pub(crate) const fn card_clock_hertz(base_hertz: u32, divider: u8) -> u32 {
    if divider == 0 {
        base_hertz
    } else {
        base_hertz / (2 * divider as u32)
    }
}

/// **How many bytes the next FIFO step moves**: the FIFO's filled 32-bit words (reading) or empty
/// words (writing) out of `depth_words`, in bytes, never more than the `remaining_bytes` the
/// transfer still owes. A count the controller reports above `depth_words` is clamped to it, so a
/// confused `STATUS_REGISTER` cannot make a write overrun the FIFO.
#[doc(alias = "fifo")]
#[must_use]
pub(crate) const fn queue_step(
    status: u32,
    depth_words: u32,
    write: bool,
    remaining_bytes: u32,
) -> u32 {
    let filled = registers::queue_count(status);
    let filled = if filled > depth_words {
        depth_words
    } else {
        filled
    };
    let words = if write { depth_words - filled } else { filled };
    let bytes = words.saturating_mul(4);
    if bytes < remaining_bytes {
        bytes
    } else {
        remaining_bytes
    }
}

/// The driver: a window, the FIFO's place and depth, the card clock's source rate, and, when the
/// data moves by DMA, the IDMAC's region. `HostController<R>` is the polled driver;
/// [`HostController::with_internal_direct_memory_access`] makes a `HostController<R, D>` whose
/// every data phase goes through the IDMAC.
pub struct HostController<R, D = NoDirectMemoryAccess> {
    pub(crate) registers: R,
    queue_offset: u32,
    pub(crate) depth: u32,
    base_hertz: u32,
    hardware_configuration: u32,
    pub(crate) deadlines: Deadlines,
    pub(crate) direct_memory_access: Option<InternalDirectMemoryAccess<D>>,
}

/// The controller's state, and whether its data moves through the IDMAC. The register window is
/// left out: reading a register can change the controller (a read of the FIFO takes a word), and
/// the window need not implement `Debug`.
impl<R, D> core::fmt::Debug for HostController<R, D> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("HostController")
            .field("queue_offset", &self.queue_offset)
            .field("queue_depth_words", &self.depth)
            .field("base_hertz", &self.base_hertz)
            .field("hardware_configuration", &self.hardware_configuration)
            .field("deadlines", &self.deadlines)
            .field("direct_memory_access", &self.direct_memory_access)
            .finish_non_exhaustive()
    }
}

impl<R: RegisterWindowAndClock> HostController<R> {
    /// **Take a controller**, reading its identity and touching nothing.
    ///
    /// `base_hertz` is the rate of the clock the controller divides (the tree's `ciu`, 50 megahertz on
    /// the `VisionFive` 2), and `queue_depth_words` the tree's `fifo-depth` if it has one, in 32-bit
    /// words; without it the depth is read from `FIFOTH`'s reset value, as OpenBSD does. Refuses a
    /// FIFO that is not 32 bits wide, so every depth this driver holds counts 32-bit words.
    ///
    /// # Errors
    ///
    /// [`NewControllerError`] for a 16- or 64-bit FIFO, which hands `registers` back as it was
    /// passed in.
    pub fn new(
        mut registers: R,
        base_hertz: u32,
        queue_depth_words: Option<u32>,
    ) -> Result<(Self, Identity), NewControllerError<R>> {
        let id = Identity {
            version_identification: registers.read(registers::VERSION_IDENTIFICATION_REGISTER),
            hardware_configuration: registers.read(registers::HARDWARE_CONFIGURATION_REGISTER),
            user_identification: registers.read(registers::USER_IDENTIFICATION_REGISTER),
            queue_threshold: registers.read(registers::QUEUE_THRESHOLD_REGISTER),
            card_detect: registers.read(registers::CARD_DETECT_REGISTER),
            host_control: registers.read(registers::CONTROL_REGISTER),
            power_enable: registers.read(registers::POWER_ENABLE_REGISTER),
            clock_divider: registers.read(registers::CLOCK_DIVIDER_REGISTER),
            clock_enable: registers.read(registers::CLOCK_ENABLE_REGISTER),
            card_type: registers.read(registers::CARD_TYPE_REGISTER),
        };
        if registers::queue_width_bytes(id.hardware_configuration) != Some(4) {
            return Err(NewControllerError {
                width_field: (id.hardware_configuration >> 7) & 7,
                registers,
            });
        }
        let depth = match queue_depth_words {
            Some(d) if d > 0 => d,
            _ => registers::queue_threshold_receive_watermark(id.queue_threshold) + 1,
        };
        Ok((
            HostController {
                registers,
                queue_offset: registers::queue_offset(id.version_identification),
                depth,
                base_hertz,
                hardware_configuration: id.hardware_configuration,
                deadlines: Deadlines::default(),
                direct_memory_access: None,
            },
            id,
        ))
    }

    /// **Move every later data phase through the IDMAC**, over a region
    /// [`InternalDirectMemoryAccess::new`] checked. The controller's state carries over: a card
    /// identified by the polled host stays selected.
    #[doc(alias = "idmac")]
    #[must_use]
    pub fn with_internal_direct_memory_access<D: DirectMemoryAccessRegion>(
        self,
        internal_direct_memory_access: InternalDirectMemoryAccess<D>,
    ) -> HostController<R, D> {
        HostController {
            registers: self.registers,
            queue_offset: self.queue_offset,
            depth: self.depth,
            base_hertz: self.base_hertz,
            hardware_configuration: self.hardware_configuration,
            deadlines: self.deadlines,
            direct_memory_access: Some(internal_direct_memory_access),
        }
    }
}

impl<R: RegisterWindowAndClock, D: DirectMemoryAccessRegion> HostController<R, D> {
    /// The window, for a caller that reads or writes a register this driver does not drive, at
    /// an offset the caller names.
    pub fn registers_mut(&mut self) -> &mut R {
        &mut self.registers
    }

    /// **Give the window back.**
    ///
    /// # Dropping and leaking
    ///
    /// If the last transfer could not stop the IDMAC (it reported [`Error::ControlResetStuck`] or
    /// [`Error::BusModeResetStuck`]), this stops it again first. If that clears, the region is
    /// released with the controller. If it does not, the region is leaked (`core::mem::forget`)
    /// rather than released under a controller that may still write it, and the window still
    /// comes back. Dropping the controller does the same without the second stop: a region the
    /// IDMAC may still reach is leaked. Leaking the controller itself leaks the region with it,
    /// which is sound for the same reason: the memory is never handed back, so nothing else can be
    /// given it while the IDMAC runs.
    pub fn into_registers(mut self) -> R {
        if self
            .direct_memory_access
            .as_ref()
            .is_some_and(InternalDirectMemoryAccess::can_controller_reach_region)
            && self.internal_direct_memory_access_stop().is_ok()
            && let Some(engine) = &mut self.direct_memory_access
        {
            engine.mark_stopped();
        }
        self.registers
    }

    /// **Wait for each step at most as long as `deadlines` says**, from the next wait on.
    pub fn set_deadlines(&mut self, deadlines: Deadlines) {
        self.deadlines = deadlines;
    }

    /// **Is a card in the slot?** `CDETECT` read now, bit 0 clear for a card present (active low,
    /// slot 0), the reading [`Identity::card_detect`] took once at [`HostController::new`]. A
    /// removed card otherwise surfaces only as [`Error::NoResponse`] from the next command.
    #[doc(alias = "cdetect")]
    #[must_use]
    pub fn is_card_present(&mut self) -> bool {
        self.registers.read(registers::CARD_DETECT_REGISTER) & 1 == 0
    }

    pub(crate) fn is_condition_met_within<F: FnMut(&mut R) -> bool>(
        &mut self,
        deadline_microseconds: u64,
        mut done: F,
    ) -> bool {
        let start = self.registers.now_microseconds();
        loop {
            if done(&mut self.registers) {
                return true;
            }
            if self.registers.now_microseconds().wrapping_sub(start) > deadline_microseconds {
                return done(&mut self.registers);
            }
        }
    }

    /// **Reset the controller, the FIFO and the DMA interface**, mask every interrupt, clear the
    /// raw status, and leave the bus 1-bit wide with the FIFO thresholds set for polling. On a
    /// controller with an IDMAC, also reset the IDMAC and clear its status, since firmware may hand
    /// the controller over with the IDMAC selected and part-way through a chain. The card clock is
    /// off afterwards; [`HostController::set_clock`] turns it on.
    ///
    /// # Errors
    ///
    /// - [`Error::ControlResetStuck`] if a reset bit in `CONTROL_REGISTER` does not clear.
    /// - [`Error::BusModeResetStuck`] if the IDMAC's reset bit does not clear.
    pub fn reset(&mut self) -> Result<(), Error> {
        self.registers.write(registers::CLOCK_ENABLE_REGISTER, 0);
        let control = self.registers.read(registers::CONTROL_REGISTER)
            & !(registers::CONTROL_USE_INTERNAL_DIRECT_MEMORY_ACCESS_CONTROLLER
                | registers::CONTROL_DIRECT_MEMORY_ACCESS_ENABLE
                | registers::CONTROL_INTERRUPT_ENABLE);
        self.registers.write(
            registers::CONTROL_REGISTER,
            control | registers::CONTROL_ALL_RESETS_MASK,
        );
        if !self.is_condition_met_within(self.deadlines.command_microseconds, |window| {
            window.read(registers::CONTROL_REGISTER) & registers::CONTROL_ALL_RESETS_MASK == 0
        }) {
            return Err(Error::ControlResetStuck {
                last_read: self.registers.read(registers::CONTROL_REGISTER),
            });
        }
        self.reset_internal_direct_memory_access()?;
        self.registers
            .write(registers::INTERRUPT_MASKING_REGISTER, 0);
        self.registers
            .write(registers::RAW_INTERRUPT_STATUS_REGISTER, 0xffff_ffff);
        // Longest response timeout (255 clocks) and data timeout (2^24 - 1 clocks): the deadlines
        // above are the real limit, and these only keep the controller from giving up first.
        self.registers
            .write(registers::TIMEOUT_REGISTER, 0xffff_ffff);
        self.registers.write(registers::CARD_TYPE_REGISTER, 0);
        self.registers.write(
            registers::QUEUE_THRESHOLD_REGISTER,
            registers::queue_threshold_for_programmed_io(self.depth),
        );
        // The card read threshold stays off. It is for bus modes that cannot stop the card clock
        // (HS200, SDR104, HS400), which this driver does not run, and it may not exceed the FIFO:
        // OpenBSD's one block, 512 bytes, against the VisionFive 2's 128-byte FIFO overran the first read.
        // Written rather than assumed, since firmware may have set it. Before release 2.40a the
        // offset is the data FIFO, and a write there would be a word of data.
        if self.queue_offset != registers::CARD_THRESHOLD_CONTROL_REGISTER {
            self.registers
                .write(registers::CARD_THRESHOLD_CONTROL_REGISTER, 0);
        }
        Ok(())
    }

    /// The IDMAC's software reset, and its status cleared, on a controller that has one (`HCON`
    /// names no external DMA interface). `BUS_MODE_REGISTER` sits at the same offset for 32- and
    /// 64-bit addressing; `IDSTS` moves up one word with 64-bit addressing, and is cleared where it is.
    fn reset_internal_direct_memory_access(&mut self) -> Result<(), Error> {
        if registers::direct_memory_access_interface(self.hardware_configuration) != 0 {
            return Ok(());
        }
        self.registers.write(
            registers::BUS_MODE_REGISTER,
            registers::BUS_MODE_SOFTWARE_RESET,
        );
        if !self.is_condition_met_within(self.deadlines.command_microseconds, |window| {
            window.read(registers::BUS_MODE_REGISTER) & registers::BUS_MODE_SOFTWARE_RESET == 0
        }) {
            return Err(Error::BusModeResetStuck {
                last_read: self.registers.read(registers::BUS_MODE_REGISTER),
            });
        }
        let status_register =
            if registers::uses_64_bit_direct_memory_access(self.hardware_configuration) {
                registers::INTERNAL_DIRECT_MEMORY_ACCESS_STATUS_64_BIT_ADDRESSING_REGISTER
            } else {
                registers::INTERNAL_DIRECT_MEMORY_ACCESS_STATUS_REGISTER
            };
        self.registers.write(
            status_register,
            registers::INTERNAL_DIRECT_MEMORY_ACCESS_STATUS_ALL_MASK,
        );
        Ok(())
    }

    /// Power slot 0. The JH7110 ties the card supply on the board, so on the `VisionFive` 2 this bit is what
    /// U-Boot already set; written anyway, because a controller fresh from reset may not have it.
    pub(crate) fn power_on(&mut self) {
        self.registers.write(registers::POWER_ENABLE_REGISTER, 1);
    }

    fn update_clock(&mut self) -> Result<(), Error> {
        self.registers
            .write(registers::COMMAND_REGISTER, UPDATE_CLOCK);
        if self.is_condition_met_within(self.deadlines.command_microseconds, |window| {
            window.read(registers::COMMAND_REGISTER) & registers::COMMAND_START == 0
        }) {
            Ok(())
        } else {
            Err(Error::ClockUpdate)
        }
    }

    /// **Run the card clock at no more than `hertz`**, returning the rate it actually runs at.
    /// OpenBSD's sequence: clock off, divider, update; clock on, update. Low-power gating is on,
    /// since nothing here is an `SDIO` card.
    ///
    /// # Errors
    ///
    /// [`Error::ClockUpdate`] if the controller does not take either update. A target no divider
    /// reaches runs at the slowest the controller has.
    pub fn set_clock(&mut self, hertz: u32) -> Result<u32, Error> {
        let divider = clock_divider(self.base_hertz, hertz).unwrap_or(255);
        self.registers.write(registers::CLOCK_ENABLE_REGISTER, 0);
        self.registers.write(registers::CLOCK_SOURCE_REGISTER, 0);
        self.registers
            .write(registers::CLOCK_DIVIDER_REGISTER, u32::from(divider));
        self.update_clock()?;
        self.registers.write(
            registers::CLOCK_ENABLE_REGISTER,
            registers::CLOCK_ENABLE_CARD_CLOCK | registers::CLOCK_ENABLE_CARD_CLOCK_LOW_POWER,
        );
        self.update_clock()?;
        Ok(card_clock_hertz(self.base_hertz, divider))
    }

    /// Set the bus width the controller drives: 1, 4 or 8. Anything else is 1.
    pub(crate) fn set_bus_width(&mut self, width: u8) {
        let card_type = match width {
            4 => registers::CARD_TYPE_4_BIT_BUS,
            8 => registers::CARD_TYPE_8_BIT_BUS,
            _ => 0,
        };
        self.registers
            .write(registers::CARD_TYPE_REGISTER, card_type);
    }

    /// **Wait until the card releases `DAT0`**, after an R1b command or a write.
    ///
    /// # Errors
    ///
    /// `busy` past [`Deadlines::busy_microseconds`].
    pub(crate) fn wait_not_busy(&mut self, busy: Error) -> Result<(), Error> {
        if self.is_condition_met_within(self.deadlines.busy_microseconds, |window| {
            window.read(registers::STATUS_REGISTER) & registers::STATUS_DATA_BUSY == 0
        }) {
            Ok(())
        } else {
            Err(busy)
        }
    }

    /// Send `command`, its data phase prepared first; a chain at the bus address
    /// `internal_direct_memory_access_chain` arms the IDMAC on it between the FIFO reset and the
    /// command.
    pub(crate) fn issue(
        &mut self,
        command: &Command,
        internal_direct_memory_access_chain: Option<u32>,
    ) -> Result<[u32; 4], Error> {
        self.wait_not_busy(Error::BusyBeforeCommand {
            command: command.index,
        })?;
        if let Some(d) = command.data {
            self.registers
                .write(registers::BYTE_COUNT_REGISTER, d.total_bytes());
            self.registers
                .write(registers::BLOCK_SIZE_BYTES_REGISTER, d.block_bytes);
            self.reset_queue()?;
            if let Some(chain) = internal_direct_memory_access_chain {
                self.internal_direct_memory_access_start(chain)?;
            }
        }
        self.start_command(command)
    }

    /// Reset the FIFO and wait for the bit to clear.
    fn reset_queue(&mut self) -> Result<(), Error> {
        let control = self.registers.read(registers::CONTROL_REGISTER);
        self.registers.write(
            registers::CONTROL_REGISTER,
            control | registers::CONTROL_QUEUE_RESET,
        );
        if !self.is_condition_met_within(self.deadlines.command_microseconds, |window| {
            window.read(registers::CONTROL_REGISTER) & registers::CONTROL_QUEUE_RESET == 0
        }) {
            return Err(Error::ControlResetStuck {
                last_read: self.registers.read(registers::CONTROL_REGISTER),
            });
        }
        Ok(())
    }

    /// Write `command` to the controller and wait for its answer, with no wait on `DAT0` first.
    fn start_command(&mut self, command: &Command) -> Result<[u32; 4], Error> {
        self.registers.write(
            registers::RAW_INTERRUPT_STATUS_REGISTER,
            registers::RAW_INTERRUPT_ALL_MASK,
        );
        self.registers
            .write(registers::COMMAND_ARGUMENT_REGISTER, command.argument);
        self.registers
            .write(registers::COMMAND_REGISTER, command.register_word());
        if !self.is_condition_met_within(self.deadlines.command_microseconds, |window| {
            window.read(registers::COMMAND_REGISTER) & registers::COMMAND_START == 0
        }) {
            return Err(Error::CommandNotTaken {
                command: command.index,
            });
        }
        let mut status = 0;
        if !self.is_condition_met_within(self.deadlines.command_microseconds, |window| {
            status = window.read(registers::RAW_INTERRUPT_STATUS_REGISTER);
            status & registers::RAW_INTERRUPT_COMMAND_DONE != 0
        }) {
            return Err(Error::CommandTimeout {
                command: command.index,
                status,
            });
        }
        if status & registers::RAW_INTERRUPT_RESPONSE_TIMEOUT != 0 {
            return Err(Error::NoResponse {
                command: command.index,
            });
        }
        if status
            & (registers::RAW_INTERRUPT_RESPONSE_CRC_ERROR
                | registers::RAW_INTERRUPT_RESPONSE_ERROR)
            != 0
        {
            return Err(Error::BadResponse {
                command: command.index,
                status,
            });
        }
        Ok(if command.response.is_long() {
            [
                self.registers.read(registers::RESPONSE_0_REGISTER),
                self.registers.read(registers::RESPONSE_1_REGISTER),
                self.registers.read(registers::RESPONSE_2_REGISTER),
                self.registers.read(registers::RESPONSE_3_REGISTER),
            ]
        } else {
            [self.registers.read(registers::RESPONSE_0_REGISTER), 0, 0, 0]
        })
    }

    /// **Send a command with no data phase** and return its response, short responses in word 0.
    ///
    /// # Errors
    ///
    /// - [`Error::UnexpectedDataPhase`] if `command` has a data phase, before anything is sent.
    /// - [`Error::BusyBeforeCommand`] if the card holds `DAT0` busy past the deadline before the
    ///   command.
    /// - [`Error::CommandNotTaken`], [`Error::CommandTimeout`], [`Error::NoResponse`] or
    ///   [`Error::BadResponse`] from the command phase.
    pub fn send_command(&mut self, command: &Command) -> Result<[u32; 4], Error> {
        if command.data.is_some() {
            return Err(Error::UnexpectedDataPhase {
                command: command.index,
            });
        }
        self.issue(command, None)
    }

    /// **Send a command whose data phase reads into `buffer`.** `buffer` must be exactly the
    /// command's byte count, and a whole number of words; through the IDMAC, no more than its
    /// capacity.
    ///
    /// # Errors
    ///
    /// Before anything is sent:
    ///
    /// - [`Error::NoDataPhase`] if `command` has no data phase.
    /// - [`Error::WrongDirection`] if it is a write command.
    /// - [`Error::BufferLength`] if `buffer` is not the length of its data phase.
    /// - [`Error::PartialWord`] if the data phase is not a whole number of words.
    /// - [`Error::RegionTooSmall`], through the IDMAC, if the data phase is larger than the
    ///   region's data pages.
    ///
    /// Then, before the command:
    ///
    /// - [`Error::BusyBeforeCommand`] if the card holds `DAT0` busy past the deadline.
    /// - [`Error::ControlResetStuck`] if the FIFO's reset does not clear.
    /// - [`Error::BusModeResetStuck`], through the IDMAC, if its reset does not clear when it is
    ///   armed.
    ///
    /// Then [`Error::CommandNotTaken`], [`Error::CommandTimeout`], [`Error::NoResponse`] or
    /// [`Error::BadResponse`] from the command phase; [`Error::Data`], [`Error::DataTimeout`] or
    /// [`Error::DirectMemoryAccess`] from the data phase; and, through the IDMAC,
    /// [`Error::ControlResetStuck`] or [`Error::BusModeResetStuck`] if stopping it afterwards does
    /// not clear. After a data-phase error on a multi-block command, the card has been sent
    /// `CMD12`, so it is back in the transfer state for the next command.
    pub fn read_data(&mut self, command: &Command, buffer: &mut [u8]) -> Result<[u32; 4], Error> {
        let result = self.read_data_phase(command, buffer);
        self.stopped_after_failure(command, result)
    }

    /// [`HostController::read_data`] up to the end of its data phase, with no stop after a
    /// failure.
    fn read_data_phase(&mut self, command: &Command, buffer: &mut [u8]) -> Result<[u32; 4], Error> {
        let d = data_phase(command, false, buffer.len())?;
        if let Some(result) = self.with_engine(|host, engine| {
            if d.total_bytes() > engine.capacity() {
                return Err(Error::RegionTooSmall {
                    command: command.index,
                    data_bytes: d.total_bytes(),
                    capacity_bytes: engine.capacity(),
                });
            }
            let response =
                host.internal_direct_memory_access_transfer(engine, command, d.total_bytes())?;
            engine.region().read_bytes(PAGE_BYTES, buffer);
            Ok(response)
        }) {
            return result;
        }
        let response = self.issue(command, None)?;
        let mut done = 0usize;
        while done < buffer.len() {
            let (status, raw_interrupt_status) = self.wait_queue(
                command.index,
                registers::RAW_INTERRUPT_RECEIVE_QUEUE_DATA_REQUEST,
                (buffer.len() - done) as u32,
            )?;
            let n = queue_step(status, self.depth, false, (buffer.len() - done) as u32) as usize;
            for chunk in buffer[done..done + n].as_chunks_mut::<4>().0 {
                *chunk = self.registers.read(self.queue_offset).to_le_bytes();
            }
            done += n;
            self.registers.write(
                registers::RAW_INTERRUPT_STATUS_REGISTER,
                raw_interrupt_status & registers::RAW_INTERRUPT_RECEIVE_QUEUE_DATA_REQUEST,
            );
        }
        self.finish(command)?;
        Ok(response)
    }

    /// **Send a command whose data phase writes `buffer`.** The same size rules as
    /// [`HostController::read_data`].
    ///
    /// # Errors
    ///
    /// As [`HostController::read_data`], except that [`Error::WrongDirection`] means `command` is a
    /// read command; and after the data phase, [`Error::BusyAfterCommand`] if the card holds `DAT0`
    /// busy past the deadline while it programs the data.
    pub fn write_data(&mut self, command: &Command, buffer: &[u8]) -> Result<[u32; 4], Error> {
        let result = self.write_data_phase(command, buffer);
        self.stopped_after_failure(command, result)
    }

    /// [`HostController::write_data`] up to the end of its data phase and the card's busy, with no
    /// stop after a failure.
    fn write_data_phase(&mut self, command: &Command, buffer: &[u8]) -> Result<[u32; 4], Error> {
        let d = data_phase(command, true, buffer.len())?;
        if let Some(result) = self.with_engine(|host, engine| {
            if d.total_bytes() > engine.capacity() {
                return Err(Error::RegionTooSmall {
                    command: command.index,
                    data_bytes: d.total_bytes(),
                    capacity_bytes: engine.capacity(),
                });
            }
            engine.region_mut().write_bytes(PAGE_BYTES, buffer);
            let response =
                host.internal_direct_memory_access_transfer(engine, command, d.total_bytes())?;
            host.wait_not_busy(Error::BusyAfterCommand {
                command: command.index,
            })?;
            Ok(response)
        }) {
            return result;
        }
        let response = self.issue(command, None)?;
        let mut done = 0usize;
        while done < buffer.len() {
            let (status, raw_interrupt_status) = self.wait_queue(
                command.index,
                registers::RAW_INTERRUPT_TRANSMIT_QUEUE_DATA_REQUEST,
                (buffer.len() - done) as u32,
            )?;
            let n = queue_step(status, self.depth, true, (buffer.len() - done) as u32) as usize;
            for chunk in buffer[done..done + n].as_chunks::<4>().0 {
                let w = u32::from_le_bytes(*chunk);
                self.registers.write(self.queue_offset, w);
            }
            done += n;
            self.registers.write(
                registers::RAW_INTERRUPT_STATUS_REGISTER,
                raw_interrupt_status & registers::RAW_INTERRUPT_TRANSMIT_QUEUE_DATA_REQUEST,
            );
        }
        self.finish(command)?;
        self.wait_not_busy(Error::BusyAfterCommand {
            command: command.index,
        })?;
        Ok(response)
    }

    /// Wait for the FIFO to want service (`want`) or the transfer to end; a data error ends it.
    /// Returns `STATUS_REGISTER` and `RINTSTS` once there is something to move.
    fn wait_queue(&mut self, index: u8, want: u32, owed: u32) -> Result<(u32, u32), Error> {
        let mut raw_interrupt_status = 0;
        let mut status = 0;
        let depth = self.depth;
        let write = want == registers::RAW_INTERRUPT_TRANSMIT_QUEUE_DATA_REQUEST;
        let ok = self.is_condition_met_within(self.deadlines.data_microseconds, |window| {
            raw_interrupt_status = window.read(registers::RAW_INTERRUPT_STATUS_REGISTER);
            if raw_interrupt_status
                & (registers::RAW_INTERRUPT_DATA_ERROR_MASK
                    | registers::RAW_INTERRUPT_DATA_TIMEOUT_MASK)
                != 0
            {
                return true;
            }
            status = window.read(registers::STATUS_REGISTER);
            // Something to move: the controller's request, or (at the tail of a read, below the
            // watermark) words sitting in the FIFO after the transfer is over.
            raw_interrupt_status & want != 0 && queue_step(status, depth, write, owed) > 0
                || raw_interrupt_status & registers::RAW_INTERRUPT_DATA_TRANSFER_OVER != 0
                    && queue_step(status, depth, write, owed) > 0
        });
        data_phase_failure(index, raw_interrupt_status, owed)?;
        if !ok {
            return Err(Error::DataTimeout {
                command: index,
                status: raw_interrupt_status,
                bytes_owed: owed,
            });
        }
        Ok((status, raw_interrupt_status))
    }

    /// Wait for data-transfer-over, and for the automatic `CMD12` after a multi-block transfer.
    fn finish(&mut self, command: &Command) -> Result<(), Error> {
        let mut raw_interrupt_status = 0;
        let want = match command.data {
            Some(d) if d.blocks > 1 => {
                registers::RAW_INTERRUPT_DATA_TRANSFER_OVER
                    | registers::RAW_INTERRUPT_AUTOMATIC_COMMAND_DONE
            }
            _ => registers::RAW_INTERRUPT_DATA_TRANSFER_OVER,
        };
        let ok = self.is_condition_met_within(self.deadlines.data_microseconds, |window| {
            raw_interrupt_status = window.read(registers::RAW_INTERRUPT_STATUS_REGISTER);
            raw_interrupt_status & want == want
                || raw_interrupt_status
                    & (registers::RAW_INTERRUPT_DATA_ERROR_MASK
                        | registers::RAW_INTERRUPT_DATA_TIMEOUT_MASK)
                    != 0
        });
        data_phase_failure(command.index, raw_interrupt_status, 0)?;
        if !ok {
            return Err(Error::DataTimeout {
                command: command.index,
                status: raw_interrupt_status,
                bytes_owed: 0,
            });
        }
        Ok(())
    }

    /// **Return `result`, first stopping the card if a multi-block data phase failed.** A card
    /// whose `CMD18` or `CMD25` ends in an error stays in its sending or receiving state, and
    /// answers nothing but `CMD12` and `CMD13` there, until it is stopped. The controller sends the
    /// automatic `CMD12` only after a data phase it finished, so when `RINTSTS` shows no automatic
    /// command done, the driver sends `CMD12` itself, waits for `DAT0`, and resets the FIFO. What
    /// the stop answers changes nothing: the error returned is the data phase's.
    pub(crate) fn stopped_after_failure(
        &mut self,
        command: &Command,
        result: Result<[u32; 4], Error>,
    ) -> Result<[u32; 4], Error> {
        let is_multiple_block = matches!(command.data, Some(d) if d.blocks > 1);
        if is_multiple_block
            && matches!(
                result,
                Err(Error::Data { .. }
                    | Error::DataTimeout { .. }
                    | Error::DirectMemoryAccess { .. })
            )
            && self
                .registers
                .read(registers::RAW_INTERRUPT_STATUS_REGISTER)
                & registers::RAW_INTERRUPT_AUTOMATIC_COMMAND_DONE
                == 0
        {
            let _ = self.start_command(&Command::new(STOP_TRANSMISSION, 0, Response::R1b));
            let _ = self.wait_not_busy(Error::BusyAfterCommand {
                command: STOP_TRANSMISSION,
            });
            let _ = self.reset_queue();
        }
        result
    }
}

/// **The data phase of `command`, checked against a buffer of `buffer_bytes`** moving the data
/// `is_write` says, before anything is sent. Each refusal names its own cause.
fn data_phase(command: &Command, is_write: bool, buffer_bytes: usize) -> Result<Data, Error> {
    let command_index = command.index;
    let Some(d) = command.data else {
        return Err(Error::NoDataPhase {
            command: command_index,
        });
    };
    if d.is_write != is_write {
        return Err(Error::WrongDirection {
            command: command_index,
        });
    }
    if buffer_bytes as u64 != u64::from(d.total_bytes()) {
        return Err(Error::BufferLength {
            command: command_index,
            data_bytes: d.total_bytes(),
            buffer_bytes,
        });
    }
    if !d.total_bytes().is_multiple_of(4) {
        return Err(Error::PartialWord {
            command: command_index,
            data_bytes: d.total_bytes(),
        });
    }
    Ok(d)
}

/// The error a data phase's `RINTSTS` reports, if any: [`Error::Data`] for a CRC, start-bit,
/// end-bit, FIFO or locked-write error, which wins over [`Error::DataTimeout`] for the read data
/// timeout and the host timeout (`DRTO`, `HTO`).
fn data_phase_failure(index: u8, raw_interrupt_status: u32, owed: u32) -> Result<(), Error> {
    if raw_interrupt_status & registers::RAW_INTERRUPT_DATA_ERROR_MASK != 0 {
        Err(Error::Data {
            command: index,
            status: raw_interrupt_status,
        })
    } else if raw_interrupt_status & registers::RAW_INTERRUPT_DATA_TIMEOUT_MASK != 0 {
        Err(Error::DataTimeout {
            command: index,
            status: raw_interrupt_status,
            bytes_owed: owed,
        })
    } else {
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use std::vec;

    use super::*;

    /// Each getter reads its own register, so no two are crossed and none reads a constant.
    #[test]
    fn an_identity_reads_back_each_register_it_holds() {
        let identity = Identity {
            version_identification: 0x5342_270a,
            hardware_configuration: 0x0c4c_4c81,
            user_identification: 0x0700_0003,
            queue_threshold: 0x0020_0010,
            card_detect: 0x0000_0002,
            host_control: 0x0200_0010,
            power_enable: 0x0000_0003,
            clock_divider: 0x0000_003f,
            clock_enable: 0x0001_0001,
            card_type: 0x0001_0000,
        };
        let read = [
            identity.version_identification(),
            identity.hardware_configuration(),
            identity.user_identification(),
            identity.queue_threshold(),
            identity.card_detect(),
            identity.host_control(),
            identity.power_enable(),
            identity.clock_divider(),
            identity.clock_enable(),
            identity.card_type(),
        ];
        assert_eq!(
            read,
            [
                0x5342_270a,
                0x0c4c_4c81,
                0x0700_0003,
                0x0020_0010,
                0x0000_0002,
                0x0200_0010,
                0x0000_0003,
                0x0000_003f,
                0x0001_0001,
                0x0001_0000,
            ]
        );
    }

    /// The `VisionFive` 2's controllers run from 50 megahertz (`assigned-clock-rates` in mainline
    /// and the vendor branch head).
    #[test]
    fn the_identification_and_transfer_dividers_from_50_megahertz() {
        let d = clock_divider(50_000_000, 400_000).unwrap();
        assert_eq!(d, 63);
        assert!(card_clock_hertz(50_000_000, d) <= 400_000);
        assert_eq!(clock_divider(50_000_000, 50_000_000), Some(0));
        assert_eq!(clock_divider(50_000_000, 25_000_000), Some(1));
    }

    #[test]
    fn the_divider_never_runs_the_card_faster_than_asked() {
        for base in [24_000_000u32, 50_000_000, 100_000_000, 200_000_000] {
            for target in [100_000u32, 400_000, 12_500_000, 25_000_000, 52_000_000] {
                if let Some(d) = clock_divider(base, target) {
                    assert!(card_clock_hertz(base, d) <= target, "{base} {target} {d}");
                }
            }
        }
        // Every target the card could be asked for, at the base the VisionFive 2 runs: exhaustive rather
        // than a Kani harness, because two symbolic 32-bit divisions ran past twelve minutes
        // without finishing on 2026-10-06 and the domain that matters here is fifty million.
        // Under Miri the fifty million take over two hours, so it strides by 9,973 (prime) and
        // adds the edges: the slowest rate the field reaches and the base itself.
        let base = 50_000_000;
        let stride = if cfg!(miri) { 9_973 } else { 1 };
        let targets = (1..=base)
            .step_by(stride)
            .chain(97_000..=99_000)
            .chain(base - 1_000..=base);
        for target in targets {
            if let Some(d) = clock_divider(base, target) {
                assert!(card_clock_hertz(base, d) <= target, "{target} {d}");
                // And it is the fastest that does not exceed: one divider less would, in exact
                // arithmetic (the rate itself is floored, so compare the products).
                if d > 1 {
                    assert!(2 * u64::from(d - 1) * u64::from(target) < u64::from(base));
                }
            }
        }
        // The widest divider the field holds is 255 itself: 51 MHz to 100 kHz needs exactly it.
        assert_eq!(clock_divider(51_000_000, 100_000), Some(255));
        // 50 MHz cannot be divided below 98 kHz.
        assert_eq!(clock_divider(50_000_000, 90_000), None);
        assert_eq!(clock_divider(50_000_000, 0), None);
    }

    #[test]
    fn a_queue_step_moves_what_is_there_and_never_more_than_is_owed() {
        let filled = |n: u32| n << 17;
        assert_eq!(queue_step(filled(8), 32, false, 4096), 32);
        assert_eq!(queue_step(filled(8), 32, true, 4096), 96);
        assert_eq!(queue_step(filled(8), 32, false, 12), 12);
        // A count above the depth (a confused STATUS) cannot overrun a write.
        assert_eq!(queue_step(filled(0x1fff), 32, true, 4096), 0);
        assert_eq!(queue_step(filled(0x1fff), 32, false, 4096), 128);
    }

    // The sequences below run against `simulator`, which models the contract and, through its knobs, the
    // ways silicon can break it: a reset or a clock update that never completes, an answer that
    // takes time on the wire, a card that stalls or ends a transfer early, a confused `STATUS_REGISTER`.

    use std::sync::mpsc;
    use std::time::Duration;
    use std::vec::Vec;

    use crate::command::{Command, Data, Response, SEND_INTERFACE_CONDITION, WRITE_BLOCK};
    use crate::sd::{self, BlockTransferError};
    use crate::simulator::{CardKind, Fault, SimulatedHostController};

    fn take(simulator: SimulatedHostController) -> HostController<SimulatedHostController> {
        let depth = u32::try_from(simulator.queue_depth_words()).unwrap();
        HostController::new(simulator, 50_000_000, Some(depth))
            .unwrap()
            .0
    }

    /// Runs `f` on a worker and fails if it has not returned in ten seconds. A wait whose deadline
    /// never fires spins forever, and this turns that into a named failure rather than a hung test.
    fn within_ten_seconds<T: Send + 'static>(f: impl FnOnce() -> T + Send + 'static) -> T {
        let (sender, receiver) = mpsc::channel();
        std::thread::spawn(move || {
            let _ = sender.send(f());
        });
        receiver
            .recv_timeout(Duration::from_secs(10))
            .expect("the driver neither returned nor gave up: a deadline never fired")
    }

    /// Each register the firmware left lands in its own named field of the identity.
    #[test]
    fn the_identity_names_each_register_the_firmware_left() {
        let mut simulator = SimulatedHostController::new(CardKind::Empty, 1, 32);
        for (offset, value) in [
            (registers::CONTROL_REGISTER, 0x0200_0010),
            (registers::POWER_ENABLE_REGISTER, 0x1),
            (registers::CLOCK_DIVIDER_REGISTER, 0x3f),
            (registers::CLOCK_ENABLE_REGISTER, 0x1_0001),
            (registers::CARD_TYPE_REGISTER, 0x1),
        ] {
            simulator.write(offset, value);
        }
        let (_, id) = HostController::new(simulator, 50_000_000, Some(32)).unwrap();
        assert_eq!(id.host_control, 0x0200_0010);
        assert_eq!(id.power_enable, 0x1);
        assert_eq!(id.clock_divider, 0x3f);
        assert_eq!(id.clock_enable, 0x1_0001);
        assert_eq!(id.card_type, 0x1);
    }

    #[test]
    fn reset_clears_the_enables_keeps_other_bits_and_asks_for_all_three_resets() {
        let mut h = take(SimulatedHostController::new(CardKind::Empty, 1, 32));
        // Firmware left the DMA and interrupt enables on, bit 8, which is not the driver's, and a
        // card read threshold.
        let firmware = registers::CONTROL_USE_INTERNAL_DIRECT_MEMORY_ACCESS_CONTROLLER
            | registers::CONTROL_DIRECT_MEMORY_ACCESS_ENABLE
            | registers::CONTROL_INTERRUPT_ENABLE
            | 1 << 8;
        h.registers_mut()
            .write(registers::CONTROL_REGISTER, firmware);
        h.registers_mut().write(
            registers::CARD_THRESHOLD_CONTROL_REGISTER,
            512 << 16 | registers::CARD_THRESHOLD_CONTROL_READ_THRESHOLD_ENABLE,
        );
        h.registers_mut().writes.clear();
        h.reset().unwrap();
        assert_eq!(
            h.registers_mut().writes,
            [
                (registers::CLOCK_ENABLE_REGISTER, 0),
                (
                    registers::CONTROL_REGISTER,
                    1 << 8 | registers::CONTROL_ALL_RESETS_MASK
                ),
                (
                    registers::BUS_MODE_REGISTER,
                    registers::BUS_MODE_SOFTWARE_RESET
                ),
                (
                    registers::INTERNAL_DIRECT_MEMORY_ACCESS_STATUS_REGISTER,
                    registers::INTERNAL_DIRECT_MEMORY_ACCESS_STATUS_ALL_MASK
                ),
                (registers::INTERRUPT_MASKING_REGISTER, 0),
                (registers::RAW_INTERRUPT_STATUS_REGISTER, 0xffff_ffff),
                (registers::TIMEOUT_REGISTER, 0xffff_ffff),
                (registers::CARD_TYPE_REGISTER, 0),
                (
                    registers::QUEUE_THRESHOLD_REGISTER,
                    registers::queue_threshold_for_programmed_io(32)
                ),
                (registers::CARD_THRESHOLD_CONTROL_REGISTER, 0),
            ]
        );
        // A FIFO reset still in flight when the driver starts is asked for again, not toggled off.
        let mut h = take(SimulatedHostController::new(CardKind::Empty, 1, 32));
        h.registers_mut()
            .write(registers::CONTROL_REGISTER, registers::CONTROL_QUEUE_RESET);
        h.registers_mut().writes.clear();
        h.reset().unwrap();
        assert_eq!(
            h.registers_mut().writes[1],
            (
                registers::CONTROL_REGISTER,
                registers::CONTROL_ALL_RESETS_MASK
            )
        );
    }

    #[test]
    fn a_reset_that_never_clears_is_reported_with_the_word_read() {
        let mut simulator = SimulatedHostController::new(CardKind::Empty, 1, 32);
        simulator.reset_stuck = true;
        let mut h = take(simulator);
        assert_eq!(
            h.reset(),
            Err(Error::ControlResetStuck {
                last_read: registers::CONTROL_ALL_RESETS_MASK
            })
        );
    }

    #[test]
    fn power_and_bus_width_land_in_their_registers() {
        let mut h = take(SimulatedHostController::new(CardKind::Empty, 1, 32));
        h.power_on();
        assert_eq!(h.registers_mut().peek(registers::POWER_ENABLE_REGISTER), 1);
        for (width, card_type) in [
            (4, registers::CARD_TYPE_4_BIT_BUS),
            (8, registers::CARD_TYPE_8_BIT_BUS),
            (1, 0),
            (2, 0),
        ] {
            h.set_bus_width(width);
            assert_eq!(
                h.registers_mut().peek(registers::CARD_TYPE_REGISTER),
                card_type,
                "width {width}"
            );
        }
    }

    #[test]
    fn a_clock_update_the_controller_never_takes_is_an_error() {
        let mut simulator = SimulatedHostController::new(CardKind::Empty, 1, 32);
        simulator.clock_stuck = true;
        let mut h = take(simulator);
        assert_eq!(h.set_clock(400_000), Err(Error::ClockUpdate));
    }

    /// A reading that lands exactly on the deadline is still inside it: the wait checks once more
    /// before it gives up, and only a reading past the deadline ends it.
    #[test]
    fn a_reading_exactly_at_the_deadline_is_still_inside_it() {
        let mut h = take(SimulatedHostController::new(CardKind::Empty, 1, 32));
        let deadline_microseconds = 10;
        let mut checks = 0;
        let met = h.is_condition_met_within(deadline_microseconds, |_| {
            checks += 1;
            checks == deadline_microseconds + 2
        });
        assert!(met);
        assert_eq!(checks, deadline_microseconds + 2);
    }

    /// A clock that advances seven microseconds a read never lands on the deadline exactly, as a
    /// real one need not, so the give-up test has to be a comparison past it.
    #[test]
    #[cfg_attr(
        miri,
        ignore = "a ten-second wall-clock watchdog; the interpreted spin to the simulated deadline outlasts it"
    )]
    fn a_card_busy_forever_is_reported_once_the_deadline_has_passed() {
        let mut simulator = SimulatedHostController::new(CardKind::Empty, 1, 32);
        simulator.busy_forever = true;
        simulator.clock_step = 7;
        assert_ne!(BUSY_DEADLINE_MICROSECONDS % 7, 0);
        let mut h = take(simulator);
        assert_eq!(
            within_ten_seconds(move || h.wait_not_busy(Error::BusyAfterCommand { command: 24 })),
            Err(Error::BusyAfterCommand { command: 24 })
        );
    }

    /// On silicon a command takes time on the wire, so `CD` and the response words land some polls
    /// after the write to `CMD`. The driver must wait for `CD` before it reads either.
    #[test]
    fn the_response_is_read_only_once_the_command_is_done() {
        let mut simulator = SimulatedHostController::new(CardKind::SdHighCapacity, 2048, 32);
        simulator.late_answer = 3;
        let mut h = take(simulator);
        h.send_command(&Command::new(0, 0, Response::None)).unwrap();
        let echo = h
            .send_command(&Command::new(SEND_INTERFACE_CONDITION, 0x1aa, Response::R7))
            .unwrap();
        assert_eq!(echo[0] & 0xfff, 0x1aa);
        let mut simulator = SimulatedHostController::new(CardKind::Empty, 1, 32);
        simulator.late_answer = 3;
        let mut h = take(simulator);
        assert_eq!(
            h.send_command(&Command::new(SEND_INTERFACE_CONDITION, 0x1aa, Response::R7)),
            Err(Error::NoResponse {
                command: SEND_INTERFACE_CONDITION
            })
        );
    }

    #[test]
    fn a_response_crc_error_is_a_bad_response() {
        let mut simulator = SimulatedHostController::new(CardKind::SdHighCapacity, 2048, 32);
        simulator.faults = vec![(SEND_INTERFACE_CONDITION, 0, Fault::BadCrc)];
        let mut h = take(simulator);
        h.send_command(&Command::new(0, 0, Response::None)).unwrap();
        assert!(matches!(
            h.send_command(&Command::new(SEND_INTERFACE_CONDITION, 0x1aa, Response::R7)),
            Err(Error::BadResponse { command: SEND_INTERFACE_CONDITION, status: s }) if s & registers::RAW_INTERRUPT_RESPONSE_CRC_ERROR != 0
        ));
    }

    /// Before a data command the FIFO is reset and the reset waited for, and the card read
    /// threshold is left off: a 512-byte one in the `VisionFive` 2's 32-word FIFO is what overran its first
    /// read. Bit 8 of `CONTROL_REGISTER`, left by firmware, makes a wait that tested anything but the reset
    /// bits never finish.
    #[test]
    fn a_data_command_resets_the_queue_and_leaves_the_threshold_off() {
        let mut h = take(SimulatedHostController::new(
            CardKind::SdHighCapacity,
            2048,
            32,
        ));
        h.registers_mut().write(registers::CONTROL_REGISTER, 1 << 8);
        let card = sd::identify(&mut h, sd::BusWidth::Four).unwrap();
        h.registers_mut().writes.clear();
        let mut block = [0u8; 512];
        sd::read_blocks(&mut h, &card, 1, block.as_chunks_mut().0).unwrap();
        let read = core::mem::take(&mut h.registers_mut().writes);
        assert!(
            !read
                .iter()
                .any(|&(o, _)| o == registers::CARD_THRESHOLD_CONTROL_REGISTER)
        );
        assert!(read.contains(&(
            registers::CONTROL_REGISTER,
            1 << 8 | registers::CONTROL_QUEUE_RESET
        )));
        sd::write_blocks(&mut h, &card, 1, block.as_chunks().0).unwrap();
        let write = &h.registers_mut().writes;
        assert!(
            !write
                .iter()
                .any(|&(o, _)| o == registers::CARD_THRESHOLD_CONTROL_REGISTER)
        );
        assert!(write.contains(&(
            registers::CONTROL_REGISTER,
            1 << 8 | registers::CONTROL_QUEUE_RESET
        )));
        // A FIFO reset that never clears stops the command before it is sent.
        h.registers_mut().reset_stuck = true;
        assert!(matches!(
            sd::read_blocks(&mut h, &card, 1, block.as_chunks_mut().0),
            Err(BlockTransferError::Host(Error::ControlResetStuck { .. }))
        ));
    }

    /// A reset bit already set when a data command starts (left by firmware, or by an earlier
    /// reset not yet cleared) must still be written set: the driver sets the bit, it does not
    /// toggle it.
    #[test]
    fn a_queue_reset_bit_already_set_is_written_set() {
        let mut h = take(SimulatedHostController::new(
            CardKind::SdHighCapacity,
            2048,
            32,
        ));
        let card = sd::identify(&mut h, sd::BusWidth::Four).unwrap();
        h.registers_mut()
            .write(registers::CONTROL_REGISTER, registers::CONTROL_QUEUE_RESET);
        h.registers_mut().writes.clear();
        let mut block = [0u8; 512];
        sd::read_blocks(&mut h, &card, 1, block.as_chunks_mut().0).unwrap();
        let read = &h.registers_mut().writes;
        assert!(read.contains(&(registers::CONTROL_REGISTER, registers::CONTROL_QUEUE_RESET)));
    }

    /// The size and direction checks come before anything is sent, so an empty slot (which would
    /// answer `NoResponse` to anything sent) shows that nothing was.
    #[test]
    fn a_buffer_or_direction_that_does_not_match_the_command_is_refused_unsent() {
        let mut h = take(SimulatedHostController::new(CardKind::Empty, 1, 32));
        let one = |write| Data {
            block_bytes: 512,
            blocks: 1,
            is_write: write,
        };
        let read = Command::with_data(17, 0, Response::R1, one(false));
        let write = Command::with_data(WRITE_BLOCK, 0, Response::R1, one(true));
        let mut buffer = [0u8; 1024];
        assert_eq!(
            h.read_data(&write, &mut buffer[..512]),
            Err(Error::WrongDirection {
                command: WRITE_BLOCK
            })
        );
        assert_eq!(
            h.read_data(&read, &mut buffer),
            Err(Error::BufferLength {
                command: 17,
                data_bytes: 512,
                buffer_bytes: 1024
            })
        );
        assert_eq!(
            h.write_data(&read, &buffer[..512]),
            Err(Error::WrongDirection { command: 17 })
        );
        assert_eq!(
            h.write_data(&write, &buffer),
            Err(Error::BufferLength {
                command: WRITE_BLOCK,
                data_bytes: 512,
                buffer_bytes: 1024
            })
        );
        let six = Data {
            block_bytes: 6,
            blocks: 1,
            is_write: false,
        };
        let partial = Command::with_data(17, 0, Response::R1, six);
        assert_eq!(
            h.read_data(&partial, &mut buffer[..6]),
            Err(Error::PartialWord {
                command: 17,
                data_bytes: 6
            })
        );
        assert!(h.into_registers().commands.is_empty());
    }

    /// A card that stops moving data is a timeout naming exactly the bytes still owed: the first
    /// 128 moved (a 32-word FIFO's worth), and for a write a second 128 sits in the full FIFO.
    #[test]
    #[cfg_attr(
        miri,
        ignore = "spins the driver to its simulated data deadline twice; seventeen minutes under Miri"
    )]
    fn a_stalled_transfer_times_out_owing_what_did_not_move() {
        let mut h = take(SimulatedHostController::new(
            CardKind::SdHighCapacity,
            2048,
            32,
        ));
        let card = sd::identify(&mut h, sd::BusWidth::Four).unwrap();
        h.registers_mut().stall_after = Some(128);
        let mut block = [0u8; 512];
        assert!(matches!(
            sd::read_blocks(&mut h, &card, 1, block.as_chunks_mut().0),
            Err(BlockTransferError::Host(Error::DataTimeout {
                command: 17,
                bytes_owed: 384,
                ..
            }))
        ));
        let mut h = take(SimulatedHostController::new(
            CardKind::SdHighCapacity,
            2048,
            32,
        ));
        let card = sd::identify(&mut h, sd::BusWidth::Four).unwrap();
        h.registers_mut().stall_after = Some(128);
        assert!(matches!(
            sd::write_blocks(&mut h, &card, 1, block.as_chunks().0),
            Err(BlockTransferError::Host(Error::DataTimeout {
                command: 24,
                bytes_owed: 256,
                ..
            }))
        ));
    }

    /// A card that raises `DTO` having sent only part of a read leaves nothing to move and nothing
    /// coming: the driver must wait out the deadline, not spin on an end that has no data.
    #[test]
    #[cfg_attr(
        miri,
        ignore = "a ten-second wall-clock watchdog; the interpreted spin to the simulated deadline outlasts it"
    )]
    fn a_read_the_card_ends_early_times_out_rather_than_spinning() {
        let mut h = take(SimulatedHostController::new(
            CardKind::SdHighCapacity,
            2048,
            32,
        ));
        let card = sd::identify(&mut h, sd::BusWidth::Four).unwrap();
        h.registers_mut().stall_after = Some(128);
        h.registers_mut().end_early = true;
        let r = within_ten_seconds(move || {
            let mut block = [0u8; 512];
            sd::read_blocks(&mut h, &card, 1, block.as_chunks_mut().0)
        });
        assert!(matches!(
            r,
            Err(BlockTransferError::Host(Error::DataTimeout {
                command: 17,
                bytes_owed: 384,
                ..
            }))
        ));
    }

    /// A 48-word FIFO does not divide a 512-byte block, so the last step of a transfer is shorter
    /// than the FIFO: each step must move what is owed, not what fits. The read half is with a
    /// `STATUS_REGISTER` that says the FIFO is full whatever it holds, which `queue_step` exists to survive.
    #[test]
    fn the_last_queue_step_moves_only_what_is_owed() {
        let mut h = take(SimulatedHostController::new(
            CardKind::SdHighCapacity,
            2048,
            48,
        ));
        let card = sd::identify(&mut h, sd::BusWidth::Four).unwrap();
        let data: Vec<u8> = (0..512).map(|i| (i % 253) as u8).collect();
        sd::write_blocks(&mut h, &card, 5, data.as_chunks().0).unwrap();
        h.registers_mut().overreport_fill = true;
        let mut back = [0u8; 512];
        sd::read_blocks(&mut h, &card, 5, back.as_chunks_mut().0).unwrap();
        assert_eq!(back[..], data[..]);
    }

    /// Each batch of words a write moves into the FIFO is answered by clearing the transmit
    /// request and nothing else: `RINTSTS` clears what is written to it, so clearing more would
    /// lose a status the driver has not looked at yet, and clearing less would leave the request
    /// standing for words already moved.
    #[test]
    fn a_write_clears_only_the_transmit_request_after_each_batch() {
        let mut h = take(SimulatedHostController::new(
            CardKind::SdHighCapacity,
            2048,
            32,
        ));
        let card = sd::identify(&mut h, sd::BusWidth::Four).unwrap();
        h.registers_mut().writes.clear();
        sd::write_blocks(&mut h, &card, 1, ([0xa5; 1024]).as_chunks().0).unwrap();
        // The FIFO's own writes are not recorded, so what follows the data command, up to the
        // next command's clearing, is one clearing per batch: 256 words in batches of the depth.
        let writes = &h.registers_mut().writes;
        let data_command = writes
            .iter()
            .position(|&(offset, value)| {
                offset == registers::COMMAND_REGISTER
                    && value & registers::COMMAND_DATA_EXPECTED != 0
            })
            .unwrap();
        let mut expected = std::vec![
            (
                registers::RAW_INTERRUPT_STATUS_REGISTER,
                registers::RAW_INTERRUPT_TRANSMIT_QUEUE_DATA_REQUEST
            );
            8
        ];
        expected.push((
            registers::RAW_INTERRUPT_STATUS_REGISTER,
            registers::RAW_INTERRUPT_ALL_MASK,
        ));
        assert_eq!(writes[data_command + 1..data_command + 10], expected[..]);
    }

    /// A controller whose `STATUS` claims a full FIFO, on a card that stalls mid-read, must not be
    /// drained on the count alone: only the receive request, or the transfer's end, says there are
    /// words to take. A driver that read on the count would take words that never came and report
    /// nothing owed; this one waits out the deadline owing what did not move.
    #[test]
    fn a_full_queue_count_without_a_request_or_the_end_moves_nothing() {
        let mut h = take(SimulatedHostController::new(
            CardKind::SdHighCapacity,
            2048,
            32,
        ));
        let card = sd::identify(&mut h, sd::BusWidth::Four).unwrap();
        h.registers_mut().stall_after = Some(128);
        h.registers_mut().overreport_fill = true;
        let mut block = [0u8; 512];
        assert!(matches!(
            sd::read_blocks(&mut h, &card, 1, block.as_chunks_mut().0),
            Err(BlockTransferError::Host(Error::DataTimeout {
                command: 17,
                bytes_owed: 384,
                ..
            }))
        ));
    }

    /// An error that ends a write's data phase is reported, and at once: not after the deadline a
    /// transfer that never ends would wait out.
    #[test]
    fn a_data_error_at_the_end_of_a_write_is_reported_promptly() {
        let mut h = take(SimulatedHostController::new(
            CardKind::SdHighCapacity,
            2048,
            32,
        ));
        let card = sd::identify(&mut h, sd::BusWidth::Four).unwrap();
        h.registers_mut().crc_error_at_end = true;
        let start = h.registers_mut().now_microseconds();
        assert!(matches!(
            sd::write_blocks(&mut h, &card, 1, ([0u8; 512]).as_chunks().0),
            Err(BlockTransferError::Host(Error::Data { command: 24, status: raw_interrupt_status })) if raw_interrupt_status & registers::RAW_INTERRUPT_DATA_CRC_ERROR != 0
        ));
        assert!(h.registers_mut().now_microseconds() - start < DATA_DEADLINE_MICROSECONDS);
    }

    /// The same for a read whose data phase fails its CRC: the wait for the FIFO ends on the error.
    #[test]
    fn a_data_error_during_a_read_ends_the_wait_at_once() {
        let mut h = take(SimulatedHostController::new(
            CardKind::SdHighCapacity,
            2048,
            32,
        ));
        let card = sd::identify(&mut h, sd::BusWidth::Four).unwrap();
        h.registers_mut().fail_next_read_crc = true;
        let start = h.registers_mut().now_microseconds();
        let mut block = [0u8; 512];
        assert!(matches!(
            sd::read_blocks(&mut h, &card, 1, block.as_chunks_mut().0),
            Err(BlockTransferError::Host(Error::Data { command: 17, .. }))
        ));
        assert!(h.registers_mut().now_microseconds() - start < DATA_DEADLINE_MICROSECONDS);
    }

    /// A multi-block transfer is over when the automatic `CMD12` is, which can land after `DTO`.
    #[test]
    fn a_multi_block_transfer_waits_for_the_automatic_stop() {
        let mut h = take(SimulatedHostController::new(
            CardKind::SdHighCapacity,
            2048,
            32,
        ));
        let card = sd::identify(&mut h, sd::BusWidth::Four).unwrap();
        h.registers_mut().late_automatic_command_done = 5;
        let mut blocks = [0u8; 4 * 512];
        sd::read_blocks(&mut h, &card, 1, blocks.as_chunks_mut().0).unwrap();
        assert_ne!(
            h.registers_mut()
                .peek(registers::RAW_INTERRUPT_STATUS_REGISTER)
                & registers::RAW_INTERRUPT_AUTOMATIC_COMMAND_DONE,
            0
        );
    }

    /// The busy deadline is the caller's to lengthen: a card busy for longer than the default but
    /// shorter than the deadline set is waited out, and the wait gives up only past the one set.
    #[test]
    fn a_longer_busy_deadline_is_waited_out_and_a_shorter_one_is_not() {
        let mut simulator = SimulatedHostController::new(CardKind::Empty, 1, 32);
        simulator.busy_forever = true;
        simulator.clock_step = 1_000;
        let mut h = take(simulator);
        let mut deadlines = Deadlines::default();
        assert_eq!(deadlines.busy_microseconds, BUSY_DEADLINE_MICROSECONDS);
        deadlines.busy_microseconds = 3 * BUSY_DEADLINE_MICROSECONDS;
        h.set_deadlines(deadlines);
        let start = h.registers_mut().now_microseconds();
        assert_eq!(
            h.wait_not_busy(Error::BusyAfterCommand { command: 24 }),
            Err(Error::BusyAfterCommand { command: 24 })
        );
        assert!(h.registers_mut().now_microseconds() - start > 3 * BUSY_DEADLINE_MICROSECONDS);
        deadlines.busy_microseconds = 10_000;
        h.set_deadlines(deadlines);
        let start = h.registers_mut().now_microseconds();
        assert_eq!(
            h.wait_not_busy(Error::BusyAfterCommand { command: 24 }),
            Err(Error::BusyAfterCommand { command: 24 })
        );
        assert!(h.registers_mut().now_microseconds() - start < BUSY_DEADLINE_MICROSECONDS);
    }

    /// Firmware may hand over the controller with the IDMAC enabled and its status raised. A reset
    /// leaves `BUS_MODE_REGISTER` clear and `IDSTS` empty, and an IDMAC reset that never clears is
    /// reported with the `BUS_MODE_REGISTER` word.
    #[test]
    fn a_reset_resets_the_internal_direct_memory_access_controller_too() {
        let mut h = take(SimulatedHostController::new(CardKind::Empty, 1, 32));
        h.registers_mut().write(
            registers::BUS_MODE_REGISTER,
            registers::BUS_MODE_INTERNAL_DIRECT_MEMORY_ACCESS_ENABLE
                | registers::BUS_MODE_FIXED_BURST,
        );
        h.registers_mut().poke(
            registers::INTERNAL_DIRECT_MEMORY_ACCESS_STATUS_REGISTER,
            registers::INTERNAL_DIRECT_MEMORY_ACCESS_STATUS_RECEIVE_INTERRUPT
                | registers::INTERNAL_DIRECT_MEMORY_ACCESS_STATUS_NORMAL_INTERRUPT_SUMMARY,
        );
        h.reset().unwrap();
        assert_eq!(h.registers_mut().peek(registers::BUS_MODE_REGISTER), 0);
        assert_eq!(
            h.registers_mut()
                .peek(registers::INTERNAL_DIRECT_MEMORY_ACCESS_STATUS_REGISTER),
            0
        );

        let mut simulator = SimulatedHostController::new(CardKind::Empty, 1, 32);
        simulator.bus_mode_resets_cleared = Some(0);
        let mut h = take(simulator);
        assert_eq!(
            h.reset(),
            Err(Error::BusModeResetStuck {
                last_read: registers::BUS_MODE_SOFTWARE_RESET
            })
        );
    }

    /// With 64-bit addressing (`HCON` bit 27) `IDSTS` sits one word higher, and a reset clears it
    /// there, leaving the 32-bit address alone (it is the upper descriptor list base).
    #[test]
    fn a_reset_clears_the_internal_direct_memory_access_status_where_64_bit_addressing_puts_it() {
        let mut h = take(SimulatedHostController::new(CardKind::Empty, 1, 32));
        h.hardware_configuration |= 1 << 27;
        h.registers_mut().poke(
            registers::INTERNAL_DIRECT_MEMORY_ACCESS_STATUS_64_BIT_ADDRESSING_REGISTER,
            registers::INTERNAL_DIRECT_MEMORY_ACCESS_STATUS_RECEIVE_INTERRUPT,
        );
        h.registers_mut().writes.clear();
        h.reset().unwrap();
        let writes = h.registers_mut().writes.clone();
        assert!(writes.contains(&(
            registers::INTERNAL_DIRECT_MEMORY_ACCESS_STATUS_64_BIT_ADDRESSING_REGISTER,
            registers::INTERNAL_DIRECT_MEMORY_ACCESS_STATUS_ALL_MASK
        )));
        assert!(
            !writes
                .iter()
                .any(|&(offset, _)| offset
                    == registers::INTERNAL_DIRECT_MEMORY_ACCESS_STATUS_REGISTER)
        );
    }

    /// A controller with an external DMA interface has no IDMAC registers, and a reset leaves
    /// them alone.
    #[test]
    fn a_reset_leaves_the_internal_direct_memory_access_registers_alone_without_one() {
        let mut h = take(SimulatedHostController::new(CardKind::Empty, 1, 32));
        h.hardware_configuration |= 1 << 16;
        h.registers_mut().writes.clear();
        h.reset().unwrap();
        assert!(
            !h.registers_mut()
                .writes
                .iter()
                .any(|&(offset, _)| offset == registers::BUS_MODE_REGISTER)
        );
    }

    /// `CDETECT` is read on each call, so a card taken out after `new` reads as gone.
    #[test]
    fn card_presence_is_read_each_time_it_is_asked() {
        let mut h = take(SimulatedHostController::new(
            CardKind::SdHighCapacity,
            1024,
            32,
        ));
        assert!(h.is_card_present());
        h.registers_mut().write(registers::CARD_DETECT_REGISTER, 1);
        assert!(!h.is_card_present());
        let mut empty = take(SimulatedHostController::new(CardKind::Empty, 1, 32));
        assert!(!empty.is_card_present());
    }

    /// A read whose data phase reports the read data timeout is a `DataTimeout`, not a `Data`
    /// error, and is reported at once rather than after the driver's own deadline.
    #[test]
    fn a_read_data_timeout_is_reported_as_a_timeout() {
        let mut h = take(SimulatedHostController::new(
            CardKind::SdHighCapacity,
            2048,
            32,
        ));
        let card = sd::identify(&mut h, sd::BusWidth::Four).unwrap();
        h.registers_mut().fail_next_read_timeout = true;
        let start = h.registers_mut().now_microseconds();
        let mut block = [0u8; 512];
        assert!(matches!(
            sd::read_blocks(&mut h, &card, 1, block.as_chunks_mut().0),
            Err(BlockTransferError::Host(Error::DataTimeout { command: 17, status: raw_interrupt_status, bytes_owed: 512 }))
                if raw_interrupt_status & registers::RAW_INTERRUPT_DATA_READ_TIMEOUT != 0
        ));
        assert!(h.registers_mut().now_microseconds() - start < DATA_DEADLINE_MICROSECONDS);
    }

    /// **A failed multi-block read leaves the card in the transfer state.** The card stays in its
    /// sending state after the error, and the controller sends no automatic stop for a data phase
    /// it did not finish, so the driver sends `CMD12` itself; the next read then succeeds. A
    /// failed single-block read needs no stop, and gets none.
    #[test]
    fn a_failed_multiple_block_read_is_stopped_and_the_next_read_succeeds() {
        let mut h = take(SimulatedHostController::new(
            CardKind::SdHighCapacity,
            2048,
            32,
        ));
        let card = sd::identify(&mut h, sd::BusWidth::Four).unwrap();
        h.registers_mut().storage[9][0] = 0x5a;
        h.registers_mut().fail_next_read_crc = true;
        h.registers_mut().commands.clear();
        let mut blocks = [0u8; 4 * 512];
        assert!(matches!(
            sd::read_blocks(&mut h, &card, 8, blocks.as_chunks_mut().0),
            Err(BlockTransferError::Host(Error::Data { command: 18, .. }))
        ));
        assert_eq!(h.registers_mut().commands, [(18, 8), (12, 0)]);
        sd::read_blocks(&mut h, &card, 8, blocks.as_chunks_mut().0).unwrap();
        assert_eq!(blocks[512], 0x5a);

        h.registers_mut().fail_next_read_crc = true;
        h.registers_mut().commands.clear();
        let mut block = [0u8; 512];
        assert!(sd::read_blocks(&mut h, &card, 8, block.as_chunks_mut().0).is_err());
        assert_eq!(h.registers_mut().commands, [(17, 8)]);
    }

    /// The same for a multi-block write whose data phase ends in an error: `CMD12`, then the
    /// next write lands.
    #[test]
    fn a_failed_multiple_block_write_is_stopped_and_the_next_write_lands() {
        let mut h = take(SimulatedHostController::new(
            CardKind::SdHighCapacity,
            2048,
            32,
        ));
        let card = sd::identify(&mut h, sd::BusWidth::Four).unwrap();
        h.registers_mut().crc_error_at_end = true;
        h.registers_mut().commands.clear();
        let data = [0xa5u8; 2 * 512];
        assert!(matches!(
            sd::write_blocks(&mut h, &card, 4, data.as_chunks().0),
            Err(BlockTransferError::Host(Error::Data { command: 25, .. }))
        ));
        assert_eq!(h.registers_mut().commands, [(25, 4), (12, 0)]);
        h.registers_mut().crc_error_at_end = false;
        sd::write_blocks(&mut h, &card, 4, data.as_chunks().0).unwrap();
        assert_eq!(h.registers_mut().storage[5][0], 0xa5);
    }

    /// A multi-block transfer that finished has had the controller's automatic stop, so a
    /// failure after it (here the card's status check) sends no second `CMD12`.
    #[test]
    fn a_finished_multiple_block_transfer_gets_no_second_stop() {
        let mut h = take(SimulatedHostController::new(
            CardKind::SdHighCapacity,
            2048,
            32,
        ));
        let card = sd::identify(&mut h, sd::BusWidth::Four).unwrap();
        h.registers_mut().commands.clear();
        let mut blocks = [0u8; 2 * 512];
        sd::read_blocks(&mut h, &card, 1, blocks.as_chunks_mut().0).unwrap();
        assert_eq!(h.registers_mut().commands, [(18, 1), (12, 0)]);
    }
}
