//! Bringing a card up, and reading and writing its blocks. Identification is the SD Physical Layer
//! Simplified Specification's figure 4-2 (version 9.10), with `JEDEC JESD84`'s eMMC sequence beside
//! it. Only the order of the addressing commands (`CMD2`, `CMD3`, `CMD9`, then `CMD7`) follows
//! OpenBSD's `sdmmc_mem_scan` and `sdmmc_mem_init` (`sys/dev/sdmmc/sdmmc_mem.c`, ISC); no code is
//! adapted from it. The power-up differs: OpenBSD asks the OCR first with an empty `ACMD41` and
//! sends `CMD8` after a second `CMD0`, and this module sends `CMD8` first, as figure 4-2 does. What
//! answers decides the
//! card: an SD 2.0 card echoes `CMD8`'s check pattern, and an eMMC does not answer `CMD55`, which
//! tells it from an SD 1.x card and brings it up with `CMD1`. The clock then goes from 400 kHz to
//! 25 megahertz, default speed; high speed and UHS are not attempted, and an eMMC's bus stays 1-bit.
//! Every step's failure names the step, so a board transcript that stops says where.
//!
//! # Example
//!
//! Bring a card up on a slot with a 4-bit bus, then write two blocks and read them back, here
//! against the simulator the `simulator` feature turns on.
//!
//! ```
//! # #[cfg(not(feature = "simulator"))] fn main() {}
//! # #[cfg(feature = "simulator")] fn main() {
//! use designware_mobile_storage::SimulatedHostController;
//! use designware_mobile_storage::host_controller::HostController;
//! use designware_mobile_storage::sd::{self, BLOCK_BYTES, BusWidth, CardKind};
//!
//! let registers = SimulatedHostController::new(CardKind::SdHighCapacity, 8192);
//! let (mut host, _identity) = HostController::new(registers, 50_000_000, None).unwrap();
//! let card = sd::identify(&mut host, BusWidth::Four).unwrap();
//! assert_eq!(card.kind(), CardKind::SdHighCapacity);
//! assert_eq!(card.blocks(), 8192);
//! assert_eq!(card.bus_width(), BusWidth::Four);
//!
//! let written = [[0x11; BLOCK_BYTES], [0x22; BLOCK_BYTES]];
//! sd::write_blocks(&mut host, &card, 100, &written).unwrap();
//! let mut read = [[0; BLOCK_BYTES]; 2];
//! sd::read_blocks(&mut host, &card, 100, &mut read).unwrap();
//! assert_eq!(read, written);
//! # }
//! ```

use crate::card::{
    self, CardId, CardSpecificData, ExtendedCardSpecificData, INTERFACE_CONDITION_ARGUMENT,
    MULTIMEDIA_CARD_OPERATION_CONDITIONS_ARGUMENT, OPERATION_CONDITIONS_BUSY_DONE,
    OPERATION_CONDITIONS_HIGH_CAPACITY, R1_ERROR_MASK, SD_OPERATION_CONDITIONS_ARGUMENT,
};
use crate::command::{self, Command, Data, Response};
use crate::host_controller::{Error, HostController, RegisterWindowAndClock};
use crate::internal_direct_memory_access::DirectMemoryAccessRegion;

/// The identification clock, the spec's ceiling for it, in hertz.
pub(crate) const IDENTIFY_HERTZ: u32 = 400_000;
/// The transfer clock: default speed, the spec's ceiling for it on SD and the legacy eMMC ceiling
/// (26 megahertz) rounded down.
pub(crate) const TRANSFER_HERTZ: u32 = 25_000_000;
/// One block, in bytes.
pub const BLOCK_BYTES: usize = 512;
/// How long `ACMD41` or `CMD1` may report busy before the card is declared dead: the SD spec gives
/// a card one second from the first `ACMD41`.
pub(crate) const POWER_UP_DEADLINE_MICROSECONDS: u64 = 1_000_000;
/// The relative card address the host assigns an eMMC with `CMD3`. An SD card proposes its own
/// instead.
#[doc(alias = "rca")]
pub(crate) const MULTIMEDIA_CARD_RELATIVE_CARD_ADDRESS: u16 = 1;

/// What kind of card answered.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum CardKind {
    /// SD 1.x, standard capacity, byte addressed.
    SdVersion1,
    /// SD 2.0 or later, standard capacity, byte addressed.
    SdVersion2,
    /// SDHC, `SDXC` or `SDUC`: block addressed.
    SdHighCapacity,
    /// An eMMC (embedded multimedia card) or an ordinary multimedia card (`MMC`). Block addressed when the OCR
    /// says sector mode.
    #[doc(alias = "mmc")]
    MultimediaCard,
}

/// **The width of the data bus**, in data lines.
///
/// A slot's widest bus, as its device tree's `bus-width` gives it, is what [`identify`] takes, and
/// the width a card was brought up at is what [`Card`] reports. Today the driver sets one or four
/// lines: an SD card goes to four when the slot allows four or eight, and an eMMC stays at one.
/// [`BusWidth::Eight`] is accepted as a slot's widest bus so a caller can pass the tree's value
/// as it is, and a later release may set it. A later release may add widths, so a `match` on it
/// needs a wildcard arm.
///
/// ```
/// use designware_mobile_storage::sd::BusWidth;
///
/// // A device tree's `bus-width` property, as a number.
/// let slot = BusWidth::from_lines(8).unwrap();
/// assert_eq!(slot, BusWidth::Eight);
/// assert_eq!(slot.lines(), 8);
/// assert!(BusWidth::Four < slot);
/// assert_eq!(BusWidth::from_lines(2), None);
/// ```
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[non_exhaustive]
pub enum BusWidth {
    /// One data line, `DAT0`: every card's width at identification.
    One,
    /// Four data lines, `DAT0` to `DAT3`.
    Four,
    /// Eight data lines, an eMMC's widest. Accepted as a slot's widest bus; not set today.
    Eight,
}

impl BusWidth {
    /// How many data lines.
    #[must_use]
    pub const fn lines(self) -> u8 {
        match self {
            BusWidth::One => 1,
            BusWidth::Four => 4,
            BusWidth::Eight => 8,
        }
    }

    /// The width of `lines` data lines, or `None` for a count no card bus has.
    #[must_use]
    pub const fn from_lines(lines: u8) -> Option<BusWidth> {
        match lines {
            1 => Some(BusWidth::One),
            4 => Some(BusWidth::Four),
            8 => Some(BusWidth::Eight),
            _ => None,
        }
    }
}

/// Which step of identification failed, and how.
///
/// A variant that wraps the controller's [`Error`] returns it from
/// [`source`](core::error::Error::source) and leaves it out of its message. A later release may
/// add a field to any variant with named fields, so a caller matches those with `{ .. }`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum InitializationError {
    /// Reset, power or the identification clock.
    Controller(Error),
    /// `CMD0` failed.
    GoIdle(Error),
    /// `CMD8` answered with the wrong echo.
    #[non_exhaustive]
    InterfaceCondition {
        /// What the card echoed.
        echo: u32,
    },
    /// Neither `ACMD41` nor `CMD1` was answered: no card, or a card that is not memory.
    NoCard(Error),
    /// The card stayed busy past the one-second power-up deadline.
    #[non_exhaustive]
    PowerUp {
        /// The last operation conditions register (OCR) the card reported.
        operation_conditions: u32,
    },
    /// `CMD8` failed with anything but no response, or `CMD2`, `CMD3`, `CMD9` or `CMD7` failed.
    #[non_exhaustive]
    Identify {
        /// The command's index.
        command: u8,
        /// How it failed.
        source: Error,
    },
    /// The card-specific data (CSD) decoded to no capacity.
    #[non_exhaustive]
    Capacity {
        /// The CSD's structure version field, `CSD_STRUCTURE`.
        structure_version: u32,
    },
    /// Bus width, block length or `EXT_CSD` failed.
    #[non_exhaustive]
    Configure {
        /// The command's index.
        command: u8,
        /// How it failed.
        source: Error,
    },
    /// A command's R1 status reported an error.
    #[non_exhaustive]
    Status {
        /// The command's index.
        command: u8,
        /// The card status the R1 response carried.
        card_status: u32,
    },
    /// The controller did not take the change to the transfer clock.
    TransferClock(Error),
}

impl core::fmt::Display for InitializationError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::Controller(_) => f.write_str("the controller would not start"),
            Self::GoIdle(_) => f.write_str("CMD0 failed"),
            Self::InterfaceCondition { echo } => write!(f, "CMD8 echoed {echo:#x}"),
            Self::NoCard(_) => f.write_str("no memory card answered"),
            Self::PowerUp {
                operation_conditions,
            } => write!(
                f,
                "the card stayed busy at power up (OCR {operation_conditions:#x})"
            ),
            Self::Identify { command, .. } => {
                write!(f, "CMD{command} failed during identification")
            }
            Self::Capacity { structure_version } => write!(
                f,
                "the card specific data gives no capacity (structure {structure_version})"
            ),
            Self::Configure { command, .. } => {
                write!(f, "CMD{command} failed during configuration")
            }
            Self::Status {
                command,
                card_status,
            } => {
                write!(
                    f,
                    "CMD{command} reported a card error (status {card_status:#x})"
                )
            }
            Self::TransferClock(_) => f.write_str("the transfer clock would not start"),
        }
    }
}

impl core::error::Error for InitializationError {
    fn source(&self) -> Option<&(dyn core::error::Error + 'static)> {
        match self {
            Self::Controller(source)
            | Self::GoIdle(source)
            | Self::NoCard(source)
            | Self::Identify { source, .. }
            | Self::Configure { source, .. }
            | Self::TransferClock(source) => Some(source),
            Self::InterfaceCondition { .. }
            | Self::PowerUp { .. }
            | Self::Capacity { .. }
            | Self::Status { .. } => None,
        }
    }
}

/// A card that is selected and in the transfer state.
///
/// Only [`identify`] makes one, from what the card answered, so a `Card` handed to
/// [`read_blocks`] or [`write_blocks`] always names a card that was brought up. A caller reads its
/// values through the methods named after them.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Card {
    /// Which kind.
    pub(crate) kind: CardKind,
    /// Its relative card address (RCA).
    pub(crate) relative_card_address: u16,
    /// The operation conditions register (OCR) it reported at power-up.
    pub(crate) operation_conditions: u32,
    /// The raw card identification register (CID).
    pub(crate) card_id_raw: [u32; 4],
    /// The raw card-specific data register (CSD).
    pub(crate) card_specific_data_raw: [u32; 4],
    /// The raw extended card-specific data register (`EXT_CSD`): the 512 bytes a `CMD8` read
    /// returned during identification of an eMMC. `None` for any other card, because no such
    /// read ran for it.
    pub(crate) extended_card_specific_data_raw: Option<[u8; BLOCK_BYTES]>,
    /// The CID, decoded.
    pub(crate) card_id: CardId,
    /// Capacity in 512-byte blocks.
    pub(crate) blocks: u64,
    /// Addressed in blocks (true) or bytes (false).
    pub(crate) block_addressed: bool,
    /// The bus width in use.
    pub(crate) bus_width: BusWidth,
    /// The card clock in use, in hertz.
    pub(crate) clock_hertz: u32,
}

impl Card {
    /// Which kind.
    #[must_use]
    pub const fn kind(&self) -> CardKind {
        self.kind
    }

    /// Its relative card address (RCA).
    #[doc(alias = "rca")]
    #[must_use]
    pub const fn relative_card_address(&self) -> u16 {
        self.relative_card_address
    }

    /// The operation conditions register (OCR) it reported at power-up.
    #[doc(alias = "ocr")]
    #[must_use]
    pub const fn operation_conditions(&self) -> u32 {
        self.operation_conditions
    }

    /// The raw card identification register (CID).
    #[must_use]
    pub const fn card_id_raw(&self) -> [u32; 4] {
        self.card_id_raw
    }

    /// The raw card-specific data register (CSD).
    #[must_use]
    pub const fn card_specific_data_raw(&self) -> [u32; 4] {
        self.card_specific_data_raw
    }

    /// The extended card-specific data register (`EXT_CSD`), decoded from the bytes
    /// identification read. `None` for a card that is not an eMMC, because no such read ran
    /// for it: the option says so, rather than a zero register a real eMMC could also report.
    #[doc(alias = "ext_csd")]
    #[must_use]
    pub const fn extended_card_specific_data(&self) -> Option<ExtendedCardSpecificData> {
        match self.extended_card_specific_data_raw {
            Some(register) => Some(ExtendedCardSpecificData::from_register(&register)),
            None => None,
        }
    }

    /// The raw extended card-specific data register (`EXT_CSD`), byte for byte as
    /// identification read it, so a caller can print any block of the register without a
    /// second `CMD8`. `None` for a card that is not an eMMC, as
    /// [`extended_card_specific_data`](Self::extended_card_specific_data) is.
    #[doc(alias = "ext_csd")]
    #[must_use]
    pub const fn extended_card_specific_data_raw(&self) -> Option<&[u8; BLOCK_BYTES]> {
        match &self.extended_card_specific_data_raw {
            Some(register) => Some(register),
            None => None,
        }
    }

    /// The CID, decoded.
    #[doc(alias = "cid")]
    #[must_use]
    pub const fn card_id(&self) -> CardId {
        self.card_id
    }

    /// Capacity in 512-byte blocks.
    #[must_use]
    pub const fn blocks(&self) -> u64 {
        self.blocks
    }

    /// Addressed in blocks (true) or bytes (false).
    #[must_use]
    pub const fn is_block_addressed(&self) -> bool {
        self.block_addressed
    }

    /// The bus width in use.
    #[must_use]
    pub const fn bus_width(&self) -> BusWidth {
        self.bus_width
    }

    /// The card clock in use, in hertz.
    #[must_use]
    pub const fn clock_hertz(&self) -> u32 {
        self.clock_hertz
    }

    /// **The command argument that addresses block `logical_block_address`**: the block number on a
    /// block-addressed card, the block's first byte on a byte-addressed one. `None` when that
    /// number does not fit the command's 32-bit argument, so a command a caller composes for
    /// [`HostController::read_data`] or [`HostController::write_data`] never carries a truncated
    /// address. A range [`read_blocks`] and [`write_blocks`] admit always fits.
    #[must_use]
    pub const fn block_address_argument(&self, logical_block_address: u64) -> Option<u32> {
        let wide_argument = if self.block_addressed {
            logical_block_address
        } else {
            match logical_block_address.checked_mul(BLOCK_BYTES as u64) {
                Some(first_byte) => first_byte,
                None => return None,
            }
        };
        if wide_argument > u32::MAX as u64 {
            None
        } else {
            Some(wide_argument as u32)
        }
    }

    fn relative_card_address_argument(&self) -> u32 {
        u32::from(self.relative_card_address) << 16
    }
}

fn r1_ok(index: u8, r1: u32) -> Result<(), InitializationError> {
    if r1 & R1_ERROR_MASK != 0 {
        Err(InitializationError::Status {
            command: index,
            card_status: r1,
        })
    } else {
        Ok(())
    }
}

/// **Bring up whatever card is in the slot** and leave it selected, in the transfer state, at
/// default speed, 25 megahertz. `maximum_bus_width` is the slot's widest bus, the tree's
/// `bus-width` for it ([`BusWidth::Four`] on the `VisionFive` 2's SD slot, [`BusWidth::Eight`] on
/// its eMMC slot). An SD card goes to four lines when the slot allows four or more, and an eMMC
/// stays at one; see [`BusWidth`].
///
/// # Errors
///
/// The step that failed, in the order the steps run:
///
/// - [`InitializationError::Controller`] if the reset or the identification clock fails.
/// - [`InitializationError::GoIdle`] if `CMD0` fails.
/// - [`InitializationError::InterfaceCondition`] if `CMD8` echoes the wrong pattern.
/// - [`InitializationError::NoCard`] if neither `ACMD41` nor `CMD1` is answered.
/// - [`InitializationError::PowerUp`] if the card stays busy past the power-up deadline.
/// - [`InitializationError::Identify`] if `CMD8` fails with anything but no response (a card that
///   does not answer it is an older one), or if `CMD2`, `CMD3`, `CMD9` or `CMD7` fails.
/// - [`InitializationError::Capacity`] if the CSD decodes to no capacity.
/// - [`InitializationError::Configure`] if setting the bus width or the block length, or reading
///   `EXT_CSD`, fails.
/// - [`InitializationError::Status`] if a command's R1 status reports an error.
/// - [`InitializationError::TransferClock`] if the controller does not take the transfer clock.
pub fn identify<R: RegisterWindowAndClock, D: DirectMemoryAccessRegion>(
    host: &mut HostController<R, D>,
    maximum_bus_width: BusWidth,
) -> Result<Card, InitializationError> {
    let is_version_2_or_later = go_idle_and_check_interface(host)?;
    let (kind, operation_conditions) = power_up(host, is_version_2_or_later)?;
    let (card_id_raw, relative_card_address, card_specific_data_raw) =
        address_and_select(host, kind)?;

    let mut card = Card {
        kind,
        relative_card_address,
        operation_conditions,
        card_id_raw,
        card_specific_data_raw,
        extended_card_specific_data_raw: None,
        card_id: if kind == CardKind::MultimediaCard {
            CardId::multimedia_card(&card_id_raw)
        } else {
            CardId::from_sd_register(&card_id_raw)
        },
        blocks: 0,
        block_addressed: match kind {
            CardKind::SdHighCapacity => true,
            CardKind::MultimediaCard => {
                operation_conditions & OPERATION_CONDITIONS_HIGH_CAPACITY != 0
            }
            _ => false,
        },
        bus_width: BusWidth::One,
        clock_hertz: 0,
    };

    if kind == CardKind::MultimediaCard {
        configure_multimedia_card(host, &mut card, &card_specific_data_raw)?;
    } else {
        configure_sd(host, &mut card, &card_specific_data_raw, maximum_bus_width)?;
    }
    if card.blocks == 0 {
        return Err(InitializationError::Capacity {
            structure_version: CardSpecificData::from_sd_register(&card_specific_data_raw)
                .structure,
        });
    }
    Ok(card)
}

/// Steps 1 and 2: reset the controller at the identification clock, `CMD0`, then `CMD8`. Returns
/// whether the card echoed the check pattern (SD 2.0 or later).
pub(crate) fn go_idle_and_check_interface<
    R: RegisterWindowAndClock,
    D: DirectMemoryAccessRegion,
>(
    host: &mut HostController<R, D>,
) -> Result<bool, InitializationError> {
    host.reset().map_err(InitializationError::Controller)?;
    host.power_on();
    host.set_clock(IDENTIFY_HERTZ)
        .map_err(InitializationError::Controller)?;
    host.set_bus_width(1);

    host.send_command(&Command::new(command::GO_IDLE_STATE, 0, Response::None))
        .map_err(InitializationError::GoIdle)?;

    let is_version_2_or_later = match host.send_command(&Command::new(
        command::SEND_INTERFACE_CONDITION,
        INTERFACE_CONDITION_ARGUMENT,
        Response::R7,
    )) {
        Ok(r) if r[0] & 0xfff == INTERFACE_CONDITION_ARGUMENT => true,
        Ok(r) => return Err(InitializationError::InterfaceCondition { echo: r[0] }),
        Err(Error::NoResponse { .. }) => false,
        Err(e) => {
            return Err(InitializationError::Identify {
                command: command::SEND_INTERFACE_CONDITION,
                source: e,
            });
        }
    };
    Ok(is_version_2_or_later)
}

/// Step 3: `ACMD41` until the card is powered up, or `CMD1` for an eMMC. Returns which kind of card
/// answered and its OCR.
pub(crate) fn power_up<R: RegisterWindowAndClock, D: DirectMemoryAccessRegion>(
    host: &mut HostController<R, D>,
    is_version_2_or_later: bool,
) -> Result<(CardKind, u32), InitializationError> {
    let (kind, operation_conditions) = match sd_power_up(host, is_version_2_or_later) {
        Ok(operation_conditions) => {
            let kind = if operation_conditions & OPERATION_CONDITIONS_HIGH_CAPACITY != 0 {
                CardKind::SdHighCapacity
            } else if is_version_2_or_later {
                CardKind::SdVersion2
            } else {
                CardKind::SdVersion1
            };
            (kind, operation_conditions)
        }
        // No answer to CMD55: not an SD card. An eMMC, or nothing. CMD0 again first, since a
        // failed ACMD may have left a card confused about whether it is in application mode.
        Err(InitializationError::NoCard(_)) if !is_version_2_or_later => {
            host.send_command(&Command::new(command::GO_IDLE_STATE, 0, Response::None))
                .map_err(InitializationError::GoIdle)?;
            (CardKind::MultimediaCard, multimedia_card_power_up(host)?)
        }
        Err(e) => return Err(e),
    };
    Ok((kind, operation_conditions))
}

/// Step 4: `CMD2` for the CID, `CMD3` for the relative address, `CMD9` for the CSD, `CMD7` to
/// select. Returns the raw CID, the address and the raw CSD.
pub(crate) fn address_and_select<R: RegisterWindowAndClock, D: DirectMemoryAccessRegion>(
    host: &mut HostController<R, D>,
    kind: CardKind,
) -> Result<([u32; 4], u16, [u32; 4]), InitializationError> {
    let card_id_raw = host
        .send_command(&Command::new(command::ALL_SEND_CARD_ID, 0, Response::R2))
        .map_err(|e| InitializationError::Identify {
            command: command::ALL_SEND_CARD_ID,
            source: e,
        })?;

    let relative_card_address = if kind == CardKind::MultimediaCard {
        let r1 = host
            .send_command(&Command::new(
                command::SEND_RELATIVE_ADDRESS,
                u32::from(MULTIMEDIA_CARD_RELATIVE_CARD_ADDRESS) << 16,
                Response::R1,
            ))
            .map_err(|e| InitializationError::Identify {
                command: command::SEND_RELATIVE_ADDRESS,
                source: e,
            })?;
        r1_ok(command::SEND_RELATIVE_ADDRESS, r1[0])?;
        MULTIMEDIA_CARD_RELATIVE_CARD_ADDRESS
    } else {
        let r6 = host
            .send_command(&Command::new(
                command::SEND_RELATIVE_ADDRESS,
                0,
                Response::R6,
            ))
            .map_err(|e| InitializationError::Identify {
                command: command::SEND_RELATIVE_ADDRESS,
                source: e,
            })?;
        (r6[0] >> 16) as u16
    };

    let card_specific_data_raw = host
        .send_command(&Command::new(
            command::SEND_CARD_SPECIFIC_DATA,
            u32::from(relative_card_address) << 16,
            Response::R2,
        ))
        .map_err(|e| InitializationError::Identify {
            command: command::SEND_CARD_SPECIFIC_DATA,
            source: e,
        })?;

    let r1 = host
        .send_command(&Command::new(
            command::SELECT_CARD,
            u32::from(relative_card_address) << 16,
            Response::R1b,
        ))
        .map_err(|e| InitializationError::Identify {
            command: command::SELECT_CARD,
            source: e,
        })?;
    r1_ok(command::SELECT_CARD, r1[0])?;
    host.wait_not_busy(Error::BusyAfterCommand {
        command: command::SELECT_CARD,
    })
    .map_err(|e| InitializationError::Identify {
        command: command::SELECT_CARD,
        source: e,
    })?;
    Ok((card_id_raw, relative_card_address, card_specific_data_raw))
}

/// Steps 5 and 6 for an eMMC: the transfer clock, then `EXT_CSD` for the true sector count,
/// kept on the card.
pub(crate) fn configure_multimedia_card<R: RegisterWindowAndClock, D: DirectMemoryAccessRegion>(
    host: &mut HostController<R, D>,
    card: &mut Card,
    card_specific_data_raw: &[u32; 4],
) -> Result<(), InitializationError> {
    let card_specific_data = CardSpecificData::multimedia_card(card_specific_data_raw);
    card.blocks = card_specific_data.blocks;
    // The clock first: EXT_CSD is 512 bytes, and at 400 kHz on one line that is 10 ms.
    card.clock_hertz = host
        .set_clock(TRANSFER_HERTZ)
        .map_err(InitializationError::TransferClock)?;
    let mut extended_card_specific_data = [0u8; BLOCK_BYTES];
    let command = Command::with_data(
        command::SEND_INTERFACE_CONDITION,
        0,
        Response::R1,
        Data::read(BLOCK_BYTES as u32, 1),
    );
    let r1 = host
        .read_data(&command, &mut extended_card_specific_data)
        .map_err(|e| InitializationError::Configure {
            command: command::SEND_INTERFACE_CONDITION,
            source: e,
        })?;
    r1_ok(command::SEND_INTERFACE_CONDITION, r1[0])?;
    // Above 2 GB the CSD size is a placeholder; the EXT_CSD count is the truth.
    let sectors = card::extended_card_specific_data_sectors(&extended_card_specific_data);
    if card.block_addressed && sectors != 0 {
        card.blocks = sectors;
    }
    // Keep the register this read returned, beside the count taken from it, so the fields
    // and bytes stay readable without a second CMD8.
    card.extended_card_specific_data_raw = Some(extended_card_specific_data);
    Ok(())
}

/// Steps 5 and 6 for an SD card: the capacity from the CSD, `ACMD6` to 4-bit if the slot allows,
/// `CMD16` to 512 bytes, then the transfer clock.
pub(crate) fn configure_sd<R: RegisterWindowAndClock, D: DirectMemoryAccessRegion>(
    host: &mut HostController<R, D>,
    card: &mut Card,
    card_specific_data_raw: &[u32; 4],
    maximum_bus_width: BusWidth,
) -> Result<(), InitializationError> {
    let card_specific_data = CardSpecificData::from_sd_register(card_specific_data_raw);
    if card_specific_data.blocks == 0 {
        return Err(InitializationError::Capacity {
            structure_version: card_specific_data.structure,
        });
    }
    card.blocks = card_specific_data.blocks;
    if maximum_bus_width >= BusWidth::Four {
        application_command(host, card)?;
        let r1 = host
            .send_command(&Command::new(
                command::APPLICATION_SET_BUS_WIDTH,
                2,
                Response::R1,
            ))
            .map_err(|e| InitializationError::Configure {
                command: command::APPLICATION_SET_BUS_WIDTH,
                source: e,
            })?;
        r1_ok(command::APPLICATION_SET_BUS_WIDTH, r1[0])?;
        host.set_bus_width(4);
        card.bus_width = BusWidth::Four;
    }
    let r1 = host
        .send_command(&Command::new(
            command::SET_BLOCK_LENGTH,
            BLOCK_BYTES as u32,
            Response::R1,
        ))
        .map_err(|e| InitializationError::Configure {
            command: command::SET_BLOCK_LENGTH,
            source: e,
        })?;
    r1_ok(command::SET_BLOCK_LENGTH, r1[0])?;
    card.clock_hertz = host
        .set_clock(TRANSFER_HERTZ)
        .map_err(InitializationError::TransferClock)?;
    Ok(())
}

fn application_command<R: RegisterWindowAndClock, D: DirectMemoryAccessRegion>(
    host: &mut HostController<R, D>,
    card: &Card,
) -> Result<(), InitializationError> {
    let r1 = host
        .send_command(&Command::new(
            command::APPLICATION_COMMAND,
            card.relative_card_address_argument(),
            Response::R1,
        ))
        .map_err(|e| InitializationError::Configure {
            command: command::APPLICATION_COMMAND,
            source: e,
        })?;
    r1_ok(command::APPLICATION_COMMAND, r1[0])
}

fn sd_power_up<R: RegisterWindowAndClock, D: DirectMemoryAccessRegion>(
    host: &mut HostController<R, D>,
    is_version_2_or_later: bool,
) -> Result<u32, InitializationError> {
    let argument = if is_version_2_or_later {
        SD_OPERATION_CONDITIONS_ARGUMENT
    } else {
        SD_OPERATION_CONDITIONS_ARGUMENT & !OPERATION_CONDITIONS_HIGH_CAPACITY
    };
    let start = host.registers_mut().now_microseconds();
    loop {
        host.send_command(&Command::new(command::APPLICATION_COMMAND, 0, Response::R1))
            .map_err(InitializationError::NoCard)?;
        let operation_conditions = host
            .send_command(&Command::new(
                command::SD_APPLICATION_OPERATION_CONDITIONS,
                argument,
                Response::R3,
            ))
            .map_err(InitializationError::NoCard)?[0];
        if operation_conditions & OPERATION_CONDITIONS_BUSY_DONE != 0 {
            return Ok(operation_conditions);
        }
        if host.registers_mut().now_microseconds().wrapping_sub(start)
            > POWER_UP_DEADLINE_MICROSECONDS
        {
            return Err(InitializationError::PowerUp {
                operation_conditions,
            });
        }
    }
}

fn multimedia_card_power_up<R: RegisterWindowAndClock, D: DirectMemoryAccessRegion>(
    host: &mut HostController<R, D>,
) -> Result<u32, InitializationError> {
    let start = host.registers_mut().now_microseconds();
    loop {
        let operation_conditions = host
            .send_command(&Command::new(
                command::SEND_OPERATION_CONDITIONS,
                MULTIMEDIA_CARD_OPERATION_CONDITIONS_ARGUMENT,
                Response::R3,
            ))
            .map_err(InitializationError::NoCard)?[0];
        if operation_conditions & OPERATION_CONDITIONS_BUSY_DONE != 0 {
            return Ok(operation_conditions);
        }
        if host.registers_mut().now_microseconds().wrapping_sub(start)
            > POWER_UP_DEADLINE_MICROSECONDS
        {
            return Err(InitializationError::PowerUp {
                operation_conditions,
            });
        }
    }
}

/// Why a block transfer was refused or failed.
///
/// [`Host`](Self::Host) returns the controller's [`Error`] from
/// [`source`](core::error::Error::source) and leaves it out of its message.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum BlockTransferError {
    /// The buffer holds no block.
    NoBlocks,
    /// The buffer holds more blocks than one command moves: its byte count must fit in 32 bits.
    #[non_exhaustive]
    TooManyBlocks {
        /// The blocks the buffer holds.
        blocks: usize,
    },
    /// The range runs past the card's last block.
    #[non_exhaustive]
    OutOfRange {
        /// The range's first block.
        logical_block_address: u64,
        /// The blocks the buffer holds.
        blocks: usize,
    },
    /// The range is on the card but runs past what the command's 32-bit argument
    /// reaches: block 2^32 on a block-addressed card, or the byte at four gigabytes (block 2^23)
    /// on a byte-addressed one.
    #[non_exhaustive]
    PastCommandArgument {
        /// The range's first block.
        logical_block_address: u64,
        /// The blocks the buffer holds.
        blocks: usize,
    },
    /// The controller or the card failed.
    Host(Error),
    /// The card status a command returned reported an error: the R1 of the transfer command, or
    /// the status `CMD13` reads once a write is programmed.
    #[non_exhaustive]
    Status {
        /// The index of the command whose response carried the status.
        command: u8,
        /// The card status in that command's R1 response.
        card_status: u32,
    },
}

impl core::fmt::Display for BlockTransferError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::NoBlocks => f.write_str("the buffer holds no block"),
            Self::TooManyBlocks { blocks } => write!(
                f,
                "{blocks} blocks are more than the {MAXIMUM_BLOCKS_PER_COMMAND} one command moves"
            ),
            Self::OutOfRange {
                logical_block_address,
                blocks,
            } => write!(
                f,
                "the range of {} from block {logical_block_address} runs past the card's last block",
                BlockCount(*blocks)
            ),
            Self::PastCommandArgument {
                logical_block_address,
                blocks,
            } => write!(
                f,
                "the range of {} from block {logical_block_address} runs past what a 32-bit command argument reaches",
                BlockCount(*blocks)
            ),
            Self::Host(_) => f.write_str("the transfer failed"),
            Self::Status {
                command,
                card_status,
            } => {
                write!(
                    f,
                    "CMD{command} reported a card error (status {card_status:#x})"
                )
            }
        }
    }
}

impl core::error::Error for BlockTransferError {
    fn source(&self) -> Option<&(dyn core::error::Error + 'static)> {
        match self {
            Self::Host(source) => Some(source),
            Self::NoBlocks
            | Self::TooManyBlocks { .. }
            | Self::OutOfRange { .. }
            | Self::PastCommandArgument { .. }
            | Self::Status { .. } => None,
        }
    }
}

/// The most blocks one command moves: `BYTCNT` is a 32-bit byte count.
const MAXIMUM_BLOCKS_PER_COMMAND: u32 = u32::MAX / BLOCK_BYTES as u32;

/// A count of blocks, printed with the noun that agrees with it.
struct BlockCount(usize);

impl core::fmt::Display for BlockCount {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self.0 {
            1 => f.write_str("1 block"),
            blocks => write!(f, "{blocks} blocks"),
        }
    }
}

/// **Can `count` blocks from `logical_block_address` be addressed on `card`?** Inside the card, and
/// inside what the command's 32-bit argument reaches.
#[cfg(any(test, kani))]
#[must_use]
pub(crate) const fn can_address_blocks(
    card_blocks: u64,
    block_addressed: bool,
    logical_block_address: u64,
    count: u64,
) -> bool {
    is_inside_card(card_blocks, logical_block_address, count)
        && is_inside_command_argument(block_addressed, logical_block_address, count)
}

/// **Are `count` blocks from `logical_block_address` on a card of `card_blocks`?** At least one,
/// and none past the last.
const fn is_inside_card(card_blocks: u64, logical_block_address: u64, count: u64) -> bool {
    match logical_block_address.checked_add(count) {
        Some(end) => count != 0 && end <= card_blocks,
        None => false,
    }
}

/// **Does the command's 32-bit argument reach the end of `count` blocks from
/// `logical_block_address`?** Block 2^32 on a block-addressed card, the byte at four gigabytes
/// on a byte-addressed one.
const fn is_inside_command_argument(
    block_addressed: bool,
    logical_block_address: u64,
    count: u64,
) -> bool {
    // A sum past `u64::MAX` is past either limit, so saturating keeps the answer.
    let end = logical_block_address.saturating_add(count);
    if block_addressed {
        end <= 1 << 32
    } else {
        end <= (1 << 32) / BLOCK_BYTES as u64
    }
}

fn data_command(argument: u32, blocks: u32, write: bool) -> Command {
    let index = match (write, blocks) {
        (false, 1) => command::READ_SINGLE_BLOCK,
        (false, _) => command::READ_MULTIPLE_BLOCK,
        (true, 1) => command::WRITE_BLOCK,
        (true, _) => command::WRITE_MULTIPLE_BLOCK,
    };
    Command::with_data(
        index,
        argument,
        Response::R1,
        Data {
            block_size_bytes: BLOCK_BYTES as u32,
            blocks,
            is_write: write,
        },
    )
}

/// The block count and the address argument of a transfer of `count` blocks, once both are
/// admitted.
fn check(
    count: usize,
    card: &Card,
    logical_block_address: u64,
) -> Result<(u32, u32), BlockTransferError> {
    if count == 0 {
        return Err(BlockTransferError::NoBlocks);
    }
    let blocks = count as u64;
    if blocks > u64::from(MAXIMUM_BLOCKS_PER_COMMAND) {
        return Err(BlockTransferError::TooManyBlocks { blocks: count });
    }
    if !is_inside_card(card.blocks, logical_block_address, blocks) {
        return Err(BlockTransferError::OutOfRange {
            logical_block_address,
            blocks: count,
        });
    }
    // A range the command argument reaches starts below 2^32 blocks on a block-addressed card and
    // below 2^23 on a byte-addressed one, so its argument always fits.
    // `an_admitted_range_is_inside_the_card_and_the_command_argument` proves the bound for
    // `can_address_blocks`, which is `is_inside_card` and `is_inside_command_argument` together:
    // the two checks this function makes.
    match card.block_address_argument(logical_block_address) {
        Some(argument)
            if is_inside_command_argument(card.block_addressed, logical_block_address, blocks) =>
        {
            Ok((blocks as u32, argument))
        }
        _ => Err(BlockTransferError::PastCommandArgument {
            logical_block_address,
            blocks: count,
        }),
    }
}

/// **Read whole blocks from `logical_block_address` into `buffer`**, one command: `CMD17` for one
/// block, `CMD18` with the automatic stop for more.
///
/// The buffer is a slice of blocks, so it always holds a whole number of them. A caller with
/// bytes takes the blocks out of them with [`slice::as_chunks_mut`]:
///
/// ```
/// # #[cfg(not(feature = "simulator"))] fn main() {}
/// # #[cfg(feature = "simulator")] fn main() {
/// # use designware_mobile_storage::{SimulatedHostController, host_controller::HostController};
/// use designware_mobile_storage::sd::{self, BLOCK_BYTES, BusWidth, CardKind};
///
/// # let simulator = SimulatedHostController::new(CardKind::SdHighCapacity, 8192);
/// # let (mut host, _identity) = HostController::new(simulator, 50_000_000, None).unwrap();
/// let card = sd::identify(&mut host, BusWidth::Four).unwrap();
/// let mut bytes = [0u8; 4 * BLOCK_BYTES];
/// let (blocks, rest) = bytes.as_chunks_mut::<BLOCK_BYTES>();
/// assert!(rest.is_empty());
/// sd::read_blocks(&mut host, &card, 8, blocks).unwrap();
/// # }
/// ```
///
/// # Errors
///
/// Before anything is sent:
///
/// - [`BlockTransferError::NoBlocks`] if `buffer` is empty.
/// - [`BlockTransferError::TooManyBlocks`] if it holds more blocks than one command moves.
/// - [`BlockTransferError::OutOfRange`] if the range runs past the card's last block.
/// - [`BlockTransferError::PastCommandArgument`] if it is on the card but past what the command's
///   32-bit argument reaches.
///
/// Then:
///
/// - [`BlockTransferError::Host`] with the controller's [`Error`] from
///   [`HostController::read_data`].
/// - [`BlockTransferError::Status`] if the card's R1 response reports an error.
pub fn read_blocks<R: RegisterWindowAndClock, D: DirectMemoryAccessRegion>(
    host: &mut HostController<R, D>,
    card: &Card,
    logical_block_address: u64,
    buffer: &mut [[u8; BLOCK_BYTES]],
) -> Result<(), BlockTransferError> {
    let (blocks, argument) = check(buffer.len(), card, logical_block_address)?;
    let transfer = data_command(argument, blocks, false);
    let r1 = host
        .read_data(&transfer, buffer.as_flattened_mut())
        .map_err(BlockTransferError::Host)?;
    if r1[0] & R1_ERROR_MASK != 0 {
        return Err(BlockTransferError::Status {
            command: transfer.index,
            card_status: r1[0],
        });
    }
    Ok(())
}

/// **Write whole blocks from `buffer` at `logical_block_address`**, one command: `CMD24` or
/// `CMD25`, then wait for the card to finish programming.
///
/// # Errors
///
/// As [`read_blocks`], with [`HostController::write_data`] in place of `read_data`; and after the
/// data, [`BlockTransferError::Host`] if `CMD13` fails, or [`BlockTransferError::Status`] if the
/// status it returns reports an error.
pub fn write_blocks<R: RegisterWindowAndClock, D: DirectMemoryAccessRegion>(
    host: &mut HostController<R, D>,
    card: &Card,
    logical_block_address: u64,
    buffer: &[[u8; BLOCK_BYTES]],
) -> Result<(), BlockTransferError> {
    let (blocks, argument) = check(buffer.len(), card, logical_block_address)?;
    let transfer = data_command(argument, blocks, true);
    let r1 = host
        .write_data(&transfer, buffer.as_flattened())
        .map_err(BlockTransferError::Host)?;
    if r1[0] & R1_ERROR_MASK != 0 {
        return Err(BlockTransferError::Status {
            command: transfer.index,
            card_status: r1[0],
        });
    }
    // The card has the data; ask whether it took it (a write error is reported in the status
    // after the transfer, not in the R1 that started it).
    let status = host
        .send_command(&Command::new(
            command::SEND_STATUS,
            card.relative_card_address_argument(),
            Response::R1,
        ))
        .map_err(BlockTransferError::Host)?[0];
    if status & R1_ERROR_MASK != 0 {
        return Err(BlockTransferError::Status {
            command: command::SEND_STATUS,
            card_status: status,
        });
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn card(blocks: u64, block_addressed: bool) -> Card {
        Card {
            kind: CardKind::SdHighCapacity,
            relative_card_address: 1,
            operation_conditions: 0,
            card_id_raw: [0; 4],
            card_specific_data_raw: [0; 4],
            extended_card_specific_data_raw: None,
            card_id: CardId::from_sd_register(&[0; 4]),
            blocks,
            block_addressed,
            bus_width: BusWidth::Four,
            clock_hertz: TRANSFER_HERTZ,
        }
    }

    /// Each getter reads its own field, so no two are crossed and none reads a constant.
    #[test]
    fn a_card_reads_back_each_value_it_holds() {
        let mut register = [0u8; BLOCK_BYTES];
        register[212..216].copy_from_slice(&0x0102_0304u32.to_le_bytes());
        register[183] = 6;
        let card = Card {
            kind: CardKind::MultimediaCard,
            relative_card_address: 0x1234,
            operation_conditions: 0xc0ff_8080,
            card_id_raw: [1, 2, 3, 4],
            card_specific_data_raw: [5, 6, 7, 8],
            extended_card_specific_data_raw: Some(register),
            card_id: CardId::from_sd_register(&[0, 0, 0, 0x1b00_0000]),
            blocks: 0x0123_4567_89ab,
            block_addressed: true,
            bus_width: BusWidth::Four,
            clock_hertz: 24_000_000,
        };
        assert_eq!(card.kind(), CardKind::MultimediaCard);
        assert_eq!(card.relative_card_address(), 0x1234);
        assert_eq!(card.operation_conditions(), 0xc0ff_8080);
        assert_eq!(card.card_id_raw(), [1, 2, 3, 4]);
        assert_eq!(card.card_specific_data_raw(), [5, 6, 7, 8]);
        assert_eq!(card.extended_card_specific_data_raw(), Some(&register));
        let extended = card.extended_card_specific_data().unwrap();
        assert_eq!(extended.sector_count(), 0x0102_0304);
        assert_eq!(extended.bus_width(), 6);
        assert_eq!(
            extended.bus_width_mode(),
            card::ExtendedCardSpecificDataBusWidthMode::EightBitDoubleDataRate
        );
        assert_eq!(card.card_id().manufacturer, 0x1b);
        assert_eq!(card.blocks(), 0x0123_4567_89ab);
        assert!(card.is_block_addressed());
        assert!(
            !Card {
                block_addressed: false,
                ..card
            }
            .is_block_addressed()
        );
        assert_eq!(card.bus_width(), BusWidth::Four);
        assert_eq!(card.clock_hertz(), 24_000_000);
        // A card no EXT_CSD read ran for reports none, decoded and raw alike.
        let without_register = Card {
            extended_card_specific_data_raw: None,
            ..card
        };
        assert_eq!(without_register.extended_card_specific_data(), None);
        assert_eq!(without_register.extended_card_specific_data_raw(), None);
    }

    /// The widths a card bus has round-trip through their line counts, and no other count is one.
    #[test]
    fn a_bus_width_is_one_four_or_eight_lines_and_nothing_else() {
        for width in [BusWidth::One, BusWidth::Four, BusWidth::Eight] {
            assert_eq!(BusWidth::from_lines(width.lines()), Some(width));
        }
        assert_eq!(BusWidth::Eight.lines(), 8);
        for lines in [0, 2, 3, 5, 7, 9, 16, u8::MAX] {
            assert_eq!(BusWidth::from_lines(lines), None);
        }
        assert!(BusWidth::One < BusWidth::Four && BusWidth::Four < BusWidth::Eight);
    }

    #[test]
    fn the_last_block_is_in_range_and_the_one_after_it_is_not() {
        assert!(can_address_blocks(10, true, 9, 1));
        assert!(!can_address_blocks(10, true, 9, 2));
        assert!(!can_address_blocks(10, true, 10, 1));
    }

    /// One command moves at most `u32::MAX / 512` blocks, because `BYTCNT` is a 32-bit byte count.
    /// `check` is given block counts it is never handed a buffer of, so nothing is allocated.
    #[test]
    fn one_command_moves_no_more_blocks_than_a_32_bit_byte_count_holds() {
        let huge = card(1 << 40, true);
        let most = (u32::MAX / BLOCK_BYTES as u32) as usize;
        assert_eq!(most, 8_388_607);
        assert_eq!(check(most, &huge, 0), Ok((most as u32, 0)));
        assert_eq!(
            check(most + 1, &huge, 0),
            Err(BlockTransferError::TooManyBlocks { blocks: most + 1 })
        );
        assert_eq!(
            check(most + 2, &huge, 0),
            Err(BlockTransferError::TooManyBlocks { blocks: most + 2 })
        );
        assert_eq!(check(512, &huge, 0), Ok((512, 0)));
    }

    /// The argument is the block on a block-addressed card and its first byte on a byte-addressed
    /// one, and `None` once that no longer fits 32 bits, including the logical block addresses at
    /// and above 2^55 whose byte address does not fit 64 bits either.
    #[test]
    fn a_block_address_argument_is_none_once_it_does_not_fit_32_bits() {
        let blocks = card(1 << 40, true);
        assert_eq!(blocks.block_address_argument(7), Some(7));
        assert_eq!(
            blocks.block_address_argument(u64::from(u32::MAX)),
            Some(u32::MAX)
        );
        assert_eq!(blocks.block_address_argument(1 << 32), None);
        let bytes = card(1 << 40, false);
        assert_eq!(bytes.block_address_argument(3), Some(3 * 512));
        let last = (1 << 32) / BLOCK_BYTES as u64 - 1;
        assert_eq!(
            bytes.block_address_argument(last),
            Some(u32::MAX - (BLOCK_BYTES as u32 - 1))
        );
        assert_eq!(bytes.block_address_argument(last + 1), None);
        assert_eq!(bytes.block_address_argument(1 << 55), None);
        assert_eq!(bytes.block_address_argument(u64::MAX), None);
        assert_eq!(
            check(1, &bytes, last + 1),
            Err(BlockTransferError::PastCommandArgument {
                logical_block_address: last + 1,
                blocks: 1
            })
        );
    }

    /// A range past the card's last block is out of range; a range on the card past what the
    /// command's argument reaches is refused for that. A byte-addressed card may report up to
    /// 2^27 blocks (`READ_BL_LEN` up to 15), more than the 2^23 a 32-bit byte address reaches.
    #[test]
    fn a_range_past_the_card_and_a_range_past_the_command_argument_are_told_apart() {
        let limit = (1u64 << 32) / BLOCK_BYTES as u64;
        let bytes = card(1 << 27, false);
        assert_eq!(check(2, &bytes, limit - 2), Ok((2, u32::MAX - 1023)));
        for (first, count) in [(limit - 1, 2), (limit, 1), ((1 << 27) - 1, 1)] {
            assert_eq!(
                check(count, &bytes, first),
                Err(BlockTransferError::PastCommandArgument {
                    logical_block_address: first,
                    blocks: count
                })
            );
        }
        for (first, count) in [((1 << 27) - 1, 2), (1 << 27, 1), (u64::MAX, 1)] {
            assert_eq!(
                check(count, &bytes, first),
                Err(BlockTransferError::OutOfRange {
                    logical_block_address: first,
                    blocks: count
                })
            );
        }
        let blocks = card(1 << 33, true);
        assert_eq!(check(1, &blocks, u64::from(u32::MAX)), Ok((1, u32::MAX)));
        assert_eq!(
            check(2, &blocks, u64::from(u32::MAX)),
            Err(BlockTransferError::PastCommandArgument {
                logical_block_address: u64::from(u32::MAX),
                blocks: 2
            })
        );
    }
}
