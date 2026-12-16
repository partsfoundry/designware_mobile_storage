//! **What a card says about itself**: the OCR, the card identification data (CID), the CSD, the R1 status word and the eMMC
//! `EXT_CSD`, decoded. Bit positions are the SD Physical Layer Simplified Specification's (version
//! 9.10, sections 5.1 to 5.3 and 4.10.1) and `JEDEC JESD84-B51`'s for eMMC, in the spec's own
//! numbering, which OpenBSD's `MMC_RSP_BITS` (`sys/dev/sdmmc/sdmmcreg.h`) also takes. Unlike
//! OpenBSD's `dwmmc.c`, which drops the checksum byte first, a long response is held as four words
//! `[RESP0, RESP1, RESP2, RESP3]`, bit 0 of `RESP0` being the register's bit 0 (the always-one end
//! bit, with the 7-bit cyclic redundancy check (CRC) in bits 7:1).
//!
//! Nothing here can fail on hostile input. A card is a device on the far side of a bus and its
//! registers are data, so every decoder is total and every capacity is computed without overflow.
//!
//! # Example
//!
//! Name the card [`identify`](crate::sd::identify) brought up, and ask whether it is ready for
//! data: `CMD13` answers with the R1 status word, whose error bits [`R1_ERROR_MASK`] covers. The
//! simulator the `simulator` feature turns on stands in for the controller.
//!
//! ```
//! # #[cfg(not(feature = "simulator"))] fn main() {}
//! # #[cfg(feature = "simulator")] fn main() {
//! use designware_mobile_storage::SimulatedHostController;
//! use designware_mobile_storage::card::{R1_ERROR_MASK, R1_READY_FOR_DATA};
//! use designware_mobile_storage::command::{Command, Response, SEND_STATUS};
//! use designware_mobile_storage::host_controller::HostController;
//! use designware_mobile_storage::sd::{self, BusWidth, CardKind};
//!
//! let registers = SimulatedHostController::new(CardKind::SdHighCapacity, 8192);
//! let (mut host, _identity) = HostController::new(registers, 50_000_000, None).unwrap();
//! let card = sd::identify(&mut host, BusWidth::Four).unwrap();
//! println!("manufacturer {:#04x}", card.card_id().manufacturer);
//!
//! // The relative card address goes in the argument's upper half.
//! let argument = u32::from(card.relative_card_address()) << 16;
//! let status = host
//!     .send_command(&Command::new(SEND_STATUS, argument, Response::R1))
//!     .unwrap()[0];
//! assert_eq!(status & R1_ERROR_MASK, 0);
//! assert_ne!(status & R1_READY_FOR_DATA, 0);
//! # }
//! ```

/// The operation conditions register's (OCR) power-up-complete bit: clear while the card is still
/// busy initializing.
#[doc(alias = "ocr")]
pub(crate) const OPERATION_CONDITIONS_BUSY_DONE: u32 = 1 << 31;
/// The OCR's card capacity status (SD) or access mode (on eMMC, bits 30:29 = `0b10`): set on a
/// high-capacity card, which is addressed in 512-byte blocks rather than bytes.
#[doc(alias = "ocr")]
pub(crate) const OPERATION_CONDITIONS_HIGH_CAPACITY: u32 = 1 << 30;
/// The voltage window this host offers, 3.2 to 3.4 V: OpenBSD's `dwmmc_host_ocr`. The JH7110's
/// card slot is wired for 3.3 V and nothing here switches it.
#[doc(alias = "ocr")]
pub(crate) const OPERATION_CONDITIONS_VOLTAGE_WINDOW: u32 = (1 << 20) | (1 << 21);
/// `ACMD41`'s argument: high capacity supported, and the window.
#[doc(alias = "ocr")]
pub(crate) const SD_OPERATION_CONDITIONS_ARGUMENT: u32 =
    OPERATION_CONDITIONS_HIGH_CAPACITY | OPERATION_CONDITIONS_VOLTAGE_WINDOW;
/// eMMC `CMD1`'s argument: sector access mode (bits 30:29 = `0b10`), 2.7 to 3.6 V (bits 23:15)
/// and the low-voltage bit 7, each as OpenBSD's `sdmmcreg.h` names it (`MMC_OCR_*`).
#[doc(alias = "ocr")]
pub(crate) const MULTIMEDIA_CARD_OPERATION_CONDITIONS_ARGUMENT: u32 = 0x40ff_8080;
/// `CMD8` (`SEND_IF_COND`)'s interface condition argument: 2.7 to 3.6 V (`0x1`) and the check
/// pattern `0xaa`. A card that understands it echoes both.
#[doc(alias = "if_cond")]
pub(crate) const INTERFACE_CONDITION_ARGUMENT: u32 = 0x1aa;

/// **Card status errors** (SD section 4.10.1): the R1 bits of type `E` (error) there and in
/// FreeBSD's `mmcreg.h`: out of range, address, block length, erase sequence and parameter,
/// write-protect violation, lock failure, CRC, illegal command, error correction code (ECC),
/// controller error, unknown error, CSD overwrite, write-protect erase skip, and the authentication
/// sequence error. `CARD_IS_LOCKED` (bit 25) is a state, not an error, and is not in the mask.
#[doc(alias = "card status errors")]
pub const R1_ERROR_MASK: u32 = 0xfdf9_8008;
/// **Ready for data, card status bit 8** (OpenBSD's `MMC_R1_READY_FOR_DATA`, SD section 4.10.1):
/// the R1 bit saying the card is ready for data.
#[doc(alias = "ready for data")]
pub const R1_READY_FOR_DATA: u32 = 1 << 8;

/// **Bits `[start, start + width_bits)` of a 128-bit register** held as four words, low word first.
/// `width_bits` above 32 is clamped to 32; positions past bit 127 read as zero.
#[must_use]
pub(crate) const fn extract_bits(register: &[u32; 4], start: u32, width_bits: u32) -> u32 {
    let width_bits = if width_bits > 32 { 32 } else { width_bits };
    if width_bits == 0 || start >= 128 {
        return 0;
    }
    let word = (start / 32) as usize;
    let shift = start % 32;
    let mut v = (register[word] as u64) >> shift;
    if shift + width_bits > 32 && word + 1 < 4 {
        v |= (register[word + 1] as u64) << (32 - shift);
    }
    let mask = if width_bits == 32 {
        0xffff_ffff
    } else {
        (1u64 << width_bits) - 1
    };
    (v & mask) as u32
}

/// **The card-specific data register (CSD)**, decoded to the two facts this driver uses: SD
/// Physical Layer Simplified Specification section 5.3, `JESD84-B51` section 7.3 for eMMC.
#[doc(alias = "csd")]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct CardSpecificData {
    /// The structure version, bits 127:126: 0 standard capacity, 1 high or extended capacity
    /// (SDHC and `SDXC`), 2 ultra capacity (`SDUC`). For eMMC it is a different field with different
    /// meaning; see [`CardSpecificData::from_sd_register`]'s caller.
    pub(crate) structure: u32,
    /// Capacity in 512-byte blocks, or 0 when the structure is one this driver does not decode.
    pub(crate) blocks: u64,
}

impl CardSpecificData {
    /// **Decode an SD card's CSD.**
    #[must_use]
    pub(crate) const fn from_sd_register(register: &[u32; 4]) -> CardSpecificData {
        let structure = extract_bits(register, 126, 2);
        let blocks = match structure {
            // (C_SIZE + 1) * 2^(C_SIZE_MULT + 2) blocks of 2^READ_BL_LEN bytes. READ_BL_LEN is 9,
            // 10 or 11 on every card made; anything from 9 to 15 is decoded and a smaller one
            // refused rather than divided.
            0 => {
                let device_size = extract_bits(register, 62, 12) as u64;
                let size_multiplier = extract_bits(register, 47, 3);
                let read_block_length_exponent = extract_bits(register, 80, 4);
                if read_block_length_exponent < 9 {
                    0
                } else {
                    (device_size + 1) << (size_multiplier + 2 + read_block_length_exponent - 9)
                }
            }
            // (C_SIZE + 1) * 512 KiB, C_SIZE 22 bits.
            1 => (extract_bits(register, 48, 22) as u64 + 1) * 1024,
            // SDUC: the same, C_SIZE 28 bits.
            2 => (extract_bits(register, 48, 28) as u64 + 1) * 1024,
            _ => 0,
        };
        CardSpecificData { structure, blocks }
    }

    /// **Decode an eMMC's CSD**, which gives a capacity only up to 2 gigabytes. Above that `C_SIZE` reads
    /// `0xfff` and the true count is `EXT_CSD`'s [`extended_card_specific_data_sectors`]. The
    /// layout of the size fields is the same as SD's version 1.
    #[must_use]
    pub(crate) const fn multimedia_card(register: &[u32; 4]) -> CardSpecificData {
        let mut card_specific_data = CardSpecificData::from_sd_register(register);
        let device_size = extract_bits(register, 62, 12) as u64;
        let size_multiplier = extract_bits(register, 47, 3);
        let read_block_length_exponent = extract_bits(register, 80, 4);
        card_specific_data.blocks = if read_block_length_exponent < 9 {
            0
        } else {
            (device_size + 1) << (size_multiplier + 2 + read_block_length_exponent - 9)
        };
        card_specific_data
    }
}

/// **The card identification register (CID)**, decoded to what a transcript should name: SD
/// Physical Layer Simplified Specification section 5.2, `JESD84-B51` section 7.2 for eMMC.
///
/// A later release may decode more of the register, such as the manufacturing date, so the struct
/// is not built outside this crate; its fields stay readable.
#[doc(alias = "cid")]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub struct CardId {
    /// Manufacturer identifier, bits 127:120.
    pub manufacturer: u8,
    /// Product name: five ASCII bytes for SD (bits 103:64), six for eMMC (bits 103:56), padded with
    /// zero.
    pub name: [u8; 6],
    /// Product serial number, bits 55:24 (SD) or 47:16 (eMMC).
    pub serial: u32,
}

impl CardId {
    /// Decode an SD card's CID.
    #[must_use]
    pub(crate) const fn from_sd_register(register: &[u32; 4]) -> CardId {
        let mut name = [0u8; 6];
        let mut i = 0;
        while i < 5 {
            name[i] = extract_bits(register, 96 - 8 * i as u32, 8) as u8;
            i += 1;
        }
        CardId {
            manufacturer: extract_bits(register, 120, 8) as u8,
            name,
            serial: extract_bits(register, 24, 32),
        }
    }

    /// Decode an eMMC's CID.
    #[must_use]
    pub(crate) const fn multimedia_card(register: &[u32; 4]) -> CardId {
        let mut name = [0u8; 6];
        let mut i = 0;
        while i < 6 {
            name[i] = extract_bits(register, 96 - 8 * i as u32, 8) as u8;
            i += 1;
        }
        CardId {
            manufacturer: extract_bits(register, 120, 8) as u8,
            name,
            serial: extract_bits(register, 16, 32),
        }
    }
}

// A CID decoded at compile time, as an SD card's and as an eMMC's: bytes 0x03, "SDSL32G", 0x80
// and on, most significant first. Each decode walks its name with a counter, so a decoder whose
// counter stops moving never ends; evaluated here, that is a build error rather than a test that
// runs until it is killed. The constant-assertion lint is off on purpose: the compiler checking
// a constant is the point.
const CARD_ID_EXAMPLE: [u32; 4] = [0x7801_2345, 0x8012_3456, 0x4c33_3247, 0x0353_4453];
#[allow(clippy::assertions_on_constants)]
const _: () = {
    let sd = CardId::from_sd_register(&CARD_ID_EXAMPLE);
    assert!(sd.manufacturer == 0x03 && sd.serial == 0x1234_5678);
    assert!(
        sd.name[0] == b'S'
            && sd.name[1] == b'L'
            && sd.name[2] == b'3'
            && sd.name[3] == b'2'
            && sd.name[4] == b'G'
            && sd.name[5] == 0
    );
    let multimedia_card = CardId::multimedia_card(&CARD_ID_EXAMPLE);
    assert!(multimedia_card.manufacturer == 0x03 && multimedia_card.serial == 0x3456_7801);
    assert!(
        multimedia_card.name[0] == b'S'
            && multimedia_card.name[1] == b'L'
            && multimedia_card.name[2] == b'3'
            && multimedia_card.name[3] == b'2'
            && multimedia_card.name[4] == b'G'
            && multimedia_card.name[5] == 0x80
    );
};

/// The extended card-specific data register's (`EXT_CSD`) `SEC_COUNT`, bytes 212 to 215,
/// little-endian: an eMMC's capacity in 512-byte sectors. Zero for a buffer too short to hold it.
#[doc(alias = "ext_csd")]
#[must_use]
pub(crate) fn extended_card_specific_data_sectors(extended_card_specific_data: &[u8]) -> u64 {
    match extended_card_specific_data.get(212..216) {
        Some(b) => u32::from_le_bytes([b[0], b[1], b[2], b[3]]) as u64,
        None => 0,
    }
}

/// **The bus mode `BUS_WIDTH` selects**, `JEDEC JESD84-B51` Table 145 read over bits 3:0 of byte
/// 183: 0 is 1-bit, 1 is 4-bit, 2 is 8-bit, 5 is 4-bit double data rate and 6 is 8-bit double
/// data rate. Bit 7 is the enhanced strobe flag and bits 6:4 are reserved, so neither changes
/// the mode. Any other low nibble is reserved and reads as [`Reserved`](Self::Reserved); the raw
/// byte stays readable beside the mode, so a reserved value still shows.
///
/// A later release may name a mode this table reserves, so the enum is not built outside this
/// crate and a `match` on it needs a wildcard arm.
#[doc(alias = "bus width")]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum ExtendedCardSpecificDataBusWidthMode {
    /// Low nibble 0: one data line.
    OneBit,
    /// Low nibble 1: four data lines.
    FourBit,
    /// Low nibble 2: eight data lines.
    EightBit,
    /// Low nibble 5: four data lines, double data rate.
    FourBitDoubleDataRate,
    /// Low nibble 6: eight data lines, double data rate.
    EightBitDoubleDataRate,
    /// Any other low nibble: reserved by the standard the register was read against.
    Reserved,
}

impl ExtendedCardSpecificDataBusWidthMode {
    /// **The mode a `BUS_WIDTH` byte selects**, over bits 3:0.
    #[must_use]
    pub(crate) const fn from_bus_width_byte(bus_width_byte: u8) -> Self {
        match bus_width_byte & 0x0f {
            0 => ExtendedCardSpecificDataBusWidthMode::OneBit,
            1 => ExtendedCardSpecificDataBusWidthMode::FourBit,
            2 => ExtendedCardSpecificDataBusWidthMode::EightBit,
            5 => ExtendedCardSpecificDataBusWidthMode::FourBitDoubleDataRate,
            6 => ExtendedCardSpecificDataBusWidthMode::EightBitDoubleDataRate,
            _ => ExtendedCardSpecificDataBusWidthMode::Reserved,
        }
    }
}

/// **The extended card-specific data register (`EXT_CSD`), decoded** to the fields a transcript
/// names beside the one the driver uses: `JEDEC JESD84-B51` byte offsets, as the bench that
/// asked for this register prints them.
///
/// A later release may decode more of the register, so the struct is not built outside this
/// crate, and a decoded value is read through one accessor each. The enum
/// [`BusWidth`](crate::sd::BusWidth) names a bus in lines, which is not a mode: `BUS_WIDTH` also
/// names the double data rate modes, so its parsed form is the separate
/// [`ExtendedCardSpecificDataBusWidthMode`].
#[doc(alias = "ext_csd")]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub struct ExtendedCardSpecificData {
    /// `SEC_COUNT`, bytes 212 to 215, little-endian: the capacity in 512-byte sectors, held in a
    /// `u64` as [`Card::blocks`](crate::sd::Card::blocks) is.
    sector_count: u64,
    /// `EXT_CSD_REV`, byte 192.
    revision: u8,
    /// `DEVICE_TYPE`, byte 196: the bus speed modes the device supports.
    device_type: u8,
    /// `BUS_WIDTH`, byte 183, raw: bits 3:0 select the mode
    /// [`bus_width_mode`](Self::bus_width_mode) names, bit 7 is the enhanced strobe flag and
    /// bits 6:4 are reserved.
    bus_width: u8,
    /// `HS_TIMING`, byte 185.
    high_speed_timing: u8,
    /// `PARTITION_CONFIG` (`JEDEC JESD84-B51`, byte 179): which partition boots and which one
    /// access reaches. The register's own spelling is the doc alias; the names round ratified
    /// `partition_configuration` (2026-12-15, UTC).
    partition_configuration: u8,
    /// `BOOT_SIZE_MULT` (`boot_size_multiplier`, `JEDEC JESD84-B51`), byte 226: each boot
    /// partition is this many units of 128 KiB.
    #[doc(alias = "boot size multiplier")]
    boot_size_multiplier: u8,
    /// `RPMB_SIZE_MULT` (`replay_protected_size_multiplier`, `JEDEC JESD84-B51`), byte 168: the
    /// replay protected partition in units of 128 KiB.
    #[doc(alias = "replay protected size multiplier")]
    replay_protected_size_multiplier: u8,
}

impl ExtendedCardSpecificData {
    /// **`SEC_COUNT`, bytes 212 to 215**: the capacity in 512-byte sectors.
    #[must_use]
    pub const fn sector_count(&self) -> u64 {
        self.sector_count
    }

    /// **`EXT_CSD_REV`, byte 192**: the revision of the extended card-specific data register.
    #[must_use]
    pub const fn revision(&self) -> u8 {
        self.revision
    }

    /// **`DEVICE_TYPE`, byte 196**: the bus speed modes the device supports.
    #[must_use]
    pub const fn device_type(&self) -> u8 {
        self.device_type
    }

    /// **`BUS_WIDTH`, byte 183, raw**: bits 3:0 select the mode
    /// [`bus_width_mode`](Self::bus_width_mode) names, bit 7 is the enhanced strobe flag and
    /// bits 6:4 are reserved.
    #[must_use]
    pub const fn bus_width(&self) -> u8 {
        self.bus_width
    }

    /// **`HS_TIMING`, byte 185**.
    #[must_use]
    pub const fn high_speed_timing(&self) -> u8 {
        self.high_speed_timing
    }

    /// **`PARTITION_CONFIG`, byte 179**: which partition boots and which one access reaches.
    #[doc(alias = "PARTITION_CONFIG")]
    #[must_use]
    pub const fn partition_configuration(&self) -> u8 {
        self.partition_configuration
    }

    /// **`BOOT_SIZE_MULT`, byte 226**: each boot partition is this many units of 128 KiB.
    #[doc(alias = "boot size multiplier")]
    #[must_use]
    pub const fn boot_size_multiplier(&self) -> u8 {
        self.boot_size_multiplier
    }

    /// **`RPMB_SIZE_MULT`, byte 168**: the replay protected partition in units of 128 KiB.
    #[doc(alias = "replay protected size multiplier")]
    #[must_use]
    pub const fn replay_protected_size_multiplier(&self) -> u8 {
        self.replay_protected_size_multiplier
    }

    /// **Decode the register from its 512 bytes.** Every field is a byte at a fixed offset, or
    /// the four `SEC_COUNT` bytes, so no offset here can run past the array.
    #[must_use]
    pub(crate) const fn from_register(register: &[u8; 512]) -> ExtendedCardSpecificData {
        ExtendedCardSpecificData {
            sector_count: u32::from_le_bytes([
                register[212],
                register[213],
                register[214],
                register[215],
            ]) as u64,
            revision: register[192],
            device_type: register[196],
            bus_width: register[183],
            high_speed_timing: register[185],
            partition_configuration: register[179],
            boot_size_multiplier: register[226],
            replay_protected_size_multiplier: register[168],
        }
    }

    /// **The bus mode the raw [`bus_width`](Self::bus_width) byte selects.**
    #[must_use]
    pub const fn bus_width_mode(&self) -> ExtendedCardSpecificDataBusWidthMode {
        ExtendedCardSpecificDataBusWidthMode::from_bus_width_byte(self.bus_width)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A 32 gigabytes SDHC card: structure 1, `C_SIZE` (bits 69:48) `60_947`.
    #[test]
    fn a_32_gigabyte_high_capacity_card_specific_data() {
        let csd = [0, 60_947u32 << 16, 0, 1 << 30];
        assert_eq!(
            CardSpecificData::from_sd_register(&csd).blocks,
            60_948 * 1024
        );
    }

    fn put(r: &mut [u32; 4], start: u32, len: u32, v: u32) {
        for i in 0..len {
            let bit = start + i;
            let w = (bit / 32) as usize;
            let mask = 1u32 << (bit % 32);
            if (v >> i) & 1 == 1 {
                r[w] |= mask;
            } else {
                r[w] &= !mask;
            }
        }
    }

    #[test]
    fn a_field_that_straddles_two_words_is_read_whole() {
        let mut r = [0u32; 4];
        put(&mut r, 62, 12, 0xabc);
        assert_eq!(extract_bits(&r, 62, 12), 0xabc);
        put(&mut r, 120, 8, 0x1b);
        assert_eq!(extract_bits(&r, 120, 8), 0x1b);
        assert_eq!(extract_bits(&r, 128, 8), 0);
        assert_eq!(extract_bits(&r, 0, 0), 0);
    }

    #[test]
    fn a_standard_capacity_card_is_sized_from_three_fields() {
        // A 2 GB card: C_SIZE 4095, C_SIZE_MULT 7, READ_BL_LEN 10.
        let mut r = [0u32; 4];
        put(&mut r, 126, 2, 0);
        put(&mut r, 62, 12, 4095);
        put(&mut r, 47, 3, 7);
        put(&mut r, 80, 4, 10);
        assert_eq!(
            CardSpecificData::from_sd_register(&r).blocks * 512,
            2 * 1024 * 1024 * 1024
        );
    }

    #[test]
    fn a_read_block_length_below_512_is_refused_rather_than_shifted_negative() {
        let mut r = [0u32; 4];
        put(&mut r, 80, 4, 3);
        assert_eq!(CardSpecificData::from_sd_register(&r).blocks, 0);
        assert_eq!(CardSpecificData::multimedia_card(&r).blocks, 0);
    }

    #[test]
    fn an_extended_capacity_sd_card_is_sized_in_half_megabytes() {
        let mut r = [0u32; 4];
        put(&mut r, 126, 2, 1);
        put(&mut r, 48, 22, 0x3f_ffff);
        assert_eq!(
            CardSpecificData::from_sd_register(&r).blocks,
            0x40_0000 * 1024
        );
    }

    #[test]
    fn a_card_identification_names_its_maker_and_product() {
        let mut r = [0u32; 4];
        put(&mut r, 120, 8, 0x03);
        for (i, b) in b"SN32G".iter().enumerate() {
            put(&mut r, 96 - 8 * i as u32, 8, u32::from(*b));
        }
        put(&mut r, 24, 32, 0xdead_beef);
        let card_id = CardId::from_sd_register(&r);
        assert_eq!(card_id.manufacturer, 3);
        assert_eq!(&card_id.name[..5], b"SN32G");
        assert_eq!(card_id.serial, 0xdead_beef);
    }

    #[test]
    fn extended_card_specific_data_sector_count_is_little_endian_and_short_buffers_read_zero() {
        let mut e = [0u8; 512];
        e[212..216].copy_from_slice(&0x01d2_0000u32.to_le_bytes());
        assert_eq!(extended_card_specific_data_sectors(&e), 0x01d2_0000);
        assert_eq!(extended_card_specific_data_sectors(&e[..100]), 0);
    }

    /// Every field comes from its own byte offset, the sector count little-endian over all
    /// four bytes and each multiplier over its own byte, so a field read one byte early or
    /// late, or a count truncated to three bytes, reads a value this table does not hold.
    #[test]
    fn the_extended_card_specific_data_fields_come_from_their_byte_offsets() {
        let mut register = [0u8; 512];
        register[212..216].copy_from_slice(&0x89ab_cdefu32.to_le_bytes());
        register[192] = 0x11;
        register[196] = 0x22;
        register[183] = 0x06;
        register[185] = 0x33;
        register[179] = 0x44;
        register[226] = 0x55;
        register[168] = 0x66;
        let decoded = ExtendedCardSpecificData::from_register(&register);
        assert_eq!(
            (
                decoded.sector_count(),
                decoded.revision(),
                decoded.device_type(),
                decoded.bus_width(),
                decoded.high_speed_timing(),
                decoded.partition_configuration(),
                decoded.boot_size_multiplier(),
                decoded.replay_protected_size_multiplier(),
            ),
            (0x89ab_cdef, 0x11, 0x22, 0x06, 0x33, 0x44, 0x55, 0x66)
        );
        assert_eq!(
            decoded.bus_width_mode(),
            ExtendedCardSpecificDataBusWidthMode::EightBitDoubleDataRate
        );
    }

    /// The bus mode follows bits 3:0 alone: the enhanced strobe bit and the reserved bits
    /// above the nibble change nothing, every named nibble reads as its mode and every other
    /// nibble reads as reserved.
    #[test]
    fn the_extended_bus_width_mode_follows_its_low_nibble_and_reserves_the_rest() {
        use ExtendedCardSpecificDataBusWidthMode::*;
        for (byte, mode) in [
            (0x00, OneBit),
            (0x01, FourBit),
            (0x02, EightBit),
            (0x05, FourBitDoubleDataRate),
            (0x06, EightBitDoubleDataRate),
            (0x80, OneBit),
            (0x85, FourBitDoubleDataRate),
            (0x86, EightBitDoubleDataRate),
            (0x71, FourBit),
            (0xf2, EightBit),
            (0x03, Reserved),
            (0x04, Reserved),
            (0x07, Reserved),
            (0x08, Reserved),
            (0x0f, Reserved),
            (0x87, Reserved),
            (0xff, Reserved),
        ] {
            assert_eq!(
                ExtendedCardSpecificDataBusWidthMode::from_bus_width_byte(byte),
                mode,
                "byte {byte:#04x}"
            );
        }
        for byte in 0..=255u8 {
            assert_eq!(
                ExtendedCardSpecificDataBusWidthMode::from_bus_width_byte(byte),
                ExtendedCardSpecificDataBusWidthMode::from_bus_width_byte(byte & 0x0f),
                "byte {byte:#04x}"
            );
        }
    }

    /// Extreme registers decode to extreme fields: all zero is a zero sector count, zero
    /// multipliers and the 1-bit mode, and all ones is the largest sector count a 32-bit
    /// field holds, every byte field and both size multipliers at their largest, and a
    /// reserved bus mode.
    #[test]
    fn extreme_extended_card_specific_data_registers_decode_to_extreme_fields() {
        let zero = ExtendedCardSpecificData::from_register(&[0u8; 512]);
        assert_eq!(
            (
                zero.sector_count(),
                zero.revision(),
                zero.device_type(),
                zero.bus_width(),
                zero.high_speed_timing(),
                zero.partition_configuration(),
                zero.boot_size_multiplier(),
                zero.replay_protected_size_multiplier(),
            ),
            (0, 0, 0, 0, 0, 0, 0, 0)
        );
        assert_eq!(
            zero.bus_width_mode(),
            ExtendedCardSpecificDataBusWidthMode::OneBit
        );
        let ones = ExtendedCardSpecificData::from_register(&[0xffu8; 512]);
        assert_eq!(ones.sector_count(), u64::from(u32::MAX));
        assert_eq!(
            (
                ones.revision(),
                ones.device_type(),
                ones.bus_width(),
                ones.high_speed_timing(),
                ones.partition_configuration(),
                ones.boot_size_multiplier(),
                ones.replay_protected_size_multiplier(),
            ),
            (0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff)
        );
        assert_eq!(
            ones.bus_width_mode(),
            ExtendedCardSpecificDataBusWidthMode::Reserved
        );
    }

    #[test]
    fn r1_status_bits_and_errors() {
        assert_eq!(R1_READY_FOR_DATA & R1_ERROR_MASK, 0);
        // CARD_IS_LOCKED is not an error; ILLEGAL_COMMAND is.
        assert_eq!((1 << 25) & R1_ERROR_MASK, 0);
        assert_ne!((1 << 22) & R1_ERROR_MASK, 0);
        assert_eq!(R1_READY_FOR_DATA, 0x100);
    }

    /// The arguments a card is sent, as numbers: what a protocol analyzer on the bus would show.
    #[test]
    fn the_operating_condition_arguments_are_the_specifications() {
        assert_eq!(OPERATION_CONDITIONS_VOLTAGE_WINDOW, 0x0030_0000);
        assert_eq!(SD_OPERATION_CONDITIONS_ARGUMENT, 0x4030_0000);
        // OpenBSD's MMC_OCR_ACCESS_MODE_SECTOR, MMC_OCR_2_7V_2_8V to MMC_OCR_3_5V_3_6V, and
        // MMC_OCR_1_65V_1_95V.
        let window: u32 = (15..=23).map(|bit| 1u32 << bit).sum();
        assert_eq!(window, 0x00ff_8000);
        assert_eq!(
            MULTIMEDIA_CARD_OPERATION_CONDITIONS_ARGUMENT,
            (2 << 29) | window | (1 << 7)
        );
    }

    /// The error mask is every card status bit whose type is `E`, rebuilt bit by bit from the
    /// specification's table (FreeBSD's `mmcreg.h` carries the same types): bits 31 to 26, 24 to
    /// 19, 16, 15 and 3.
    #[test]
    fn the_error_mask_is_every_card_status_bit_of_error_type() {
        let error_bits = [31, 30, 29, 28, 27, 26, 24, 23, 22, 21, 20, 19, 16, 15, 3];
        let mask = error_bits.iter().fold(0u32, |m, bit| m | (1 << bit));
        assert_eq!(R1_ERROR_MASK, mask);
    }

    #[test]
    fn a_length_above_32_reads_32_bits_and_a_field_past_the_end_reads_zero_there() {
        let mut r = [0u32; 4];
        put(&mut r, 0, 32, 0x8765_4321);
        put(&mut r, 32, 32, 0x0fed_cba9);
        put(&mut r, 96, 32, 0xa5c3_0f1e);
        assert_eq!(extract_bits(&r, 0, 64), 0x8765_4321);
        // Shift 1, length 32: the field's top bit is the next word's bit 0.
        assert_eq!(
            extract_bits(&r, 1, 32),
            0x8765_4321 >> 1 | 0x0fed_cba9 << 31
        );
        // Bits 120 to 135: the eight that exist, and nothing read past the last word.
        assert_eq!(extract_bits(&r, 120, 16), 0xa5);
    }

    /// `READ_BL_LEN` 9 (512-byte blocks) is the case where the shift's `- 9` is zero, and
    /// `C_SIZE_MULT` 3 the one where the multiplier's `+ 2` matters: (100 + 1) * 2^(3 + 2) blocks.
    #[test]
    fn a_card_specific_data_with_512_byte_blocks_is_sized_from_its_multiplier_alone() {
        let mut r = [0u32; 4];
        put(&mut r, 62, 12, 100);
        put(&mut r, 47, 3, 3);
        put(&mut r, 80, 4, 9);
        assert_eq!(CardSpecificData::from_sd_register(&r).blocks, 101 << 5);
        assert_eq!(CardSpecificData::multimedia_card(&r).blocks, 101 << 5);
    }

    #[test]
    fn an_ultra_capacity_sd_card_is_sized_from_a_28_bit_count() {
        let mut r = [0u32; 4];
        put(&mut r, 126, 2, 2);
        put(&mut r, 48, 28, 0x0abc_def0);
        let card_specific_data = CardSpecificData::from_sd_register(&r);
        assert_eq!(card_specific_data.structure, 2);
        assert_eq!(card_specific_data.blocks, (0x0abc_def0 + 1) * 1024);
    }

    /// An SD CID has a five-byte name; the byte after it is the product revision, not a sixth
    /// letter. An eMMC's name is six bytes and its serial sits eight bits lower.
    #[test]
    fn an_sd_name_is_five_bytes_and_an_embedded_multimedia_card_name_six() {
        let mut r = [0u32; 4];
        for (i, b) in b"TESTMC".iter().enumerate() {
            put(&mut r, 96 - 8 * i as u32, 8, u32::from(*b));
        }
        put(&mut r, 120, 8, 0x15);
        assert_eq!(CardId::from_sd_register(&r).name, *b"TESTM\0");
        let mut multimedia_card = r;
        put(&mut multimedia_card, 16, 32, 0x1357_9bdf);
        let card_id = CardId::multimedia_card(&multimedia_card);
        assert_eq!(
            (card_id.manufacturer, card_id.name, card_id.serial),
            (0x15, *b"TESTMC", 0x1357_9bdf)
        );
    }
}
