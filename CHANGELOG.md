# Changelog

Dates are UTC. One line per release, what changed and why, so a reader of the diff has the
sentence beside it.

## Unreleased

- The driver keeps the region's `VirtualDeviceAddress` through its descriptor arithmetic and its
  4 GiB check, and calls `get` only where a 32-bit register or descriptor word needs it. The
  `Display` text of `NewEngineErrorKind::Alignment` and `NewEngineErrorKind::AboveFourGibibytes`
  now names the type and prints the address in hexadecimal, as `Debug` does. The `Debug` text of
  `InternalDirectMemoryAccess` now names the type and prints the region's address in
  hexadecimal.

## 0.1.0-pre.11

- Breaking: `memory_address_kinds` is pinned by its release tag `v0.1.0-pre.1` in place of a commit.
  A caller that pins it by `rev` must name the same `tag`, because Cargo reads the two as different
  sources and the address types do not match.

## 0.1.0-pre.10

- Breaking: `DirectMemoryAccessRegion::direct_memory_access_bus_address` answers a
  `VirtualDeviceAddress` of `memory_address_kinds`, in place of a `u64`, and so do the address
  fields of `NewEngineErrorKind::Alignment` and `NewEngineErrorKind::AboveFourGibibytes` and the
  address `SimulatedHostController::attach_direct_memory_access_region` takes. A bare `u64` or
  another kind of address passed in its place no longer compiles. What the driver writes to the
  controller and the `Display` text of the errors do not change; the errors' `Debug` text now names
  the type and prints the address in hexadecimal.

## 0.1.0-pre.9

- Identification of an eMMC now keeps the 512 `EXT_CSD` bytes its `CMD8` read returned, instead of
  keeping only the sector count. `sd::Card::extended_card_specific_data` decodes the sector count,
  revision, device type, raw bus width byte, high speed timing, partition configuration and both
  size multipliers as `card::ExtendedCardSpecificData`, and `extended_card_specific_data_raw`
  returns the bytes. A card that is not an eMMC reports `None` for both.
  `ExtendedCardSpecificData::bus_width_mode` names the mode the low nibble of the bus width byte
  selects as `card::ExtendedCardSpecificDataBusWidthMode`, with a `Reserved` mode for any other
  nibble; the raw byte stays readable beside it. No transaction is added.
- Breaking: `card::ExtendedCardSpecificData` keeps its decoded values private and reads each
  through one accessor named for it, as the decoded-input rule asks: `sector_count`, `revision`,
  `device_type`, `bus_width`, `high_speed_timing`, `partition_configuration`,
  `boot_size_multiplier` and `replay_protected_size_multiplier` are methods where they were public
  fields. The accessors are `const` and `#[must_use]`, the struct keeps its `#[non_exhaustive]`,
  and each register spelling stays its doc alias. A caller reads `decoded.sector_count()` where it
  read `decoded.sector_count`.

## 0.1.0-pre.8

- Breaking: names ruled 2026-12-09. A number of bytes puts a quantity word before `_bytes`.
  `command::Data::block_bytes` is `block_size_bytes`, and the parameters of `Data::read` and
  `Data::write` follow. `Error::BufferLength { data_bytes, buffer_bytes }` is
  `{ data_length_bytes, buffer_size_bytes }`, and the `data_bytes` of `PartialWord` and
  `RegionTooSmall` is `data_length_bytes`. `DirectMemoryAccessRegion::bytes` is `size_bytes`, and
  the `bytes` of `NewEngineErrorKind::Size` is `size_bytes`.

## 0.1.0-pre.7

- Breaking: names ruled 2026-12-03. The word is `id` everywhere in a name, also inside an expanded
  acronym: `card::CardIdentification` is `card::CardId`, its accessor `card_identification` is
  `card_id`, and the fields `card_identification_raw`, `version_identification` and
  `user_identification` are `card_id_raw`, `version_id` and `user_id`.
  `command::ALL_SEND_CARD_IDENTIFICATION` is `ALL_SEND_CARD_ID`. `command::SET_BUS_WIDTH` is
  `APPLICATION_SET_BUS_WIDTH` and `command::SD_SEND_OPERATION_CONDITIONS` is
  `SD_APPLICATION_OPERATION_CONDITIONS`, so each says that it is an application command; the
  specification spellings stay as doc aliases. The fuzz target `card_identification_and_read` is
  `card_id_and_read`.

## 0.1.0-pre.6

- Breaking: names ruled 2026-12-02. The error field `status` says which register it holds:
  `raw_interrupt_status` in `Error::CommandTimeout`, `BadResponse`, `Data` and `DataTimeout`,
  `internal_direct_memory_access_status` in `Error::DirectMemoryAccess`, and `card_status` in
  `InitializationError::Status` and `BlockTransferError::Status`. The field `bus_address` of
  `NewEngineErrorKind::Alignment` and `AboveFourGibibytes` is `direct_memory_access_bus_address`,
  the name the trait's method uses. `NewEngineErrorKind::Addressing64` is `SixtyFourBitAddressing`,
  which spells its number out.
- Breaking: names ruled 2026-12-03. `command::Data::read(block_bytes, blocks)` and
  `Data::write(block_bytes, blocks)` replace `Data::new(block_bytes, blocks, is_write)`, so a call
  says its direction instead of passing a bool. `host_controller::Identity::host_control` is
  `control`, the name of the register it reads.

## 0.1.0-pre.5

- The crate cites hardware facts from OpenBSD, NetBSD and FreeBSD, the Secure Digital (SD)
  specification and the Rockchip `RK3399` Technical Reference Manual instead of Linux, ruled
  2026-12-02. No value changed.
  The abnormal interrupt summary's doc now says what the manual says it gathers: a fatal bus error
  or an unavailable descriptor. New tests rebuild the eMMC operating conditions argument and the
  card status error mask bit by bit.
- Breaking: `internal_direct_memory_access::DirectMemoryAccessRegion` is an `unsafe trait`, ruled
  2026-11-30. An implementation makes four promises for as long as the value lives. The bus
  address is where the controller sees the region's first byte. The memory is valid for the
  region's length. Nothing else reaches the memory. It stays mapped. Its shape is unchanged;
  an implementer writes `unsafe impl` with a `SAFETY` comment. The crate denies `unsafe_code`
  everywhere else.
- The driver never releases a region the internal direct memory access controller (IDMAC) may
  still reach. When stopping the IDMAC does not clear, dropping the controller leaks the region
  with `core::mem::forget`. `HostController::into_registers` stops the IDMAC again first, and
  still hands the window back.
- Breaking: the error types take the shape of the library's error rule, ruled 2026-12-01.
  Positional data becomes named fields (`Error::CommandTimeout { command, status }`,
  `InitializationError::PowerUp { operation_conditions }`), and the enums and every variant with
  named fields are `#[non_exhaustive]`. A wrapped error beside other data is the field `source`.
  An error that wraps another returns it from `source` and no longer prints it in its own
  message, so a report that walks the chain prints each line once.
- Breaking: each refusal of a buffer or a command has its own variant, with named fields, under
  the same rule. `Error::BufferSize` becomes `UnexpectedDataPhase`, `NoDataPhase`,
  `WrongDirection`, `BufferLength { data_bytes, buffer_bytes }`, `PartialWord { data_bytes }` and
  `RegionTooSmall { data_bytes, capacity_bytes }`, each naming its `command`.
  `BlockTransferError::Range` becomes `NoBlocks`, `TooManyBlocks { blocks }`,
  `OutOfRange { logical_block_address, blocks }` for a range past the card's last block, and
  `PastCommandArgument { logical_block_address, blocks }` for a range on the card past what the
  32-bit command argument reaches. `Error::ResetStuck` becomes `ControlResetStuck` and
  `BusModeResetStuck`, by the register whose reset bit stayed set. `Error::Busy` becomes
  `BusyBeforeCommand { command }`, for a card still busy when a command is due, and
  `BusyAfterCommand { command }`, for a card that does not finish the command's busy.
  `BlockTransferError::Status` names its `command`: the transfer command, or `CMD13` for the
  status read after a write.
- The docs of `InitializationError::Identify` say it also covers a failed `CMD8`, as it always has.
- Breaking: `HostController::new` returns `NewControllerError`, which holds the width field and
  hands the register window back through `into_inner`. `Error::QueueWidth` and
  `HostController::new_returning_window` are gone.
- Breaking: `internal_direct_memory_access::Refusal` becomes `NewEngineErrorKind`, and
  `InternalDirectMemoryAccess::new` returns `NewEngineError`, which gives the kind and hands the
  region back through `into_inner`. `Size` names its field `bytes`.
- The weekly fuzz run is not opted in: the crate ships an `unsafe trait`, and crash inputs are public.
  The run was red instead of fuzzing. `README.md` says how to run the fuzz by hand.

## 0.1.0-pre.4

- Breaking: `sd::Card` and `host_controller::Identity` keep their fields to the crate and give
  each one a getter of the same name (`card.blocks()`, `identity.card_detect()`), and
  `Card::is_block_addressed` reads the addressing. Only the driver makes either, so a `Card`
  handed to `read_blocks` always names a card that the driver brought up.
  `command::Data`, `command::Command` and `card::CardIdentification` are `#[non_exhaustive]` with
  their fields still readable, and `Data::new` builds a data phase.
- Breaking: `sd::read_blocks` and `sd::write_blocks` take slices of blocks, `&mut [[u8; 512]]`
  and `&[[u8; 512]]`, so a caller cannot pass a partial block. `BlockTransferError::Length` is
  gone, and an empty buffer gets `NoBlocks`. A caller with bytes uses `as_chunks_mut`.
- Breaking: the bus width is `sd::BusWidth` (`One`, `Four`, `Eight`), taken by `identify` and
  reported by `Card::bus_width`, in place of a bare `u8` that accepted any number.
  `BusWidth::from_lines` reads a device tree's `bus-width`.
- Breaking: `command::Response` is `#[non_exhaustive]`, so a later release may add the responses
  of a Secure Digital Input Output (SDIO) card; a `match` on it needs a wildcard arm.
- Breaking: the crate is `no_std` with the `simulator` feature on too; only the simulator links
  `std`.
- `HostController::new_returning_window` hands the register window back with the error when it
  refuses the controller, so a caller can try again or report on it.
- `HostController` and `InternalDirectMemoryAccess` implement `Debug`, and their declarations no
  longer bound their type parameters.
- Each module has an example that runs against the simulator, the engine path among them.
- The manifest names its documentation, and the README counts twenty-two proof harnesses.

## 0.1.0-pre.3

- Breaking: the `jh7110` module and its `slot_from_node` fuzz target are gone. The crate names no
  system-on-chip; a caller decodes its own device tree and passes the input clock and queue depth
  to `HostController::new` as before.
- Breaking: the `partition` module (`MasterBootRecord`, `PartitionEntry`) is gone, with its two
  harnesses and its fuzz target. Parsing a partition table is not a controller's job, and other
  block drivers need it without this crate; it moves to a partition-table crate of its own.
- Breaking: the eMMC switch path is gone: `sd::switch_multimedia_card_bus_width`,
  `sd::switch_multimedia_card_to_high_speed`, `sd::MultimediaCardSwitchError`, `command::SWITCH`,
  `card::r1_state` and `card::R1_STATE_TRANSFER`, with their two harnesses and the simulated
  card's `CMD6`. It had never run on an eMMC and nothing called it; a public item is easier to add
  once a board has run it than to take back. An eMMC runs on a 1-bit bus at 25 megahertz, as `identify`
  leaves it.

## 0.1.0-pre.2

- Breaking rename: `queue_threshold_for_programmed_input_output` is `queue_threshold_for_programmed_io`,
  and the test that names it follows. The old spelling has no alias.
- The driver clears the 64-bit addressing status register where that mode puts it, and `Slot::from_node`
  has a fuzz target.
- The simulator is under mutation testing, and its own contract has tests.

## 0.1.0-pre.1

- First version.
- A `simulator` feature, off by default, exports the simulated controller and card so a caller's
  own tests can run against them.
- The simulated controller panics after about four million register writes or commands, so a
  driver stuck in a loop fails its test at once instead of filling the host's memory.

## BUGS

- The template's lag check guards the CI pin, not this file; a change that matters to a user of
  the crate belongs in a release line here.
