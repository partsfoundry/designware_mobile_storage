# designware_mobile_storage

[![check](https://github.com/partsfoundry/designware_mobile_storage/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/partsfoundry/designware_mobile_storage/actions/workflows/ci.yml?query=branch%3Amain)
[![proofs](https://github.com/partsfoundry/designware_mobile_storage/actions/workflows/proofs.yml/badge.svg?branch=main)](https://github.com/partsfoundry/designware_mobile_storage/actions/workflows/proofs.yml?query=branch%3Amain)
[![license](https://img.shields.io/badge/license-%28MIT%20OR%20Apache--2.0%29%20AND%20ISC-blue.svg)](https://github.com/partsfoundry/designware_mobile_storage#license)
[![minimum Rust version](https://img.shields.io/badge/rust-1.88%2B-blue.svg)](https://github.com/partsfoundry/designware_mobile_storage/blob/main/Cargo.toml)

A Secure Digital (SD) card and eMMC (embedded multimedia card) driver for the Synopsys `DesignWare`
Mobile Storage Host Controller (`snps,dw-mshc`), as pure logic. It holds the
register map, the command encoding and the polled controller sequences. It also holds the internal
direct memory access controller (IDMAC), card identification, block reads and writes, and the
decoding of the card registers. It reads no partition table: sector 0 comes back as bytes.

The crate never touches memory itself. You implement one small trait,
`host_controller::RegisterWindowAndClock`, over your own mapped window. It reads a register, writes
one and reads a microsecond clock. The crate is `no_std`, has no allocator, and names no
system-on-chip: you pass the input clock and the first input, first output (FIFO) depth.

## EXAMPLES

The crate is not on crates.io. Take it from this repository, pinned at a commit you have read:

```toml
[dependencies]
designware_mobile_storage = { git = "https://github.com/partsfoundry/designware_mobile_storage", rev = "<commit>" }
```

Hand `HostController::new` your register window, the controller's input clock and the first input,
first output (FIFO) depth from the device tree. Then identify the card and move whole 512-byte
blocks:

```rust
use designware_mobile_storage::host_controller::{HostController, RegisterWindowAndClock};
use designware_mobile_storage::sd;

fn first_sector<R: RegisterWindowAndClock>(registers: R) -> Option<[u8; 512]> {
    let (mut host, _id) = HostController::new(registers, 50_000_000, Some(32)).ok()?;
    let card = sd::identify(&mut host, sd::BusWidth::Four).ok()?; // at most a 4-bit bus
    let mut blocks = [[0u8; 512]; 1];
    sd::read_blocks(&mut host, &card, 0, &mut blocks).ok()?;
    Some(blocks[0])
}
```

`HostController::with_internal_direct_memory_access` moves later transfers through a direct memory
access (DMA) region you supply. The region implements
`internal_direct_memory_access::DirectMemoryAccessRegion`, an `unsafe trait`. That `unsafe impl`
is the only `unsafe` a caller writes; every function in the crate is safe to call, and the crate
itself has no `unsafe` block. The crate reads no device tree.

The region reports its address as a `VirtualDeviceAddress`, so a bare integer or another kind of
address does not compile in its place. The type does not check the value: wrap only the address the
controller sees. The type comes from the `memory_address_kinds` crate, which this crate does not
re-export. Depend on the release tag this crate's `Cargo.toml` names, because another tag, or a
`rev` of the same commit, gives a different `VirtualDeviceAddress` type that does not match the one
this crate takes:

```toml
[dependencies]
memory_address_kinds = { version = "0.1.0-pre.1", git = "https://github.com/partsfoundry/memory_address_kinds", tag = "v0.1.0-pre.1" }
```

Identification of an eMMC keeps the `EXT_CSD` register it reads to size the card.
`Card::extended_card_specific_data` decodes the fields the driver and a transcript name, from the
sector count to the two size multipliers, and `Card::extended_card_specific_data_raw` returns the
512 bytes beside it, so a caller prints any part of the register without a second `CMD8`. An SD
card reports `None` for both. The raw `BUS_WIDTH` byte stays readable on the decoded register, and
`bus_width_mode` names the mode its low nibble selects, with a reserved mode for any other nibble.

The `simulator` feature lets your own tests run against the simulated controller and card that
this crate's tests use, the way `embedded-hal-mock` stands in for `embedded-hal`. It is off by
default and needs `std`, so turn it on for your tests only. It links `std` for the simulator
alone; the driver stays `no_std` with it on, so a workspace that turns it on for one member gives
no other member a driver that quietly uses `std`. `SimulatedHostController` implements
`RegisterWindowAndClock`, so it goes wherever your code takes a register window. Choose the card's
kind and size, fill or check its blocks, fail the next block read, or leave the slot empty.
`attach_direct_memory_access_region` hands back the memory its IDMAC reaches. A test of the
`first_sector` function above:

```toml
[dev-dependencies]
designware_mobile_storage = { git = "https://github.com/partsfoundry/designware_mobile_storage", rev = "<commit>", features = ["simulator"] }
```

```rust,ignore
use designware_mobile_storage::SimulatedHostController;
use designware_mobile_storage::sd::CardKind;

#[test]
fn first_sector_reads_what_the_card_holds() {
    let mut simulator = SimulatedHostController::new(CardKind::SdHighCapacity, 8192);
    simulator.card_blocks_mut()[0][510..].copy_from_slice(&[0x55, 0xaa]);
    let sector = first_sector(simulator).expect("the simulated card reads");
    assert_eq!(sector[510..], [0x55, 0xaa]);
}
```

The crate's own `tests/simulator.rs` runs this test word for word.

Every error type implements `Display` and `core::error::Error`. The enums are
`host_controller::Error`, `sd::InitializationError`, `sd::BlockTransferError` and
`internal_direct_memory_access::NewEngineErrorKind`. Each cause has its own variant, its data in
named fields. They, each variant with named fields, and `sd::CardKind` are `#[non_exhaustive]`,
so a `match` needs a wildcard arm and matches a variant with fields as `{ command, .. }`. A later
release can add a variant or a field without breaking you. An error that wraps a controller error
returns it from `source`, not in its own message.

The two constructors that take an owned value hand it back when they refuse it.
`HostController::new` refuses with a `host_controller::NewControllerError`, and
`InternalDirectMemoryAccess::new` with an `internal_direct_memory_access::NewEngineError`. Each
gives the reason, and `into_inner` returns the register window or the region untouched.

## What is proven

Each property below has a Kani harness in `src/proofs.rs`, twenty-three in all. The harnesses assume
nothing of the controller: every register read, every descriptor word and every clock reading is
whatever the solver picks. They prove that no path panics, overflows or indexes out of bounds, and
that each wait ends.

[What the harnesses prove](docs/what-is-proven.md) lists every property: the card-specific data
(CSD) sizing, the `EXT_CSD` decode at its byte offsets, and the bring-up harnesses. Those judge
`identify` from reset through the operation conditions register (OCR) to the transfer state. The
document also says what the proofs leave to the host tests and to a board.
[Running the proofs](docs/running-the-proofs.md) installs Kani, times a full run, and applies one
falsification patch.

## Building and testing

```sh
cargo build
cargo test --features simulator
rustup target add riscv64imac-unknown-none-elf
cargo build --lib --target riscv64imac-unknown-none-elf   # a RISC-V bare-metal target; CI also builds aarch64-unknown-none-softfloat and x86_64-unknown-none
```

Pass `--features simulator` to `cargo test`. Without it, Cargo skips `tests/simulator.rs` (that
target needs the feature) and says nothing about the skip, so a plain `cargo test` looks green
without running the simulator tests or the `first_sector` example above. With the feature,
`cargo test --features simulator` runs the unit tests, the tests in `tests/simulator.rs` and the
documentation tests. Run
`rustup target add` once, before the first bare-metal build. Without it, that build stops with
`can't find crate for core`.

### Running the proofs

The proofs need Kani, which `rustup` does not install.
[Running the proofs](docs/running-the-proofs.md) gives the install commands, the timings and the
output of a full run, and how to run one harness or one falsification patch.

## Implementing the traits

`host_controller::RegisterWindowAndClock` is the register window and a clock, and
`internal_direct_memory_access::DirectMemoryAccessRegion` is the memory the IDMAC reads and writes.
Each trait's documentation states its contract in a `# Contract` section. In short, the driver needs
accesses that nothing merges, splits or reorders, a clock that keeps advancing, and a page-aligned
region below 4 GiB that nothing else reaches.

[The two traits](docs/implementing-the-traits.md) holds both contracts whole, with the four promises
an `unsafe impl` makes and what cache coherence asks of a caller.

## Hardware evidence

Version 0.1.0-pre.8 (tag `v0.1.0-pre.8`, commit `f3cf970`) has run on a VisionFive 2 (JH7110)
at a 49.5 megahertz card clock.

| check | slot | result |
|---|---|---|
| recovery: data timeout injected into an 8-block `CMD18` | microSD, eMMC | `DataTimeout`, one `CMD12`, `CMD13` in transfer state, the reread matched |
| busy: 8 single-block `CMD24` writes, polled | microSD | `DAT0` released in 1039 / 1072 / 3536 microseconds (minimum / median / maximum) |
| busy: 8 eight-block `CMD25` writes, polled | microSD | 408 / 410 / 411 microseconds |
| busy against the default deadline | microSD | the longest, 3536 microseconds, is 0.35% of the 1 second default |

Version 0.1.0-pre.10 (tag `v0.1.0-pre.10`) ran on the same board on 2026-12-27 UTC, one run,
read only:

- eMMC: 30,777,344 blocks, 1-bit at 24,750,000 Hz, `EXT_CSD` revision 8, `DEVICE_TYPE` `0x57`.
- microSD: Secure Digital High Capacity (SDHC), 29,820 MiB, 4-bit at 24,750,000 Hz. 16,384 blocks read at 11,238 KiB/s polled and
  11,121 KiB/s through the IDMAC.
- An injected data timeout recovered on both slots.
- The card clock was 49,500,000 Hz where the device tree asks 50,000,000 Hz (396 megahertz divided by 8).

## BUGS

- `identify` runs default speed only: 25 megahertz, 4-bit SD, 1-bit eMMC. No tuning, ultra high
  speed (UHS), double data rate (DDR) or the 200 megahertz eMMC timing.
- Polled, with interrupts masked. `HostController::is_card_present` reads the card-detect line when
  asked, and nothing watches it. Hot removal is untested on a board, and a card pulled during a
  transfer surfaces as `NoResponse`. No write-protect handling.
- On the VisionFive 2, `is_card_present` answers `true` for an empty slot. `CDETECT` read `0x0`
  (bit 0 clear, card present) on the empty microSD slot and on the eMMC socket with its module
  removed (2026-12-27 UTC). Learn that a slot is empty from `identify` failing. That the board
  leaves the line unconnected is inferred; the schematic was not checked.
- The default deadlines come from the SD specification, and no eMMC busy time has been measured.
  `HostController::set_deadlines` lengthens them.
- The driver refuses a 16- or 64-bit FIFO. The IDMAC builds only 32-bit descriptors, so its region
  must sit below 4 GiB.
- Both the polled path and the IDMAC have read and written a microSD card on a board, the writes
  only to the sectors before the first partition. An eMMC has run only identification and the
  recovery's reads.
- The IDMAC moves at most its region's data pages per command and copies through them once each way.
- The proof that the card clock stays at or below the target covers a 50 megahertz base only. With a
  symbolic base, every solver tried ran past five minutes, even with the base bounded to 2^28.
- A clock that never passes a deadline hangs the wait on it. The trait promises microseconds, and
  the driver has no other way to tell a slow controller from a dead one.
- The block harnesses move one block, and through the IDMAC only. The proof of the polled path's
  FIFO loop covers data phases of 16 bytes or less, because the solver could not finish a 512-byte
  block. The host tests move whole blocks and multi-block transfers when reading and when writing,
  with 32- and 48-word FIFOs and a confused fill count.
- The proofs show that identification walks the card state machine in order. Nothing proves that it
  reads the right capacity or tells SD from SD High Capacity (SDHC). The host tests check that.
- The driver takes the address an SD card publishes with `CMD3` as it comes. A card that published
  zero would get `CMD7` at zero, which deselects every card. The bring-up proofs assume a card
  publishes a nonzero address.
- CI does not run the fuzz target, because crash inputs are public and `DirectMemoryAccessRegion` is an
  `unsafe trait`. Run it by hand: `cargo +nightly fuzz run <target>`, with names from `cargo fuzz list`.

## Minimum Rust version

Rust 1.88. To check it, install that toolchain and a bare-metal target, then test and build with it:

```sh
rustup toolchain install 1.88 --profile minimal --target riscv64imac-unknown-none-elf
cargo +1.88 test --features simulator
cargo +1.88 build --lib --target riscv64imac-unknown-none-elf
```

## License

Licensed under either of the MIT license (`LICENSE-MIT`) or the Apache License, Version 2.0
(`LICENSE-APACHE`), at your option. Parts adapt OpenBSD's `sys/dev/fdt/dwmmc.c` (revision 1.33)
under the Internet Systems Consortium (ISC) license: the register map, the reset, clock and bus
width sequences, the command flags and the polled FIFO transfer. `LICENSE-ISC` holds that notice,
and `src/lib.rs` carries it too. The manifest's SPDX expression is `(MIT OR Apache-2.0) AND ISC`.
Card identification follows the SD specification. It takes only the order of its addressing
commands from OpenBSD's `sdmmc_mem.c`, whose code the crate does not adapt. Hardware facts come
from the BSD drivers, the SD and eMMC specifications and the Rockchip `RK3399` Technical Reference
Manual (TRM), and the crate copies no GPL code.
