//! The internal DMA controller (IDMAC): it moves a data phase between the FIFO and RAM by walking a
//! descriptor chain, so the CPU copies each byte once in cached memory, not word by word over MMIO.
//! The region is a page of descriptors, then data pages, one descriptor each, so a transfer is at
//! most the region's pages; reads are copied out, writes in. Every transfer arms the IDMAC from the
//! polled state [`HostController::reset`] leaves and, finished or failed, stops and resets it, so
//! no engine walks a chain the caller reused. The sequence: reset the IDMAC, point `DBADDR` at the
//! chain, select it in `CONTROL_REGISTER`, enable it in `BUS_MODE_REGISTER`, send the command, as
//! OpenBSD's `dwmmc_dma_mode` and `dwmmc_init_descriptors32` and the `RK3399` TRM (section 1.3.3)
//! do. Polled completion: `RINTSTS` for the card, the last descriptor's `OWN` for memory, since a
//! read's `DTO` can beat its last words to memory.
//!
//! # Example
//!
//! Build the engine on a region and move blocks through it; the calls to [`crate::sd`] are the same
//! as without it. Here the simulator the `simulator` feature turns on stands in for the controller
//! and its memory; on a board the region is the caller's own [`DirectMemoryAccessRegion`].
//!
//! ```
//! # #[cfg(not(feature = "simulator"))] fn main() {}
//! # #[cfg(feature = "simulator")] fn main() {
//! use designware_mobile_storage::SimulatedHostController;
//! use designware_mobile_storage::host_controller::HostController;
//! use designware_mobile_storage::internal_direct_memory_access::InternalDirectMemoryAccess;
//! use designware_mobile_storage::sd::{self, BLOCK_BYTES, BusWidth, CardKind};
//!
//! let mut registers = SimulatedHostController::new(CardKind::SdHighCapacity, 8192);
//! // Five pages at bus address 0x8000_0000: the descriptor page and four data pages.
//! let region = registers.attach_direct_memory_access_region(memory_address_kinds::VirtualDeviceAddress::new(0x8000_0000), 5);
//! let (host, identity) = HostController::new(registers, 50_000_000, None).unwrap();
//! let engine = InternalDirectMemoryAccess::new(region, &identity).unwrap();
//! let mut host = host.with_internal_direct_memory_access(engine);
//! let card = sd::identify(&mut host, BusWidth::Four).unwrap();
//! // Four data pages hold sixteen blocks, the most one transfer moves through this region.
//! let written = [[0x5a; BLOCK_BYTES]; 16];
//! sd::write_blocks(&mut host, &card, 64, &written).unwrap();
//! let mut read = [[0; BLOCK_BYTES]; 16];
//! sd::read_blocks(&mut host, &card, 64, &mut read).unwrap();
//! assert_eq!(read, written);
//! # }
//! ```

use crate::command::Command;
#[cfg(test)]
use crate::host_controller::DATA_DEADLINE_MICROSECONDS;
use crate::host_controller::{Error, HostController, Identity, RegisterWindowAndClock};
use crate::registers;
use memory_address_kinds::VirtualDeviceAddress;

/// **The DMA region**, as the driver reads and writes it. Offsets are bytes from the region's
/// first byte; an implementation bounds them. A kernel's might be pages in its direct map; the tests'
/// is memory `simulator` walks too.
///
/// # Contract
///
/// - The region starts on a page (4096 bytes, `PAGE_BYTES`) and holds one page of descriptors,
///   then 1 to [`MAXIMUM_DESCRIPTORS`] data pages, all below 4 GiB as the controller addresses
///   them; [`InternalDirectMemoryAccess::new`] refuses anything else.
/// - The driver keeps every offset inside the region, and the proofs hold it to that.
/// - [`barrier`](Self::barrier) is called twice in each transfer: after the driver writes the
///   descriptors and the data, before the register writes that start the controller; and after
///   the controller has finished, before the driver reads the data back. Between the two the
///   driver polls each descriptor's own bit with [`read_u32`](Self::read_u32), with no barrier in
///   between, so that read must see the controller's latest write to the word.
/// - Where the DMA is coherent with the processor's caches, the accessors are plain loads and
///   stores and `barrier` is a fence that orders memory accesses against device accesses (such as
///   `fence iorw, iorw` on RISC-V or `dsb sy` on Arm).
/// - Where it is not coherent, the region is mapped uncached and `barrier` is that fence. A cached
///   mapping works only if `barrier` writes the region's dirty lines back to memory and
///   invalidates them, and [`read_u32`](Self::read_u32) and [`read_bytes`](Self::read_bytes)
///   invalidate the lines they read first. The driver does no cache maintenance of its own.
///
/// # Safety
///
/// The controller reads and writes the addresses the driver builds from the bus address, with
/// nothing in Rust checking. An implementation promises four things, for as long as the value lives:
///
/// 1. **The bus address is where the controller sees this memory.** The controller's access to the
///    bus address plus an offset reaches the byte the methods reach at that offset, for every
///    offset in the region, and every call returns the same address. Behind an input-output memory
///    management unit (IOMMU) or a bus offset it is the controller's address, not the physical one.
/// 2. **The memory is valid for the region's length.** It is [`size_bytes`](Self::size_bytes) long,
///    contiguous as the controller sees it, and every call returns the same length.
/// 3. **Nobody else accesses it.** Apart from the controller, the memory is read and written only
///    through this trait's methods on this one value: no other mapping, no copy of the value that
///    reaches the same memory, no other device.
/// 4. **It stays mapped while the value lives.** The memory is not freed, unmapped or handed to
///    anything else until the value is dropped, so a value that is never dropped (leaked with
///    `core::mem::forget`, for example) keeps it forever.
#[allow(unsafe_code)] // The four promises above are the contract an implementation makes.
pub unsafe trait DirectMemoryAccessRegion {
    /// The region's first byte as the controller's direct memory access engine addresses it: on the
    /// `VisionFive` 2, its physical address. Behind an address translation unit or a bus offset it
    /// differs from the processor's physical address, so it does not take that name. Behind an
    /// input-output memory management unit (IOMMU) this is the address that unit translates;
    /// without one it is the physical address plus the bus offset, if the board has one.
    #[doc(alias = "bus address")]
    #[doc(alias = "dma_addr_t")]
    fn direct_memory_access_bus_address(&self) -> VirtualDeviceAddress;
    /// The region's length in bytes.
    fn size_bytes(&self) -> u32;
    /// Read the little-endian `u32` at `offset`.
    fn read_u32(&self, offset: u32) -> u32;
    /// Write `value` at `offset`, little-endian.
    fn write_u32(&mut self, offset: u32, value: u32);
    /// Copy `out.len()` bytes starting at `offset` into `out`.
    fn read_bytes(&self, offset: u32, out: &mut [u8]);
    /// Copy `source` to `offset`.
    fn write_bytes(&mut self, offset: u32, source: &[u8]);
    /// Order every region access before this against every access after it, register accesses
    /// included, as the controller sees them. Called after a chain is written and before the
    /// register writes that start it, and after its end is seen and before the data is read.
    fn barrier(&mut self);
}

/// **No region**: a [`HostController`] that moves its data through the FIFO. Uninhabited, so a host of this
/// type provably never takes the IDMAC path.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NoDirectMemoryAccess {}

// SAFETY: the type is uninhabited, so no value exists to make a promise about, and no method can
// be called.
#[allow(unsafe_code)]
unsafe impl DirectMemoryAccessRegion for NoDirectMemoryAccess {
    fn direct_memory_access_bus_address(&self) -> VirtualDeviceAddress {
        match *self {}
    }
    fn size_bytes(&self) -> u32 {
        match *self {}
    }
    fn read_u32(&self, _: u32) -> u32 {
        match *self {}
    }
    fn write_u32(&mut self, _: u32, _: u32) {
        match *self {}
    }
    fn read_bytes(&self, _: u32, _: &mut [u8]) {
        match *self {}
    }
    fn write_bytes(&mut self, _: u32, _: &[u8]) {
        match *self {}
    }
    fn barrier(&mut self) {
        match *self {}
    }
}

/// A page: the descriptor chain's size, and the most one descriptor's buffer holds here. The
/// databook's field holds 8191 bytes; a page keeps each buffer inside one page of the region.
pub const PAGE_BYTES: u32 = 4096;
/// One 32-bit-address descriptor: four words.
pub(crate) const DESCRIPTOR_BYTES: u32 = 16;
/// The most descriptors the chain page holds, and so the most data pages a region may have.
pub const MAXIMUM_DESCRIPTORS: u32 = PAGE_BYTES / DESCRIPTOR_BYTES;

/// **Own, descriptor word 0** (OpenBSD's `DES0_OWN`): the IDMAC owns this descriptor. Cleared by
/// the IDMAC when it closes it.
#[doc(alias = "owned by the controller")]
#[doc(alias = "DES0_OWN")]
pub(crate) const DESCRIPTOR_OWNED_BY_CONTROLLER: u32 = 1 << 31;
/// **Second address chained, descriptor word 0** (OpenBSD's `DES0_CH`): word 3 holds the next
/// descriptor's address, not a second buffer.
#[doc(alias = "chained")]
#[doc(alias = "DES0_CH")]
pub(crate) const DESCRIPTOR_CHAINED: u32 = 1 << 4;
/// **First descriptor, descriptor word 0** (OpenBSD's `DES0_FS`): the first descriptor of a
/// transfer.
#[doc(alias = "first descriptor")]
#[doc(alias = "DES0_FS")]
pub(crate) const DESCRIPTOR_FIRST: u32 = 1 << 3;
/// **Last descriptor, descriptor word 0** (OpenBSD's `DES0_LD`): the last descriptor of a transfer.
/// The IDMAC stops after it.
#[doc(alias = "last descriptor")]
#[doc(alias = "DES0_LD")]
pub(crate) const DESCRIPTOR_LAST: u32 = 1 << 2;
/// **Disable interrupt on completion, descriptor word 0** (OpenBSD's `DES0_DIC`): do not raise
/// `TI`/`RI` when this descriptor closes.
#[doc(alias = "no completion interrupt")]
#[doc(alias = "DES0_DIC")]
pub(crate) const DESCRIPTOR_DISABLE_INTERRUPT_ON_COMPLETION: u32 = 1 << 1;
/// Word 1: the first buffer's size in bytes, bits 12:0.
pub(crate) const DESCRIPTOR_BUFFER_1_BYTES_MASK: u32 = 0x1fff;
// The two word-0 bits every descriptor is written with share no bit (31 and 4), which the compiler
// checks here; the mutation exemption for `descriptor` names this check. The constant-assertion
// lint is off on purpose: the assertion is constant by construction, and the compiler checking it
// is its job.
#[allow(clippy::assertions_on_constants, clippy::eq_op)]
const _: () = assert!(DESCRIPTOR_OWNED_BY_CONTROLLER + DESCRIPTOR_CHAINED == 0x8000_0010);
// The four `CONTROL_REGISTER` bits that stopping the IDMAC clears share no bit (25, 5, 2 and 1),
// which the compiler checks here; the mutation exemption for `internal_direct_memory_access_stop`
// names this check.
#[allow(clippy::assertions_on_constants, clippy::eq_op)]
const _: () = assert!(
    registers::CONTROL_USE_INTERNAL_DIRECT_MEMORY_ACCESS_CONTROLLER
        + registers::CONTROL_DIRECT_MEMORY_ACCESS_ENABLE
        + registers::CONTROL_DIRECT_MEMORY_ACCESS_RESET
        + registers::CONTROL_QUEUE_RESET
        == 0x0200_0026
);

/// **Why [`InternalDirectMemoryAccess::new`] refused a region**, before anything was written,
/// holding the region it was given, which [`into_inner`](Self::into_inner) hands back.
///
/// Its `Debug` prints the [`kind`](Self::kind) alone, never the region, so it is an error whatever
/// the region.
#[derive(Clone, PartialEq, Eq)]
pub struct NewEngineError<D> {
    kind: NewEngineErrorKind,
    region: D,
}

impl<D> NewEngineError<D> {
    /// Why the region was refused.
    #[must_use]
    pub const fn kind(&self) -> NewEngineErrorKind {
        self.kind
    }

    /// The region, as it was passed in.
    #[must_use]
    pub fn into_inner(self) -> D {
        self.region
    }
}

impl<D> core::fmt::Debug for NewEngineError<D> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("NewEngineError")
            .field("kind", &self.kind)
            .finish_non_exhaustive()
    }
}

impl<D> core::fmt::Display for NewEngineError<D> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        core::fmt::Display::fmt(&self.kind, f)
    }
}

impl<D> core::error::Error for NewEngineError<D> {}

/// The reasons [`NewEngineError`] gives. A later release may add a field to any variant with
/// named fields, so a caller matches those with `{ .. }`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum NewEngineErrorKind {
    /// `HCON` names an external DMA interface, so there is no IDMAC.
    #[doc(alias = "idmac")]
    #[non_exhaustive]
    NoInternalDirectMemoryAccess {
        /// `HCON`'s DMA interface field.
        interface_field: u32,
    },
    /// `HCON` says the IDMAC uses 64-bit addresses, whose descriptors this driver does not build.
    SixtyFourBitAddressing,
    /// The region does not start on a page.
    #[non_exhaustive]
    Alignment {
        /// The region's bus address.
        direct_memory_access_bus_address: VirtualDeviceAddress,
    },
    /// The region is not a descriptor page and 1 to [`MAXIMUM_DESCRIPTORS`] data pages.
    #[non_exhaustive]
    Size {
        /// The region's size in bytes.
        size_bytes: u32,
    },
    /// Part of the region lies above 4 GiB, where a 32-bit descriptor cannot point.
    #[non_exhaustive]
    AboveFourGibibytes {
        /// The region's bus address.
        direct_memory_access_bus_address: VirtualDeviceAddress,
    },
}

impl core::fmt::Display for NewEngineErrorKind {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::NoInternalDirectMemoryAccess { interface_field } => write!(
                f,
                "the controller has no internal DMA controller (field {interface_field})"
            ),
            Self::SixtyFourBitAddressing => f.write_str("64-bit descriptors are not supported"),
            Self::Alignment {
                direct_memory_access_bus_address,
            } => write!(
                f,
                "the region at {direct_memory_access_bus_address:?} does not start on a page"
            ),
            Self::Size { size_bytes } => write!(
                f,
                "a region of {size_bytes} bytes is not a descriptor page and data pages"
            ),
            Self::AboveFourGibibytes {
                direct_memory_access_bus_address,
            } => write!(
                f,
                "the region at {direct_memory_access_bus_address:?} reaches above 4 GiB"
            ),
        }
    }
}

/// **A region the IDMAC can use**, checked against the controller once. Only
/// [`InternalDirectMemoryAccess::new`] makes one, so a [`HostController`] holding one has an IDMAC, 32-bit
/// descriptors and a region they can address.
///
/// The value is the region: whoever holds it holds the memory. This takes the region by value,
/// reads its bus address once, and stays inside the [`HostController`] for the controller's life;
/// no driver call hands the region back or replaces it. Every transfer clears the IDMAC's enables
/// and resets it before it returns, and reports a reset that does not clear, so between calls no
/// engine is armed on a chain in the region.
///
/// # Dropping and leaking
///
/// Dropping the engine releases the region only if the IDMAC is known to be stopped. If a
/// transfer's stop did not clear, or a transfer panicked while the IDMAC was armed, the region is
/// leaked (`core::mem::forget`) rather than released under a controller that may still write it.
/// [`HostController::into_registers`] stops the IDMAC again first.
///
/// The driver trusts that its register window is this controller's: a caller that writes the
/// descriptor list address through [`HostController::registers_mut`] can undo that.
#[doc(alias = "idmac")]
pub struct InternalDirectMemoryAccess<D> {
    /// Always `Some` while the engine lives: [`Drop`] takes it, to release or leak it.
    held: Option<Held<D>>,
    capacity: u32,
    /// The IDMAC may be armed on this region: set before a transfer arms it, cleared only once
    /// stopping it has cleared. While set, dropping the engine leaks the region.
    controller_may_reach_region: bool,
}

/// The region with its bus address. The address rides inside the `Option` with the region so
/// that `Option<Held<NoDirectMemoryAccess>>` is never a zero-sized `Option` of an empty type, which
/// Kani 0.68 cannot compile.
struct Held<D> {
    region: D,
    direct_memory_access_bus_address: VirtualDeviceAddress,
}

/// Where the region sits on the bus and how much one transfer moves. The region itself is left
/// out: its bytes are the caller's, and the region need not implement `Debug`.
impl<D> core::fmt::Debug for InternalDirectMemoryAccess<D> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        let mut fields = f.debug_struct("InternalDirectMemoryAccess");
        if let Some(held) = &self.held {
            fields.field(
                "region_direct_memory_access_bus_address",
                &held.direct_memory_access_bus_address,
            );
        }
        fields
            .field("capacity_bytes", &self.capacity)
            .finish_non_exhaustive()
    }
}

/// Release the region, unless the IDMAC may still reach it: then the region is leaked
/// (`core::mem::forget`), never handed back to be freed or reused under a controller that may still
/// write it.
impl<D> Drop for InternalDirectMemoryAccess<D> {
    fn drop(&mut self) {
        if let Some(held) = self.held.take()
            && self.controller_may_reach_region
        {
            core::mem::forget(held);
        }
    }
}

/// The region's 32-bit bus address and its length, once the controller `id` describes and the
/// region pass every check [`InternalDirectMemoryAccess::new`] names.
fn admit<D: DirectMemoryAccessRegion>(
    region: &D,
    id: &Identity,
) -> Result<(VirtualDeviceAddress, u32), NewEngineErrorKind> {
    let interface = registers::direct_memory_access_interface(id.hardware_configuration);
    if interface != 0 {
        return Err(NewEngineErrorKind::NoInternalDirectMemoryAccess {
            interface_field: interface,
        });
    }
    if registers::uses_64_bit_direct_memory_access(id.hardware_configuration) {
        return Err(NewEngineErrorKind::SixtyFourBitAddressing);
    }
    let base = region.direct_memory_access_bus_address();
    if !base.is_multiple_of(u64::from(PAGE_BYTES)) {
        return Err(NewEngineErrorKind::Alignment {
            direct_memory_access_bus_address: base,
        });
    }
    let size_bytes = region.size_bytes();
    let pages = size_bytes / PAGE_BYTES;
    if !size_bytes.is_multiple_of(PAGE_BYTES) || pages < 2 || pages - 1 > MAXIMUM_DESCRIPTORS {
        return Err(NewEngineErrorKind::Size { size_bytes });
    }
    let Some(end) = base.checked_add(u64::from(size_bytes - 1)) else {
        return Err(NewEngineErrorKind::AboveFourGibibytes {
            direct_memory_access_bus_address: base,
        });
    };
    if end > VirtualDeviceAddress::new(u64::from(u32::MAX)) {
        return Err(NewEngineErrorKind::AboveFourGibibytes {
            direct_memory_access_bus_address: base,
        });
    }
    Ok((base, size_bytes))
}

impl<D: DirectMemoryAccessRegion> InternalDirectMemoryAccess<D> {
    /// **Check `region` against the controller `id` describes.**
    ///
    /// # Errors
    ///
    /// A [`NewEngineError`], which hands `region` back: no IDMAC, 64-bit addressing, or a region
    /// that is unaligned, the wrong size, or not wholly below 4 GiB.
    pub fn new(
        region: D,
        id: &Identity,
    ) -> Result<InternalDirectMemoryAccess<D>, NewEngineError<D>> {
        let (region_direct_memory_access_bus_address, size_bytes) = match admit(&region, id) {
            Ok(admitted) => admitted,
            Err(kind) => return Err(NewEngineError { kind, region }),
        };
        Ok(InternalDirectMemoryAccess {
            held: Some(Held {
                region,
                direct_memory_access_bus_address: region_direct_memory_access_bus_address,
            }),
            capacity: size_bytes - PAGE_BYTES,
            controller_may_reach_region: false,
        })
    }

    /// The most bytes one transfer moves: the region's data pages.
    #[must_use]
    pub(crate) fn capacity(&self) -> u32 {
        self.capacity
    }

    /// The region and its bus address.
    fn held(&self) -> &Held<D> {
        let Some(held) = &self.held else {
            unreachable!("taken only by drop, which consumes the engine");
        };
        held
    }

    /// The region, to read from.
    pub(crate) fn region(&self) -> &D {
        &self.held().region
    }

    /// The region, to write to.
    pub(crate) fn region_mut(&mut self) -> &mut D {
        let Some(held) = &mut self.held else {
            unreachable!("taken only by drop, which consumes the engine");
        };
        &mut held.region
    }

    /// Where the IDMAC sees the region's first byte.
    fn region_direct_memory_access_bus_address(&self) -> VirtualDeviceAddress {
        self.held().direct_memory_access_bus_address
    }

    /// Whether the IDMAC may still reach the region: a transfer armed it and stopping it did not
    /// clear. Dropping the engine then leaks the region.
    #[must_use]
    pub(crate) fn can_controller_reach_region(&self) -> bool {
        self.controller_may_reach_region
    }

    /// Record that stopping the IDMAC cleared, so the region is released when the engine is.
    pub(crate) fn mark_stopped(&mut self) {
        self.controller_may_reach_region = false;
    }

    /// Write the chain for `length_bytes`, every descriptor the IDMAC's, and nothing past its last.
    fn write_chain(&mut self, length_bytes: u32) {
        let count = descriptors_for(length_bytes);
        for i in 0..count {
            let d = descriptor(
                self.region_direct_memory_access_bus_address(),
                i,
                count,
                length_bytes,
            );
            for (w, word) in d.iter().enumerate() {
                self.region_mut()
                    .write_u32(i * DESCRIPTOR_BYTES + 4 * w as u32, *word);
            }
        }
    }

    /// How many descriptors of a chain of `count` the IDMAC still owns.
    fn owned(&self, count: u32) -> u32 {
        (0..count)
            .filter(|i| {
                self.region().read_u32(i * DESCRIPTOR_BYTES) & DESCRIPTOR_OWNED_BY_CONTROLLER != 0
            })
            .count() as u32
    }

    /// Bytes in descriptors the IDMAC still owns, of a chain of `count`: what it has not moved.
    fn owed(&self, count: u32) -> u32 {
        (0..count)
            .filter(|i| {
                self.region().read_u32(i * DESCRIPTOR_BYTES) & DESCRIPTOR_OWNED_BY_CONTROLLER != 0
            })
            .map(|i| {
                self.region().read_u32(i * DESCRIPTOR_BYTES + 4) & DESCRIPTOR_BUFFER_1_BYTES_MASK
            })
            .sum()
    }
}

/// How many descriptors a transfer of `length_bytes` takes: one a page, and at least one.
#[must_use]
pub(crate) const fn descriptors_for(length_bytes: u32) -> u32 {
    if length_bytes == 0 {
        1
    } else {
        length_bytes.div_ceil(PAGE_BYTES)
    }
}

/// **Descriptor `i` of `count`** for a transfer of `length_bytes`, in a region whose first byte is at
/// `region_direct_memory_access_bus_address` as the bus sees it: the chain page first, then the data pages in order. Every descriptor is the
/// IDMAC's and chained; the first carries `FS`, the last `LD` and the only completion status, and
/// each holds a page except the last, which holds what is left.
#[must_use]
pub(crate) const fn descriptor(
    region_direct_memory_access_bus_address: VirtualDeviceAddress,
    i: u32,
    count: u32,
    length_bytes: u32,
) -> [u32; 4] {
    let last = i + 1 == count;
    let mut word_0 = DESCRIPTOR_OWNED_BY_CONTROLLER | DESCRIPTOR_CHAINED;
    if i == 0 {
        word_0 |= DESCRIPTOR_FIRST;
    }
    if last {
        word_0 |= DESCRIPTOR_LAST;
    } else {
        word_0 |= DESCRIPTOR_DISABLE_INTERRUPT_ON_COMPLETION;
    }
    let size = if last {
        length_bytes - i * PAGE_BYTES
    } else {
        PAGE_BYTES
    };
    let next = if last { 0 } else { i + 1 };
    let buffer_direct_memory_access_bus_address = region_direct_memory_access_bus_address
        .checked_add(PAGE_BYTES as u64 * (i as u64 + 1))
        .expect("the admitted region lies below 4 GiB");
    let next_descriptor_direct_memory_access_bus_address = region_direct_memory_access_bus_address
        .checked_add(DESCRIPTOR_BYTES as u64 * next as u64)
        .expect("the admitted region lies below 4 GiB");
    [
        word_0,
        size,
        buffer_direct_memory_access_bus_address.get() as u32,
        next_descriptor_direct_memory_access_bus_address.get() as u32,
    ]
}

impl<R: RegisterWindowAndClock, D: DirectMemoryAccessRegion> HostController<R, D> {
    /// **Lend the IDMAC to `f`**, with the rest of the controller: `None` on the polled host,
    /// which has none. The engine is out of `self` while `f` runs and back in it after, so `f`
    /// reaches the registers and the engine at once and no step inside it asks again whether
    /// there is one.
    pub(crate) fn with_engine<T>(
        &mut self,
        f: impl FnOnce(&mut Self, &mut InternalDirectMemoryAccess<D>) -> T,
    ) -> Option<T> {
        let mut engine = self.direct_memory_access.take()?;
        let result = f(self, &mut engine);
        self.direct_memory_access = Some(engine);
        Some(result)
    }

    /// **Run `command`'s data phase through `engine`**, the data already in the region for a
    /// write. Stops and resets the IDMAC before returning, whatever happened.
    pub(crate) fn internal_direct_memory_access_transfer(
        &mut self,
        engine: &mut InternalDirectMemoryAccess<D>,
        command: &Command,
        length_bytes: u32,
    ) -> Result<[u32; 4], Error> {
        let count = descriptors_for(length_bytes);
        engine.write_chain(length_bytes);
        engine.region_mut().barrier();
        engine.controller_may_reach_region = true;
        let result = self
            .issue(
                command,
                Some(engine.region_direct_memory_access_bus_address()),
            )
            .and_then(|response| {
                self.internal_direct_memory_access_wait(engine, command, count)
                    .map(|()| response)
            });
        let stopped = self.internal_direct_memory_access_stop();
        engine.controller_may_reach_region = stopped.is_err();
        let response = result?;
        stopped?;
        engine.region_mut().barrier();
        Ok(response)
    }

    /// **Arm the IDMAC** on the chain at `region_direct_memory_access_bus_address`, the region's
    /// start: called by `issue` once the FIFO reset has cleared and before the command is written,
    /// so the engine is ready for the first word. `IDINTEN` stays zero and `CONTROL_REGISTER`'s
    /// interrupt enable clear; `IDSTS` is raw.
    pub(crate) fn internal_direct_memory_access_start(
        &mut self,
        region_direct_memory_access_bus_address: VirtualDeviceAddress,
    ) -> Result<(), Error> {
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
        self.registers.write(
            registers::QUEUE_THRESHOLD_REGISTER,
            registers::queue_threshold_for_direct_memory_access(self.depth),
        );
        self.registers.write(
            registers::INTERNAL_DIRECT_MEMORY_ACCESS_INTERRUPT_ENABLE_REGISTER,
            0,
        );
        self.registers.write(
            registers::INTERNAL_DIRECT_MEMORY_ACCESS_STATUS_REGISTER,
            registers::INTERNAL_DIRECT_MEMORY_ACCESS_STATUS_ALL_MASK,
        );
        self.registers.write(
            registers::DESCRIPTOR_LIST_BASE_PHYSICAL_ADDRESS_REGISTER,
            region_direct_memory_access_bus_address.get() as u32,
        );
        let control = self.registers.read(registers::CONTROL_REGISTER);
        self.registers.write(
            registers::CONTROL_REGISTER,
            control
                | registers::CONTROL_USE_INTERNAL_DIRECT_MEMORY_ACCESS_CONTROLLER
                | registers::CONTROL_DIRECT_MEMORY_ACCESS_ENABLE,
        );
        self.registers.write(
            registers::BUS_MODE_REGISTER,
            registers::BUS_MODE_INTERNAL_DIRECT_MEMORY_ACCESS_ENABLE
                | registers::BUS_MODE_FIXED_BURST,
        );
        self.registers.write(registers::POLL_DEMAND_REGISTER, 1);
        Ok(())
    }

    /// Wait for the card's side (`DTO`, and `ACD` after more than one block) and the memory side
    /// (every descriptor closed). The deadline restarts whenever a descriptor closes, so a long
    /// transfer is judged on progress, not on its length. Progress is fewer owned descriptors than
    /// at any earlier look, so the deadline restarts at most `count` times: a controller that
    /// reopens a descriptor or rewrites its size cannot hold the wait open.
    pub(crate) fn internal_direct_memory_access_wait(
        &mut self,
        engine: &InternalDirectMemoryAccess<D>,
        command: &Command,
        count: u32,
    ) -> Result<(), Error> {
        let want = match command.data {
            Some(d) if d.blocks > 1 => {
                registers::RAW_INTERRUPT_DATA_TRANSFER_OVER
                    | registers::RAW_INTERRUPT_AUTOMATIC_COMMAND_DONE
            }
            _ => registers::RAW_INTERRUPT_DATA_TRANSFER_OVER,
        };
        let mut owned = engine.owned(count);
        let mut start = self.registers.now_microseconds();
        loop {
            let raw_interrupt_status = self
                .registers
                .read(registers::RAW_INTERRUPT_STATUS_REGISTER);
            if raw_interrupt_status & registers::RAW_INTERRUPT_DATA_ERROR_MASK != 0 {
                return Err(Error::Data {
                    command: command.index,
                    raw_interrupt_status,
                });
            }
            if raw_interrupt_status & registers::RAW_INTERRUPT_DATA_TIMEOUT_MASK != 0 {
                let owed = engine.owed(count);
                return Err(Error::DataTimeout {
                    command: command.index,
                    raw_interrupt_status,
                    bytes_owed: owed,
                });
            }
            let internal_direct_memory_access_status = self
                .registers
                .read(registers::INTERNAL_DIRECT_MEMORY_ACCESS_STATUS_REGISTER);
            if internal_direct_memory_access_status
                & registers::INTERNAL_DIRECT_MEMORY_ACCESS_STATUS_ERROR_MASK
                != 0
            {
                return Err(Error::DirectMemoryAccess {
                    command: command.index,
                    internal_direct_memory_access_status,
                });
            }
            let now_owned = engine.owned(count);
            if raw_interrupt_status & want == want && now_owned == 0 {
                return Ok(());
            }
            let now = self.registers.now_microseconds();
            if now_owned < owned {
                owned = now_owned;
                start = now;
            } else if now.wrapping_sub(start) > self.deadlines.data_microseconds {
                let owed = engine.owed(count);
                return Err(Error::DataTimeout {
                    command: command.index,
                    raw_interrupt_status,
                    bytes_owed: owed,
                });
            }
        }
    }

    /// **Stop the IDMAC** and hand the FIFO back to the CPU: disable it, deselect it, reset it and
    /// the FIFO, clear its status, and put back the polled thresholds. After this nothing the
    /// controller does can reach the region. `BUS_MODE_REGISTER` is written whole, as
    /// [`HostController::internal_direct_memory_access_start`] writes it: none of its other bits is the
    /// firmware's to keep. A reset that does not clear is reported with the `CONTROL_REGISTER` word if that is
    /// the one held, else the `BUS_MODE_REGISTER` word.
    pub(crate) fn internal_direct_memory_access_stop(&mut self) -> Result<(), Error> {
        self.registers.write(
            registers::BUS_MODE_REGISTER,
            registers::BUS_MODE_SOFTWARE_RESET,
        );
        // The two resets are masked out of `control` before they are set, which changes nothing
        // written (a bit cleared and then set is set) but makes setting them by `|` and by `^` the
        // same, whatever the register held.
        let control = self.registers.read(registers::CONTROL_REGISTER)
            & !(registers::CONTROL_USE_INTERNAL_DIRECT_MEMORY_ACCESS_CONTROLLER
                | registers::CONTROL_DIRECT_MEMORY_ACCESS_ENABLE
                | registers::CONTROL_DIRECT_MEMORY_ACCESS_RESET
                | registers::CONTROL_QUEUE_RESET);
        self.registers.write(
            registers::CONTROL_REGISTER,
            control
                | registers::CONTROL_DIRECT_MEMORY_ACCESS_RESET
                | registers::CONTROL_QUEUE_RESET,
        );
        let quiet = self.is_condition_met_within(self.deadlines.command_microseconds, |window| {
            window.read(registers::CONTROL_REGISTER)
                & (registers::CONTROL_DIRECT_MEMORY_ACCESS_RESET | registers::CONTROL_QUEUE_RESET)
                == 0
                && window.read(registers::BUS_MODE_REGISTER) & registers::BUS_MODE_SOFTWARE_RESET
                    == 0
        });
        self.registers.write(
            registers::INTERNAL_DIRECT_MEMORY_ACCESS_STATUS_REGISTER,
            registers::INTERNAL_DIRECT_MEMORY_ACCESS_STATUS_ALL_MASK,
        );
        self.registers.write(
            registers::QUEUE_THRESHOLD_REGISTER,
            registers::queue_threshold_for_programmed_io(self.depth),
        );
        let control = self.registers.read(registers::CONTROL_REGISTER);
        if quiet {
            Ok(())
        } else if control
            & (registers::CONTROL_DIRECT_MEMORY_ACCESS_RESET | registers::CONTROL_QUEUE_RESET)
            != 0
        {
            Err(Error::ControlResetStuck { last_read: control })
        } else {
            Err(Error::BusModeResetStuck {
                last_read: self.registers.read(registers::BUS_MODE_REGISTER),
            })
        }
    }
}

#[cfg(test)]
mod tests {
    use std::sync::Mutex;
    use std::vec;
    use std::vec::Vec;

    use super::*;
    use crate::sd::{self, BlockTransferError, Card};
    use crate::simulator::{CardKind, Memory, SimulatedHostController};

    /// A bus address with high bits set, so an offset taken as an address shows.
    const BASE: u64 = 0x8000_0000;

    /// An identified SDHC card behind a polled host, and memory of `pages` pages the sim's IDMAC
    /// reaches.
    fn polled(pages: usize) -> (HostController<SimulatedHostController>, Card, Memory) {
        let mut simulator = SimulatedHostController::new(CardKind::SdHighCapacity, 4096, 32);
        let memory = Memory::new(VirtualDeviceAddress::new(BASE), pages);
        simulator.memory = Some(memory.clone());
        let (mut h, _) = HostController::new(simulator, 50_000_000, Some(32)).unwrap();
        let card = sd::identify(&mut h, sd::BusWidth::Four).unwrap();
        (h, card, memory)
    }

    /// Keeps a handle on memory the driver leaked on purpose, so it stays reachable and Miri's leak
    /// check reports only a leak the test did not expect.
    fn keep(memory: Memory) {
        static KEPT: Mutex<Vec<Memory>> = Mutex::new(Vec::new());
        KEPT.lock().unwrap().push(memory);
    }

    fn with_internal_direct_memory_access(
        h: HostController<SimulatedHostController>,
        memory: &Memory,
    ) -> HostController<SimulatedHostController, Memory> {
        let mut h = h;
        let hardware_configuration = h
            .registers_mut()
            .peek(registers::HARDWARE_CONFIGURATION_REGISTER);
        let id = Identity {
            version_id: 0,
            hardware_configuration,
            user_id: 0,
            queue_threshold: 0,
            card_detect: 0,
            control: 0,
            power_enable: 0,
            clock_divider: 0,
            clock_enable: 0,
            card_type: 0,
        };
        h.with_internal_direct_memory_access(
            InternalDirectMemoryAccess::new(memory.clone(), &id).unwrap(),
        )
    }

    fn polled_again(
        h: HostController<SimulatedHostController, Memory>,
    ) -> HostController<SimulatedHostController> {
        HostController::new(h.into_registers(), 50_000_000, Some(32))
            .unwrap()
            .0
    }

    fn pattern(seed: u8, len: usize) -> Vec<u8> {
        (0..len).map(|i| (i % 251) as u8 ^ seed).collect()
    }

    /// **A host and its engine print their state, not their window or region**: the FIFO, the
    /// clock, the deadlines and where the region sits, so a board transcript can show them, with
    /// neither the window nor the region implementing `Debug` or being read.
    #[test]
    fn a_host_and_its_engine_print_their_state_and_not_their_window() {
        let (h, _, memory) = polled(4);
        let polled_text = std::format!("{h:?}");
        assert!(polled_text.starts_with("HostController {"), "{polled_text}");
        assert!(
            polled_text.contains("queue_depth_words: 32"),
            "{polled_text}"
        );
        assert!(
            polled_text.contains("base_hertz: 50000000"),
            "{polled_text}"
        );
        assert!(
            polled_text.contains("direct_memory_access: None"),
            "{polled_text}"
        );
        assert!(polled_text.ends_with(", .. }"), "{polled_text}");
        let h = with_internal_direct_memory_access(h, &memory);
        let engine_text = std::format!("{h:?}");
        assert!(
            engine_text.contains(
                "Some(InternalDirectMemoryAccess { region_direct_memory_access_bus_address: \
                 VirtualDeviceAddress(0x80000000), capacity_bytes: 12288, .. })"
            ),
            "{engine_text}"
        );
    }

    /// **Every descriptor bit, as a number, and a chain as the databook lays it out.** The driver
    /// and `simulator` share these constants, so a wrong one would agree with itself in every walk; only
    /// the databook's values catch it. 4608 bytes is a full page and a 512-byte tail.
    #[test]
    fn the_descriptor_bits_and_a_two_page_chain_are_the_databooks() {
        assert_eq!(
            [
                DESCRIPTOR_OWNED_BY_CONTROLLER,
                DESCRIPTOR_CHAINED,
                DESCRIPTOR_FIRST,
                DESCRIPTOR_LAST,
                DESCRIPTOR_DISABLE_INTERRUPT_ON_COMPLETION,
                DESCRIPTOR_BUFFER_1_BYTES_MASK
            ],
            [0x8000_0000, 0x10, 0x8, 0x4, 0x2, 0x1fff]
        );
        let b = BASE as u32;
        assert_eq!(descriptors_for(4608), 2);
        assert_eq!(
            descriptor(VirtualDeviceAddress::new(BASE), 0, 2, 4608),
            [0x8000_001a, 4096, b + 0x1000, b + 0x10]
        );
        assert_eq!(
            descriptor(VirtualDeviceAddress::new(BASE), 1, 2, 4608),
            [0x8000_0014, 512, b + 0x2000, b]
        );
        // One block: first and last at once, and the only one that reports.
        assert_eq!(
            descriptor(VirtualDeviceAddress::new(BASE), 0, 1, 512),
            [0x8000_001c, 512, b + 0x1000, b]
        );
    }

    /// The 4 GiB edge is the one an 8 gigabyte `VisionFive` 2 could reach: a region ending exactly there is
    /// usable, one a page later is not, and neither is anything a 32-bit descriptor cannot hold.
    #[test]
    fn a_region_the_internal_direct_memory_access_engine_cannot_reach_or_describe_is_refused() {
        let id = |hardware_configuration| Identity {
            version_id: 0,
            hardware_configuration,
            user_id: 0,
            queue_threshold: 0,
            card_detect: 0,
            control: 0,
            power_enable: 0,
            clock_divider: 0,
            clock_enable: 0,
            card_type: 0,
        };
        let visionfive_2 = id(0x00c4_3cc1);
        let new = |base, pages| {
            InternalDirectMemoryAccess::new(
                Memory::new(VirtualDeviceAddress::new(base), pages),
                &visionfive_2,
            )
            .map(|i| i.capacity())
            .map_err(|e| e.kind())
        };
        assert_eq!(new(0xffff_e000, 2), Ok(PAGE_BYTES));
        assert_eq!(
            new(0xffff_f000, 2),
            Err(NewEngineErrorKind::AboveFourGibibytes {
                direct_memory_access_bus_address: VirtualDeviceAddress::new(0xffff_f000)
            })
        );
        assert_eq!(
            new(0x1_0000_0000, 2),
            Err(NewEngineErrorKind::AboveFourGibibytes {
                direct_memory_access_bus_address: VirtualDeviceAddress::new(0x1_0000_0000)
            })
        );
        assert_eq!(
            new(BASE + 8, 2),
            Err(NewEngineErrorKind::Alignment {
                direct_memory_access_bus_address: VirtualDeviceAddress::new(BASE + 8)
            })
        );
        assert_eq!(
            new(BASE, 1),
            Err(NewEngineErrorKind::Size {
                size_bytes: PAGE_BYTES
            })
        );
        assert_eq!(
            new(BASE, 258),
            Err(NewEngineErrorKind::Size {
                size_bytes: 258 * PAGE_BYTES
            })
        );
        assert_eq!(new(BASE, 257), Ok(256 * PAGE_BYTES));
        let m = Memory::new(VirtualDeviceAddress::new(BASE), 2);
        assert_eq!(
            new_kind(m.clone(), &id(2 << 16)),
            Some(NewEngineErrorKind::NoInternalDirectMemoryAccess { interface_field: 2 })
        );
        assert_eq!(
            new_kind(m, &id(1 << 27)),
            Some(NewEngineErrorKind::SixtyFourBitAddressing)
        );
    }

    fn new_kind(region: Memory, id: &Identity) -> Option<NewEngineErrorKind> {
        InternalDirectMemoryAccess::new(region, id)
            .err()
            .map(|e| e.kind())
    }

    /// **A refused region comes back as it was given**, through `into_inner`, and the error prints
    /// its reason without the region.
    #[test]
    fn a_refused_region_is_handed_back() {
        let region = Memory::new(VirtualDeviceAddress::new(BASE + 8), 2);
        let id = Identity {
            version_id: 0,
            hardware_configuration: 0x00c4_3cc1,
            user_id: 0,
            queue_threshold: 0,
            card_detect: 0,
            control: 0,
            power_enable: 0,
            clock_divider: 0,
            clock_enable: 0,
            card_type: 0,
        };
        let Err(error) = InternalDirectMemoryAccess::new(region.clone(), &id) else {
            panic!("an unaligned region was taken");
        };
        assert_eq!(
            std::format!("{error:?}"),
            "NewEngineError { kind: Alignment { direct_memory_access_bus_address: \
             VirtualDeviceAddress(0x80000008) }, .. }"
        );
        assert_eq!(
            std::format!("{error}"),
            "the region at VirtualDeviceAddress(0x80000008) does not start on a page"
        );
        assert!(core::error::Error::source(&error).is_none());
        let back = error.into_inner();
        assert_eq!(
            back.direct_memory_access_bus_address(),
            VirtualDeviceAddress::new(BASE + 8)
        );
        assert_eq!(back.size_bytes(), 2 * PAGE_BYTES);
    }

    /// **Written one way, read the other.** A round trip through one path would pass with both
    /// halves wrong the same way (an offset, a byte order); the FIFO path is tested against the
    /// card on its own, so it is the reference here. Nine blocks leave the last descriptor a
    /// 512-byte tail. Every transfer is fenced on both sides and leaves every descriptor closed.
    #[test]
    fn a_chain_moves_the_cards_bytes_in_both_directions_as_the_queue_does() {
        let (mut h, card, memory) = polled(4);
        let first = pattern(0x5a, 9 * 512);
        sd::write_blocks(&mut h, &card, 100, first.as_chunks().0).unwrap();
        let mut h = with_internal_direct_memory_access(h, &memory);
        let mut back = vec![0u8; 9 * 512];
        sd::read_blocks(&mut h, &card, 100, back.as_chunks_mut().0).unwrap();
        assert_eq!(back, first);
        let chain_written = pattern(0xa5, 9 * 512);
        sd::write_blocks(&mut h, &card, 300, chain_written.as_chunks().0).unwrap();
        for i in 0..2 {
            assert_eq!(
                memory.read_u32(i * DESCRIPTOR_BYTES) & DESCRIPTOR_OWNED_BY_CONTROLLER,
                0
            );
        }
        let bus = memory.bus();
        assert!(!bus.unfenced_start && !bus.unfenced_read);
        assert_eq!(bus.device_written, 9 * 512);
        drop(bus);
        let mut h = polled_again(h);
        sd::read_blocks(&mut h, &card, 300, back.as_chunks_mut().0).unwrap();
        assert_eq!(back, chain_written);
        assert!(!h.registers_mut().stray_queue_write);
    }

    /// On a slow bus a read's `DTO` lands while the IDMAC still has words to write. A driver that
    /// stopped at `DTO` would hand back the memory's previous bytes; this one waits for the last
    /// descriptor to close.
    #[test]
    fn a_read_is_over_when_its_last_descriptor_closes_not_at_data_transfer_over() {
        let (mut h, card, memory) = polled(3);
        let data = pattern(0x33, 16 * 512);
        sd::write_blocks(&mut h, &card, 40, data.as_chunks().0).unwrap();
        let mut h = with_internal_direct_memory_access(h, &memory);
        h.registers_mut().direct_memory_access_words_per_step = Some(1);
        let mut back = vec![0u8; 16 * 512];
        sd::read_blocks(&mut h, &card, 40, back.as_chunks_mut().0).unwrap();
        assert_eq!(back, data);
    }

    /// **A transfer longer than the deadline is not given up on while it progresses**: the
    /// deadline restarts each time a descriptor closes. Moving one word per IDMAC step, with the
    /// clock advanced 700 microseconds a reading, each of the two pages closes inside the
    /// half-second deadline while the whole transfer takes longer than it. The simulator puts the
    /// working range at about 500 to 900 microseconds: below it the whole transfer fits the
    /// deadline and proves nothing, above it a single page does not.
    #[test]
    fn a_transfer_that_keeps_closing_descriptors_outlasts_the_deadline() {
        let (mut h, card, memory) = polled(3);
        let data = pattern(0x5a, 16 * 512);
        sd::write_blocks(&mut h, &card, 80, data.as_chunks().0).unwrap();
        let mut h = with_internal_direct_memory_access(h, &memory);
        h.registers_mut().direct_memory_access_words_per_step = Some(1);
        h.registers_mut().clock_step = 700;
        let start = h.registers_mut().now_microseconds();
        let mut back = vec![0u8; 16 * 512];
        sd::read_blocks(&mut h, &card, 80, back.as_chunks_mut().0).unwrap();
        assert_eq!(back, data);
        assert!(h.registers_mut().now_microseconds() - start > DATA_DEADLINE_MICROSECONDS);
    }

    /// **A reading exactly on the deadline is still inside it.** Moving one word per IDMAC step,
    /// with the clock advanced a millisecond a reading, a page takes 511 readings without
    /// progress before its descriptor closes. With a deadline of 511 milliseconds the last of them
    /// lands on the deadline exactly, and the transfer must go on; one millisecond less and it is
    /// given up, which keeps the test honest about where the readings fall.
    #[test]
    fn a_reading_exactly_on_the_data_deadline_does_not_give_up() {
        for (readings, completes) in [(511, true), (510, false)] {
            let (mut h, card, memory) = polled(3);
            let data = pattern(0x5a, 16 * 512);
            sd::write_blocks(&mut h, &card, 80, data.as_chunks().0).unwrap();
            let mut h = with_internal_direct_memory_access(h, &memory);
            h.registers_mut().direct_memory_access_words_per_step = Some(1);
            h.registers_mut().clock_step = 1_000;
            h.set_deadlines(crate::host_controller::Deadlines {
                data_microseconds: readings * 1_000,
                ..Default::default()
            });
            let mut back = vec![0u8; 16 * 512];
            let r = sd::read_blocks(&mut h, &card, 80, back.as_chunks_mut().0);
            assert_eq!(r.is_ok(), completes, "{readings} readings: {r:?}");
        }
    }

    /// One more block than the region holds is refused before anything is sent, rather than
    /// written past the region's end; exactly what it holds is moved.
    /// **A chain always has a descriptor**, even for a transfer of no bytes, so it always has a
    /// last one to carry `LD`; past that, one descriptor a page.
    #[test]
    fn a_transfer_of_no_bytes_still_takes_one_descriptor() {
        assert_eq!(descriptors_for(0), 1);
        assert_eq!(descriptors_for(1), 1);
        assert_eq!(descriptors_for(PAGE_BYTES), 1);
        assert_eq!(descriptors_for(PAGE_BYTES + 1), 2);
    }

    #[test]
    fn a_transfer_larger_than_the_region_is_refused_unsent() {
        let (h, card, memory) = polled(3);
        let mut h = with_internal_direct_memory_access(h, &memory);
        let full = pattern(0x42, 16 * 512);
        sd::write_blocks(&mut h, &card, 0, full.as_chunks().0).unwrap();
        let mut back = vec![0u8; 16 * 512];
        sd::read_blocks(&mut h, &card, 0, back.as_chunks_mut().0).unwrap();
        assert_eq!(back, full);
        h.registers_mut().commands.clear();
        let mut big = vec![0u8; 17 * 512];
        let too_small = |command| {
            Err(BlockTransferError::Host(Error::RegionTooSmall {
                command,
                data_length_bytes: 17 * 512,
                capacity_bytes: 16 * 512,
            }))
        };
        assert_eq!(
            sd::read_blocks(&mut h, &card, 0, big.as_chunks_mut().0),
            too_small(18)
        );
        assert_eq!(
            sd::write_blocks(&mut h, &card, 0, big.as_chunks().0),
            too_small(25)
        );
        assert!(h.registers_mut().commands.is_empty());
    }

    /// **Every way a transfer fails stops the engine before the driver returns**: a bus error and a
    /// descriptor the IDMAC does not own (`IDSTS`), and a data CRC error (`RINTSTS`); the stall is
    /// the next test's. Afterwards the IDMAC is deselected and disabled, the FIFO is the CPU's
    /// again, a card that resumes moves nothing into memory, and the next transfer works.
    #[test]
    fn every_failed_transfer_stops_the_internal_direct_memory_access_engine_and_the_next_one_works()
    {
        type Inject = fn(&mut SimulatedHostController);
        type Expect = fn(&Error) -> bool;
        let cases: [(Inject, Expect); 3] = [
            (
                |s| s.bus_error_at = Some(1),
                |e| matches!(e, Error::DirectMemoryAccess { command: 18, internal_direct_memory_access_status: s } if s & registers::INTERNAL_DIRECT_MEMORY_ACCESS_STATUS_FATAL_BUS_ERROR != 0),
            ),
            (
                |s| s.unowned_at = Some(1),
                |e| matches!(e, Error::DirectMemoryAccess { command: 18, internal_direct_memory_access_status: s } if s & registers::INTERNAL_DIRECT_MEMORY_ACCESS_STATUS_DESCRIPTOR_UNAVAILABLE != 0),
            ),
            (
                |s| s.fail_next_read_crc = true,
                |e| matches!(e, Error::Data { command: 18, raw_interrupt_status: r } if r & registers::RAW_INTERRUPT_DATA_CRC_ERROR != 0),
            ),
        ];
        for (inject, expected) in cases {
            let (mut h, card, memory) = polled(3);
            let data = pattern(0x77, 9 * 512);
            sd::write_blocks(&mut h, &card, 60, data.as_chunks().0).unwrap();
            let mut h = with_internal_direct_memory_access(h, &memory);
            inject(h.registers_mut());
            let mut back = vec![0u8; 9 * 512];
            match sd::read_blocks(&mut h, &card, 60, back.as_chunks_mut().0) {
                Err(BlockTransferError::Host(e)) => assert!(expected(&e), "{e:?}"),
                other => panic!("{other:?}"),
            }
            let simulator = h.registers_mut();
            let direct_memory_access =
                registers::CONTROL_USE_INTERNAL_DIRECT_MEMORY_ACCESS_CONTROLLER
                    | registers::CONTROL_DIRECT_MEMORY_ACCESS_ENABLE;
            assert_eq!(
                simulator.peek(registers::CONTROL_REGISTER) & direct_memory_access,
                0
            );
            assert_eq!(
                simulator.peek(registers::BUS_MODE_REGISTER)
                    & registers::BUS_MODE_INTERNAL_DIRECT_MEMORY_ACCESS_ENABLE,
                0
            );
            assert_eq!(
                simulator.peek(registers::QUEUE_THRESHOLD_REGISTER),
                registers::queue_threshold_for_programmed_io(32)
            );
            simulator.stall_after = None;
            simulator.bus_error_at = None;
            simulator.unowned_at = None;
            let written = memory.bus().device_written;
            for _ in 0..64 {
                simulator.read(registers::STATUS_REGISTER);
            }
            assert_eq!(memory.bus().device_written, written);
            sd::read_blocks(&mut h, &card, 60, back.as_chunks_mut().0).unwrap();
            assert_eq!(back, data);
        }
    }

    /// **A card that stalls is given up on once the deadline has passed**, owing what the
    /// descriptors it still owns describe, with the engine stopped. A nine-block read is a page and
    /// a 512-byte tail: a stall inside the page owes both (4608 bytes); a stall once the page is
    /// done owes the tail alone (512), so only the descriptors still owned are counted, each by its
    /// own size. A clock that advances seven microseconds a read never lands on the deadline
    /// exactly, so the give-up test has to be a comparison past it. On a worker, so a wait that
    /// never gives up is a named failure rather than a hung run.
    #[test]
    #[cfg_attr(
        miri,
        ignore = "a ten-second wall-clock watchdog; the interpreted spin to the simulated deadline outlasts it"
    )]
    fn a_stalled_transfer_gives_up_once_the_deadline_has_passed() {
        assert_ne!(DATA_DEADLINE_MICROSECONDS % 7, 0);
        for (stall_after, owed) in [(512, 4608), (4096, 512)] {
            let (h, card, memory) = polled(3);
            let mut h = with_internal_direct_memory_access(h, &memory);
            h.registers_mut().stall_after = Some(stall_after);
            h.registers_mut().clock_step = 7;
            let (sender, receiver) = std::sync::mpsc::channel();
            std::thread::spawn(move || {
                let mut back = vec![0u8; 9 * 512];
                let r = sd::read_blocks(&mut h, &card, 60, back.as_chunks_mut().0);
                let _ = sender.send((r, h.registers_mut().peek(registers::BUS_MODE_REGISTER)));
            });
            let (r, bus_mode) = receiver
                .recv_timeout(std::time::Duration::from_secs(10))
                .expect("the deadline never fired");
            assert!(
                matches!(r, Err(BlockTransferError::Host(Error::DataTimeout { command: 18, bytes_owed: o, .. })) if o == owed),
                "stalled after {stall_after}: {r:?}"
            );
            assert_eq!(
                bus_mode & registers::BUS_MODE_INTERNAL_DIRECT_MEMORY_ACCESS_ENABLE,
                0
            );
        }
    }

    /// **The register contract of one transfer**, write by write, on a controller whose firmware
    /// left `CONTROL_REGISTER` bit 8 and the IDMAC selected (the `VisionFive` 2's U-Boot hands over `CONTROL_REGISTER` bit 25 set).
    /// Arming keeps the firmware's bit and sets both DMA bits whatever they were; `BUS_MODE_REGISTER` is
    /// written whole; stopping clears both DMA bits, resets the DMA interface and the FIFO, and
    /// puts the polled thresholds back. A single block finishes on `DTO` alone.
    #[test]
    fn one_transfer_arms_and_stops_the_internal_direct_memory_access_register_by_register() {
        let (mut h, card, memory) = polled(2);
        let firmware = 1 << 8
            | registers::CONTROL_USE_INTERNAL_DIRECT_MEMORY_ACCESS_CONTROLLER
            | registers::CONTROL_DIRECT_MEMORY_ACCESS_ENABLE;
        h.registers_mut()
            .write(registers::CONTROL_REGISTER, firmware);
        let mut h = with_internal_direct_memory_access(h, &memory);
        h.registers_mut().writes.clear();
        let mut block = [0u8; 512];
        sd::read_blocks(&mut h, &card, 7, block.as_chunks_mut().0).unwrap();
        let writes = &h.registers_mut().writes;
        let from = |w: (u32, u32)| writes.iter().position(|&x| x == w).unwrap();
        let armed = from((
            registers::BUS_MODE_REGISTER,
            registers::BUS_MODE_SOFTWARE_RESET,
        ));
        assert_eq!(
            writes[armed..armed + 8],
            [
                (
                    registers::BUS_MODE_REGISTER,
                    registers::BUS_MODE_SOFTWARE_RESET
                ),
                (
                    registers::QUEUE_THRESHOLD_REGISTER,
                    registers::queue_threshold_for_direct_memory_access(32)
                ),
                (
                    registers::INTERNAL_DIRECT_MEMORY_ACCESS_INTERRUPT_ENABLE_REGISTER,
                    0
                ),
                (
                    registers::INTERNAL_DIRECT_MEMORY_ACCESS_STATUS_REGISTER,
                    registers::INTERNAL_DIRECT_MEMORY_ACCESS_STATUS_ALL_MASK
                ),
                (
                    registers::DESCRIPTOR_LIST_BASE_PHYSICAL_ADDRESS_REGISTER,
                    BASE as u32
                ),
                (registers::CONTROL_REGISTER, firmware),
                (
                    registers::BUS_MODE_REGISTER,
                    registers::BUS_MODE_INTERNAL_DIRECT_MEMORY_ACCESS_ENABLE
                        | registers::BUS_MODE_FIXED_BURST
                ),
                (registers::POLL_DEMAND_REGISTER, 1),
            ]
        );
        let stopped = armed
            + 1
            + writes[armed + 1..]
                .iter()
                .position(|&x| {
                    x == (
                        registers::BUS_MODE_REGISTER,
                        registers::BUS_MODE_SOFTWARE_RESET,
                    )
                })
                .unwrap();
        assert_eq!(
            writes[stopped..stopped + 4],
            [
                (
                    registers::BUS_MODE_REGISTER,
                    registers::BUS_MODE_SOFTWARE_RESET
                ),
                (
                    registers::CONTROL_REGISTER,
                    1 << 8
                        | registers::CONTROL_DIRECT_MEMORY_ACCESS_RESET
                        | registers::CONTROL_QUEUE_RESET
                ),
                (
                    registers::INTERNAL_DIRECT_MEMORY_ACCESS_STATUS_REGISTER,
                    registers::INTERNAL_DIRECT_MEMORY_ACCESS_STATUS_ALL_MASK
                ),
                (
                    registers::QUEUE_THRESHOLD_REGISTER,
                    registers::queue_threshold_for_programmed_io(32)
                ),
            ]
        );
    }

    /// More than one block is over only when the automatic `CMD12` is, which can land after `DTO`
    /// and after the last descriptor closes.
    #[test]
    fn a_multi_block_transfer_waits_for_the_automatic_stop() {
        let (h, card, memory) = polled(2);
        let mut h = with_internal_direct_memory_access(h, &memory);
        h.registers_mut().late_automatic_command_done = 5;
        let mut blocks = [0u8; 2 * 512];
        sd::read_blocks(&mut h, &card, 7, blocks.as_chunks_mut().0).unwrap();
        assert_ne!(
            h.registers_mut()
                .peek(registers::RAW_INTERRUPT_STATUS_REGISTER)
                & registers::RAW_INTERRUPT_AUTOMATIC_COMMAND_DONE,
            0
        );
    }

    /// Arming the IDMAC sets its select and enable bits whatever `CONTROL_REGISTER` already
    /// holds: a select and an enable left set (by firmware, say) stay set, and the transfer runs.
    #[test]
    fn a_select_and_an_enable_already_set_when_the_internal_direct_memory_access_controller_is_armed_stay_set()
     {
        let (h, card, memory) = polled(2);
        let mut h = with_internal_direct_memory_access(h, &memory);
        let control = h.registers_mut().peek(registers::CONTROL_REGISTER);
        h.registers_mut().poke(
            registers::CONTROL_REGISTER,
            control
                | registers::CONTROL_USE_INTERNAL_DIRECT_MEMORY_ACCESS_CONTROLLER
                | registers::CONTROL_DIRECT_MEMORY_ACCESS_ENABLE,
        );
        let mut block = [0u8; 512];
        sd::read_blocks(&mut h, &card, 7, block.as_chunks_mut().0).unwrap();
    }

    /// A reset that never clears is reported, not assumed done, with the word that holds it:
    /// `BUS_MODE_REGISTER` when arming, and when stopping `BUS_MODE_REGISTER` or `CONTROL_REGISTER`, whichever is held.
    #[test]
    fn an_internal_direct_memory_access_reset_that_never_clears_is_reported_with_its_register() {
        type Hold = fn(&mut SimulatedHostController);
        type Word = fn(&Error) -> bool;
        // Whether the read command reached the card: a stuck arming reset stops before it.
        let sent = [false, true, true];
        let cases: [(Hold, Word); 3] = [
            (
                |s| s.bus_mode_resets_cleared = Some(0),
                |e| {
                    *e == Error::BusModeResetStuck {
                        last_read: registers::BUS_MODE_SOFTWARE_RESET,
                    }
                },
            ),
            (
                |s| s.bus_mode_resets_cleared = Some(1),
                |e| {
                    *e == Error::BusModeResetStuck {
                        last_read: registers::BUS_MODE_SOFTWARE_RESET,
                    }
                },
            ),
            (
                |s| s.control_resets_cleared = Some(1),
                |e| {
                    matches!(e, Error::ControlResetStuck { last_read: w }
                        if w & (registers::CONTROL_DIRECT_MEMORY_ACCESS_RESET
                            | registers::CONTROL_QUEUE_RESET)
                            != 0)
                },
            ),
        ];
        for ((hold, word), sent) in cases.into_iter().zip(sent) {
            let (h, card, memory) = polled(2);
            let mut h = with_internal_direct_memory_access(h, &memory);
            hold(h.registers_mut());
            h.registers_mut().commands.clear();
            let mut block = [0u8; 512];
            match sd::read_blocks(&mut h, &card, 7, block.as_chunks_mut().0) {
                Err(BlockTransferError::Host(e)) => assert!(word(&e), "{e:?}"),
                other => panic!("{other:?}"),
            }
            assert_eq!(h.registers_mut().commands.iter().any(|c| c.0 == 17), sent);
            // The reset never cleared, so dropping the controller leaks the region.
            drop(h);
            assert_eq!(memory.handles(), 2);
            keep(memory);
        }
    }

    /// A region the IDMAC may still reach is never released. A stop that does not clear leaves
    /// the engine holding its region; giving the window back stops the IDMAC again and releases
    /// the region only if that clears, and dropping the controller leaks it. Handles on the
    /// simulated memory count the region: the test's, the simulator's until the window is
    /// dropped, and the driver's until its region is released.
    #[test]
    fn a_region_the_controller_may_still_reach_is_leaked_and_never_released() {
        type Ending = fn(HostController<SimulatedHostController, Memory>);
        let endings: [(bool, Ending, usize); 4] = [
            // The stop clears on the second try, so the region is released.
            (true, |h| drop(h.into_registers()), 1),
            // The stop never clears: the window comes back and the region is leaked.
            (false, |h| drop(h.into_registers()), 2),
            // Dropping the controller does not stop it again and leaks the region.
            (true, drop, 2),
            (false, drop, 2),
        ];
        for (clears_later, end, handles) in endings {
            let (h, card, memory) = polled(2);
            let mut h = with_internal_direct_memory_access(h, &memory);
            h.registers_mut().control_resets_cleared = Some(1);
            let mut block = [0u8; 512];
            assert!(matches!(
                sd::read_blocks(&mut h, &card, 7, block.as_chunks_mut().0),
                Err(BlockTransferError::Host(Error::ControlResetStuck { .. }))
            ));
            assert_eq!(memory.handles(), 3);
            if clears_later {
                h.registers_mut().control_resets_cleared = None;
            }
            end(h);
            assert_eq!(memory.handles(), handles, "clears later: {clears_later}");
            if handles > 1 {
                keep(memory);
            }
        }
    }

    /// After a transfer whose stop cleared, the region is released with the controller, and
    /// giving the window back does not stop the IDMAC a second time.
    #[test]
    fn a_stopped_region_is_released_with_the_controller() {
        let (h, card, memory) = polled(2);
        let mut h = with_internal_direct_memory_access(h, &memory);
        let mut block = [0u8; 512];
        sd::read_blocks(&mut h, &card, 7, block.as_chunks_mut().0).unwrap();
        // The IDMAC is stopped already, so giving the window back writes no register.
        let writes = h.registers_mut().writes.len();
        let window = h.into_registers();
        assert_eq!(window.writes.len(), writes);
        drop(window);
        assert_eq!(memory.handles(), 1);
        let (h, card, memory) = polled(2);
        let mut h = with_internal_direct_memory_access(h, &memory);
        sd::read_blocks(&mut h, &card, 7, block.as_chunks_mut().0).unwrap();
        drop(h);
        assert_eq!(memory.handles(), 1);
    }

    /// The same blocks read through the IDMAC and by polling are the same bytes, a read of a long
    /// run keeps them so, and a bus that corrupts is seen as a difference.
    #[test]
    fn the_internal_direct_memory_access_read_matches_the_polled_one_until_the_bus_corrupts() {
        let (mut h, card, memory) = polled(17);
        let data = pattern(0x11, 128 * 512);
        sd::write_blocks(&mut h, &card, 2048, data.as_chunks().0).unwrap();
        let mut reference = vec![0u8; 128 * 512];
        sd::read_blocks(&mut h, &card, 2048, reference.as_chunks_mut().0).unwrap();
        // Under Miri each 128-block command costs minutes, so a run reads fewer commands.
        let commands: u64 = if cfg!(miri) { 2 } else { 8 };
        let mut h = with_internal_direct_memory_access(h, &memory);
        let mut buffer = vec![0u8; 128 * 512];
        sd::read_blocks(&mut h, &card, 2048, buffer.as_chunks_mut().0).unwrap();
        assert_eq!(buffer, reference);
        for k in 1..commands {
            sd::read_blocks(&mut h, &card, 2048 + 128 * k, buffer.as_chunks_mut().0).unwrap();
        }
        h.registers_mut().direct_memory_access_corrupts = true;
        sd::read_blocks(&mut h, &card, 2048, buffer.as_chunks_mut().0).unwrap();
        assert_ne!(buffer, reference);
    }
}
