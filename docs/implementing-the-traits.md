# The two traits a caller implements

The driver reaches memory and time through two traits, and each trait's documentation states its
contract in a `# Contract` section. This document gathers both contracts for a caller who is
writing an implementation.

## `RegisterWindowAndClock`

`host_controller::RegisterWindowAndClock` is the register window and a clock. In short:

- Each `read` or `write` is one 32-bit access at the window's base plus the offset, taken at the
  moment you call it. Nothing may merge, split, repeat, drop or reorder it against another access to
  the window: a read at the data FIFO (first input, first output) offset takes a word out of the
  FIFO, and several writes start the controller. Use volatile accesses to a device mapping. Every
  offset the driver passes is a multiple of 4 below `registers::USED_REGISTER_WINDOW_BYTES`.
- `now_microseconds` counts microseconds from any fixed point and may wrap. It must keep
  advancing, because every wait in the driver ends only when the clock passes its deadline.

## `DirectMemoryAccessRegion`

`internal_direct_memory_access::DirectMemoryAccessRegion` is the memory the internal direct memory
access (IDMAC) reads and writes, used only after `HostController::with_internal_direct_memory_access`.
The region starts on a page (`internal_direct_memory_access::PAGE_BYTES`). It holds one page of
descriptors, then 1 to `MAXIMUM_DESCRIPTORS` data pages, all below 4 GiB as the controller addresses
them. The driver calls `barrier` twice in each transfer. The first call comes after it writes the
descriptors and the data, before the register writes that start the controller. The second comes
after the controller has finished, before the driver reads the data back. While the transfer runs,
the driver polls each descriptor's own bit with `read_u32`, with no barrier in between.

- Where the direct memory access (DMA) is coherent with the processor's caches, the accessors are
  plain loads and stores to the region. `barrier` is a fence that orders memory accesses against
  device accesses, such as `fence iorw, iorw` on RISC-V or `dsb sy` on Arm.
- Where it is not coherent, map the region uncached and keep `barrier` that fence. A cached
  mapping works only if `barrier` writes the region's dirty cache lines back to memory and
  invalidates them, and `read_u32` and `read_bytes` invalidate the lines they read first. The
  driver does no cache maintenance of its own.

The trait is `unsafe` to implement, because the controller reads and writes the region's memory
with nothing in Rust checking. The implementation makes four promises, for as long as the value
lives. The bus address it reports is where the controller sees the region's first byte. Its
type is `VirtualDeviceAddress`, from the `memory_address_kinds` crate: the address an
input-output memory management unit (IOMMU) translates, or the controller's own view of physical
memory where there is none. The memory is valid for the region's length. Nothing else reaches the
memory: no other mapping, no other owner, no other device. And it stays mapped. The driver takes
the region by value and keeps it for the controller's life, and every transfer stops the IDMAC
before it returns. If a stop does not clear, the driver leaks the region when you drop the
controller or take its window back, and never releases it under a controller that may still write
it.
