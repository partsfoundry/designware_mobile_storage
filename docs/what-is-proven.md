# What the harnesses prove

Each property below has a Kani harness in `src/proofs.rs`, twenty-three in all. The README's
"What is proven" section is the short form; this document is the list whole.

## Fields, descriptors and card registers

- A first input, first output (FIFO) step never moves more than the transfer still owes. A write
  step never moves more than the FIFO has room for, whatever `STATUS_REGISTER` says.
- A block range the driver admits lies inside the card. It also lies inside what the command's
  32-bit argument can name.
- An internal direct memory access (IDMAC) descriptor chain describes exactly the transfer's bytes.
  It keeps each buffer inside the region's data pages and links only to descriptors in its own
  chain page.
- A field read from a 128-bit register never exceeds its width.
- Decoding any card-specific data (CSD) register, as Secure Digital (SD) or as an eMMC, sizes the
  card without overflow. It sizes nothing for an unknown structure or a block length under 512
  bytes.
- The extended card specific data (`EXT_CSD`) sector count comes from bytes 212 to 215 of any
  buffer. A buffer too short for it gives zero.
- Decoding a 512-byte `EXT_CSD` register reads every field the crate exposes from its byte offset.
  Its bus mode follows the low nibble of byte 183, with a reserved mode for any other nibble.

## Nothing panics, and every wait ends

The harnesses below assume nothing of the controller. Every register read and every descriptor word
in direct memory access (DMA) memory is whatever the solver picks. The solver also picks the clock's
readings, and the harnesses assume only that time passes. From some reading on, each reading is
more than the deadline past every earlier one. Before that reading the clock may wrap past 2^64,
stand still or jump either way.

They prove that no path panics, overflows or indexes out of bounds, and that each wait ends. They do
not prove that the driver does the right thing with a faithful controller. The host tests against
the simulated controller cover that. Only a board shows it for silicon.

- A wait ends at the first clock reading past its deadline and reads the clock no more.
- The IDMAC wait ends once the clock has passed its deadline, however the controller rewrites the
  descriptors. The deadline restarts only when one more descriptor has closed, so at most once per
  descriptor in the chain (bounded here at two).
- The card clock divider is total for any base and target: no zero divisor, no overflow, no panic.
  It bypasses the divider exactly when the base is at or below the target.
- A command word carries the start bit and the command's own index. It never carries the
  clock-update-only bit. It has a data phase exactly when the command has one, and the write bit
  only on a write.
- Sending a command with no data phase ends and never panics, whatever the controller answers. Every
  error names this command, and a bad response carries the status bit that made it bad. A short
  response leaves words 1 to 3 zero.
- A reset and a card clock change end and never panic. From a 50 megahertz base the card then runs
  at or below any target asked for. When the target is below the divider's range, it runs at the
  slowest rate the divider has.
- A FIFO data phase stays inside its buffer and ends, whatever fill and status the controller
  reports. The proof covers data phases of one or two blocks of 4 or 8 bytes through a FIFO one or
  two words deep. The loop's arithmetic does not depend on the length, and the FIFO step proof above
  holds for any length.
- A two-block data phase through the FIFO that fails ends with `CMD12` sent, unless the controller
  reported its own automatic stop. A card left sending or receiving answers nothing else.
- Reading one block through the IDMAC never sends a write command. The driver touches the DMA region
  only inside it.
- Writing one block through the IDMAC sends at most one write command, of 512 bytes, addressed to
  the block asked for. It sends that command only when the card has that block.
- The steps of identification end, never panic and never send a write command. They are reset,
  `CMD0`, `CMD8`, power-up and addressing on the polled host, then configuration (an eMMC's
  `EXT_CSD` read through the IDMAC). A configured SD card has a capacity and runs no faster than 25
  megahertz. `identify` itself only builds a `Card` from these steps' results. As one harness it ran
  past five minutes.

## Whole sequences

The harnesses of whole sequences use a clock that passes every deadline at each reading. They bound
their loops by what the controller reports rather than by time. The two wait harnesses above cover a
clock that takes longer, and every wait in the driver is one of those two loops.

The bring-up harnesses below judge `identify` against the card state machine of the SD specification
and the eMMC standard: idle, ready, identification, standby, transfer. The card starts in any state,
with any address and bus width. The controller starts with any bus width and clock, as an earlier
bring-up that failed anywhere might leave them.

For each command the solver picks whether the card answered, stayed silent or had its answer
garbled, and it picks the response words. The controller reports that choice and otherwise carries
out each command at once. A controller that fails some other way reaches the driver as the same
error from the same call, and the harnesses above cover it. The harnesses assume one thing of a
card: an SD card publishes a relative address other than zero.

- Every command `identify` sends is legal in the state the card is in. No step runs before the one
  it needs, and an application command always follows `CMD55`. `CMD9` and `CMD7` go to the card's
  own address, and no command writes.
- A card comes back from `identify` only after it went from `CMD0` through every state to transfer.
  The `Card` names the address, the operation conditions register (OCR) and the kind of the card.
  An SD card has its 512-byte block length and the bus width the slot allows. An eMMC has had its
  `EXT_CSD` read on a 1-bit bus, and the controller runs the transfer clock.
- Whatever a failed bring-up left, the next one resets the controller and powers the slot. It drops
  the bus to 1 bit at the identification clock and sends `CMD0` before anything else. A card it
  hands back runs one bus width on the card, the controller and the `Card`.
- Against a card that reports busy to every `ACMD41` or `CMD1`, power-up ends with
  `InitializationError::PowerUp` and the last OCR. It sends at most one more power-up command once
  the clock has passed its one-second deadline. The clock runs forward at any pace, from any start
  below 2^62.

Kani installs and runs as [running the proofs](running-the-proofs.md) describes.
