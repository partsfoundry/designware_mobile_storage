# Stranger run, 2026-12-10

An agent with no earlier context in this repository cloned it fresh at `aebed50` and followed the
README alone to a build, the tests and the proofs. It read the crate's README, its rustdoc
(`cargo doc`) and the dependency and test snippets, and no source. Everything below is what the
README did not say, or said wrongly, with the evidence for each.

## The configuration

- An x86_64 Linux host (Ubuntu 26.04), 80 hardware threads and 125 gigabytes of memory.
- Rust stable 1.100.1, with the RISC-V bare-metal target already installed.
- Kani 0.68.0 and the C Bounded Model Checker (CBMC) 6.11.0 already installed, so the README's install steps were not measured.
- Other Kani runs shared the machine for the whole proof run, so the times below run long and do
  not measure the crate. They do not contradict the README's figures.

## What it took

| step | command | result |
|---|---|---|
| build | `cargo build` | clean |
| tests | `cargo test --features simulator` | 149 unit tests, 11 in `tests/simulator.rs` and 11 doctests pass, 1 doctest ignored |
| tests without the feature | `cargo test` | 148 unit tests and 10 doctests pass; `tests/simulator.rs` does not run, as the README says |
| a bare-metal build | `cargo build --lib --target riscv64imac-unknown-none-elf` | clean |
| documentation | `cargo doc --no-deps` | clean, no warnings; the crate page repeats the README |
| the dependency and test snippets | pasted into a new crate with a `git` dependency pinned at `aebed50`, `cargo test` | the `first_sector` test passes |
| proofs | `cargo kani` | 22 of 22 harnesses verified, 62 minutes 43 seconds of wall clock, 7.9 gigabytes peak resident memory (shared machine) |
| one falsification | `patch -p1 --no-backup-if-mismatch < falsifications/proofs.the_clock_divider_is_total.patch`, then `cargo kani --harness proofs::the_clock_divider_is_total --exact` | fails at `(divider == 0) == (base <= target)`, as the README promises; 2 seconds |

Harness times of the proof run, in seconds, on the shared machine: 623
`writing_a_block_sends_only_the_block_asked_for`, 550 `a_bring_up_starts_over_from_whatever_a_failed_one_left`,
533 `a_card_is_brought_up_only_through_every_step`, 476
`each_bring_up_command_goes_to_a_card_state_that_accepts_it`, 443
`reading_a_block_never_writes_the_card_or_leaves_the_region`, 403
`configuring_a_card_is_total_against_any_controller`, 244 `bringing_a_card_up_is_total_against_any_controller`,
152 `a_failed_multiple_block_data_phase_is_stopped`, 147 `a_queue_transfer_stays_inside_its_buffer`,
114 `a_card_that_keeps_reporting_busy_is_given_up_on_once_the_deadline_passes`, 30
`the_direct_memory_access_wait_returns_once_its_deadline_has_passed`, and the other eleven
under 5 seconds each.

## Findings

1. **The README promised warnings that did not appear.** It lists "fourteen `trailing semicolon in
   macro used in expression position` warnings, the first at `src/command.rs:252`" among the
   expected output of `cargo kani`. This run printed none of them, in the whole run or in the
   first compile. The other expected warnings did appear: `use of an unstable feature`, the
   unsupported constructs (`caller_location (1)`, `foreign function (1)`), the `assume(false)`
   lines, the unreachable-code checks and the `/home/runner/.rustup` paths. A stranger who
   looked for the fourteen would wonder whether the run was the right one. The README no longer
   lists that warning.
2. **A falsification patch applies with a large offset.** `patch` reported `Hunk #1 succeeded at
   507 (offset 309 lines)`. It still applies and still fails its harness. Nothing keeps the
   patches' context current. Filed as issue 76.

Not a finding against the README: a first `cargo kani` failed after 12 minutes with `Failed to
invoke goto-instrument: Text file busy` because the agent had started a second Kani run in another
clone at the same time. Run alone, the same command succeeded.

## What the README got right

The dependency lines, the example code, the proof count (twenty-two) and the falsification promise
held. The "Building and testing" section names `--features simulator` and the bare-metal command,
and the README's explanation of the simulator skip matched what Cargo did. Every harness verified.
