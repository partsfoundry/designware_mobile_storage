# Running the proofs

The proofs need Kani, which `rustup` does not install. Run `cargo install --locked kani-verifier
--version 0.68.0`, then `cargo kani setup`. The setup step downloads a model checker, so it needs
network access. Continuous integration uses version 0.68.0, and another version may verify
differently.

## All the harnesses

`cargo kani`, from the crate's directory, runs all twenty-three harnesses one at a time. That took
29 minutes on an `x86_64` Linux machine with 80 threads. The slowest harness took about 240 seconds
and the next two about 210 each. The heaviest peaks near 3.5 gigabytes of resident memory (6
gigabytes counting the file cache of the whole run). Continuous integration runs two at a time with
`cargo kani --jobs 2 --output-format=terse`; Kani verifies in parallel only with terse output, and
two heavy harnesses fit a 16 gigabyte machine.

## One harness

To run one harness, give its full path and `--exact`. Most take seconds:

```sh
cargo kani --harness proofs::the_clock_divider_is_total --exact
```

A passing run prints several things that look alarming. All of them are normal:

- `warning: use of an unstable feature`, which Kani sets for itself.
- `warning: Found the following unsupported constructs: caller_location (1), foreign function (1)`,
  followed by "Verification will fail if one or more of these constructs is reachable". A harness
  that ends in `VERIFICATION:- SUCCESSFUL` never reached them.
- Many `aborting path on assume(false)` lines. They mark paths that a harness's assumptions rule
  out.
- A check described as unreachable code. It reports code that cannot run, and it is no failure.
- Source paths under `/home/runner/.rustup`, a directory that does not exist on your machine. They
  come from the toolchain Kani ships.

Trust the last line of the run: `Complete - 23 successfully verified harnesses, 0 failures, 23
total.`

## One falsification patch

Every harness carries a patch under `falsifications/` that breaks the property it proves, so you can
watch a harness that stopped checking something fail.

```sh
patch -p1 --no-backup-if-mismatch < falsifications/proofs.the_clock_divider_is_total.patch
cargo kani --harness proofs::the_clock_divider_is_total --exact   # ends VERIFICATION:- FAILED
git checkout -- src
```

The harness name is the part of the patch's file name after `proofs.`. The run ends with
`Complete - 0 successfully verified harnesses, 1 failures, 1 total.`, and the failed check names
the assertion that the patch breaks, here `(divider == 0) == (base <= target)`.
`git checkout -- src` reverts the patch.
