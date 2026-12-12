# Contributing

Issues first: the bug report and feature request forms are the front door, and blank issues are
off so a report lands in a shape somebody can act on. Changes go through pull requests; the
shared workflows are the gate, and a red job names its own fix.

## Who contributes

Outside contributions are welcome and are reviewed by what the diff does and what the proofs say.
Contributors may use any tools they like. Whether to say which is up to the author; the project
neither requires nor forbids it.

## What the gates will ask of a change

- The crate stays `no_std`-friendly and free of vocabulary from any other tree (the `standalone`
  job reads for it). Its license is `(MIT OR Apache-2.0) AND ISC`: a contribution is dual licensed
  `MIT OR Apache-2.0`, and the parts adapted from OpenBSD's `dwmmc.c` keep their ISC notice, which
  `LICENSE-ISC` holds. Code adapted from another permissive source carries that source's notice the
  same way; GPL code is never copied.
- A proof harness carries a falsification patch, or a reason of at least 200 characters that it
  cannot.
- A dependency new to the graph holds the pull request until a maintainer approves it, and so does a
  breaking change against the last release. The hold check stays red until the maintainer clears
  the hold.
