# Changelog

All notable changes to this crate are documented here. The format follows
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and the crate uses
[Semantic Versioning](https://semver.org/).

## [0.1.0] - 2026-12-09

First release.

- Frame parser and encoder for the LoctekMotion keypad bus (CRC-16/Modbus),
  with resynchronisation after noise and stray start bytes.
- 7-segment display decoding: heights, text, error codes.
- Fault codes (`E01`…, `A5r`, `H0t`) with descriptions.
- `Desk`: keypad emulator that answers every poll. Supports hold, release,
  stop, preset recall, preset store, move to height and the WAKE line, with
  leases and timeouts on every move it drives.
- `no_std`, no allocation, no unsafe code. MSRV 1.71.

[0.1.0]: https://github.com/ManuelMuehlberger/flexispot-rs/releases/tag/v0.1.0
