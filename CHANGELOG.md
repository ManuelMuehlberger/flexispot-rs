# Changelog

All notable changes to this crate are documented here. The format follows
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and the crate uses
[Semantic Versioning](https://semver.org/).

## [0.2.0] - 2026-12-09

### Added

- `sim` feature: a simulated control box (`sim::ControlBox`) and a test
  bench (`sim::Bench`) that wires it to a `Desk` byte by byte, with motor,
  presets, display sleep, faults and the WAKE line.
- `Desk::assume_height`: seed the height before the display shows one (e.g.
  the height saved before a reboot). `Status::height_estimated` tells the
  two apart, and a `MoveTo` started from an estimate re-plans on the first
  real height.
- `Desk::set_config`: change the configuration at runtime.
- The simulator is configurable for robustness testing: separate coast up
  and down, jitter in coast, speed and start delay, sparse
  (`display_every`) and late (`display_lag_ms`) height reports, the poll
  interval (`cycle_ms`), and line noise. All randomness comes from `seed`.
- `MoveResult::start`, `MoveResult::released`, `coast_mm()` and
  `distance_mm()`, so callers can measure and tune how far the desk coasts.

### Changed

- Default `lead_up_mm` / `lead_down_mm` are now 7 / 8 mm (were 10 / 10),
  measured on an E7: it coasts ~6 mm going up and ~7.5 mm going down.

### Changed (breaking)

- `Status`, `MoveResult`, `Stats`, `State` and `Rejected` are now
  `#[non_exhaustive]`, so fields and variants can be added later without a
  breaking release. Matches on `State` and `Rejected` need a `_` arm.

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

[0.2.0]: https://github.com/ManuelMuehlberger/flexispot-rs/releases/tag/v0.2.0
[0.1.0]: https://github.com/ManuelMuehlberger/flexispot-rs/releases/tag/v0.1.0
