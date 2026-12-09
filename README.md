# flexispot-rs

[![crates.io](https://img.shields.io/crates/v/flexispot.svg)](https://crates.io/crates/flexispot)
[![docs.rs](https://docs.rs/flexispot/badge.svg)](https://docs.rs/flexispot)
[![CI](https://github.com/ManuelMuehlberger/flexispot-rs/actions/workflows/ci.yml/badge.svg)](https://github.com/ManuelMuehlberger/flexispot-rs/actions/workflows/ci.yml)

A `no_std` Rust library for the keypad bus of FlexiSpot standing desks
(LoctekMotion control boxes). It implements the protocol and a complete
keypad emulator, so a microcontroller can replace or sit alongside the
original keypad: move up and down, recall and store presets, go to an exact
height, and read the height and error codes.

The crate has no hardware access and no allocations. You give it the bytes from
the control box and the time; it gives back the bytes to send and the level of
the WAKE line. That keeps it portable (ESP32, RP2040, STM32, Linux with a USB
UART) and testable on a PC. Every behaviour is checked against a
logic-analyzer capture of a real keypad.

Tested on a FlexiSpot E7 with a CB38M2B control box. Other Loctek-based desks
that use the same RJ45 keypad bus should work. Reports are welcome.

## How the bus works

The control box is the **bus master**. Every ~31 ms it sends a display
frame and then a poll, and the keypad must answer **every** poll with exactly
one button frame, never transmitting on its own:

```text
box    → 9B 07 12 d1 d2 d3 CRC CRC 9D   display: three 7-segment bytes
box    → 9B 04 11 7C C3 9D              poll: "which buttons are down?"
keypad → 9B 06 02 b0 b1 CRC CRC 9D      buttons (00 00 = none)
```

Frames are `9B LEN TYPE PAYLOAD CRC_HI CRC_LO 9D`; `LEN` counts the bytes
after itself, and the CRC is CRC-16/Modbus over `LEN..PAYLOAD`. A held button
is reported in every reply. A preset tap is reported in three consecutive
replies, and the box then moves to the preset by itself.

Firmware that sends button frames on its own timers, instead of answering
polls, gets stuttering moves, ASR errors and unreliable presets. This crate
only ever replies.

## Usage

```toml
[dependencies]
flexispot = "0.1"
```

Wire the bus UART at **9600 8N1** and drive one loop like this (pseudo-HAL):

```rust
use flexispot::{Command, Config, Desk, Height, Parser};

let mut desk = Desk::new(Config::default());
let mut parser = Parser::new();

loop {
    let now = millis();

    // 1. Every byte from the control box. Answer polls immediately.
    while let Some(byte) = uart.read_byte() {
        match parser.push(byte) {
            Some(Ok(frame)) => {
                if let Some(reply) = desk.handle_frame(&frame, now) {
                    uart.write(reply.as_bytes());
                }
            }
            Some(Err(e)) => desk.handle_frame_error(e),
            None => {}
        }
    }
    // If the line has been quiet for ~3 ms in the middle of a frame:
    // if let Some(e) = parser.line_idle() { desk.handle_frame_error(e) }

    // 2. Timers and the WAKE line (RJ45 pin 4), every 10–20 ms.
    wake_pin.set(desk.tick(now));

    // 3. Commands, from buttons, a web UI, ...
    if button_pressed() {
        desk.command(Command::MoveTo(Height::from_mm(1050)), now).ok();
    }
    let status = desk.status(now); // height, state, fault, link, counters
}
```

The reply has to go out within a few milliseconds of the poll. On a
multitasking system, run step 1 in its own high-priority task. `Desk` is plain
data, so it can sit behind a mutex. Timestamps from different threads don't
have to be ordered.

`cargo run --example replay` feeds the real capture in
`tests/fixtures/` through the library and prints what it does.

### Commands

| Command | Effect |
|---|---|
| `Hold(Up / Down)` | Hold the button. Repeat it at least every `hold_lease_ms` (1 s), or the desk is released. |
| `Release` | Let go. |
| `Stop` | Stop anything, including a preset move the box runs itself. |
| `Preset(1..=4)` | A 3-poll tap of the preset button. |
| `StorePreset(1..=4)` | M, then the preset button: store the current height. |
| `MoveTo(height)` | Hold UP/DOWN and release early to allow for coasting. Aborts on stall, wrong direction, missing height reports, or a 45 s timeout. |
| `Wake` | Pulse the WAKE line (needed when the box is asleep and not polling). |

`MoveTo` releases the button `lead_up_mm` / `lead_down_mm` (default 10 mm)
before the target, because the desk coasts about 1 cm after release. Check
`status.last_move.error_mm()` and adjust for your desk.

### Safety

* Every move the library drives ends by itself: holds expire, and `MoveTo`
  has stall, telemetry and total timeouts.
* When the display shows a fault (`E01`, `A5r`, `H0t`, ...), the library
  refuses presets and `MoveTo`. It still allows `Hold`, because holding DOWN
  is how ASR is reset.
* It never pulses WAKE while the desk is moving: on some boxes that acts as
  a brake and triggers ASR.
* It never panics on bad input. The parser resynchronises after noise and
  stray start bytes.

## Wiring

RJ45 keypad connector, as seen from the control box:

| Pin | Signal |
|---|---|
| 4 | WAKE ("PIN 20"), idle high, pull low to wake the box |
| 5, 6 | Serial data (the two directions) |
| 7 | GND |
| 8 | +5 V |

Published pinouts label pins 5 and 6 from different points of view, so the
direction depends on the source. If `status.stats.frames` stays at 0, swap
the two data lines. The bus runs at 5 V, so use a level shifter for 3.3 V
microcontrollers. Check the pinout on your own desk before connecting
anything.

## Limitations

* The display is assumed to be in **centimetres** (the factory setting).
* The height is unknown until the box shows it. After a reboot, it's
  unknown until the desk moves or a preset is used.
* Frame type `0x15` from the box is counted but not interpreted.

## Credits

Earlier reverse-engineering by
[iMicknl/LoctekMotion_IoT](https://github.com/iMicknl/LoctekMotion_IoT) and
[dimitri-vs/flexispot-esphome](https://github.com/dimitri-vs/flexispot-esphome).

## License

MIT
