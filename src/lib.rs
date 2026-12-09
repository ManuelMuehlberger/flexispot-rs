//! LoctekMotion / FlexiSpot desk bus — protocol and keypad emulation.
//!
//! This crate contains no hardware access. It is driven by three inputs:
//! bytes received from the control box, commands from the user, and the
//! current time in milliseconds. It produces the bytes to send back and the
//! level of the WAKE line (RJ45 pin 4, "PIN 20").
//!
//! # How the bus works
//!
//! The control box is the bus master. Roughly every 31 ms it sends:
//!
//! ```text
//! 9B 04 15 BF C2 9D            type 0x15 (purpose unknown)
//! 9B 07 12 d1 d2 d3 CRC CRC 9D type 0x12: the three 7-segment display bytes
//! 9B 04 11 7C C3 9D            type 0x11: poll — "keypad, which buttons are down?"
//! ```
//!
//! The keypad answers **every** poll with exactly one button frame
//! (`9B 06 02 b0 b1 CRC CRC 9D`) about 0.2 ms after the poll ends, and never
//! transmits on its own. `00 00` means "no button pressed". A button that is
//! held is reported in every reply; a preset tap is reported in three
//! consecutive replies. This was measured on the original keypad with a logic
//! analyzer and matches github.com/dimitri-vs/flexispot-esphome.
//!
//! [`Desk`] implements that keypad: call [`Desk::handle_frame`] for every frame
//! from the control box and send whatever it returns.

#![cfg_attr(not(test), no_std)]
#![forbid(unsafe_code)]
#![warn(missing_docs, missing_debug_implementations)]

pub mod buttons;
pub mod desk;
pub mod display;
pub mod fault;
pub mod frame;
#[cfg(any(test, feature = "sim"))]
pub mod sim;

pub use buttons::Buttons;
pub use desk::{Command, Config, Desk, Direction, MoveResult, Rejected, State, Stats, Status};
pub use display::Reading;
pub use fault::Fault;
pub use frame::{Frame, FrameError, Parser};

/// Monotonic time in milliseconds. Only differences are used.
pub type Millis = u64;

/// A desk height in millimetres (the display resolution is 0.1 cm = 1 mm).
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default)]
pub struct Height(u16);

impl Height {
    /// A height in millimetres.
    pub const fn from_mm(mm: u16) -> Self {
        Height(mm)
    }

    /// The height in millimetres.
    pub const fn mm(self) -> u16 {
        self.0
    }

    /// Signed difference `self - other` in millimetres.
    pub const fn diff(self, other: Height) -> i32 {
        self.0 as i32 - other.0 as i32
    }
}

impl core::fmt::Debug for Height {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        core::fmt::Display::fmt(self, f)
    }
}

impl core::fmt::Display for Height {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "{}.{} cm", self.0 / 10, self.0 % 10)
    }
}
