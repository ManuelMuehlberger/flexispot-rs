//! Keypad button state as carried in a type `0x02` frame.

use crate::frame::Frame;

/// Frame type of the keypad's reply to a poll.
pub const TYPE_BUTTONS: u8 = 0x02;

/// A set of buttons. The low byte is payload byte 0, the high byte payload byte 1.
#[derive(Clone, Copy, PartialEq, Eq, Default, Hash)]
pub struct Buttons(u16);

impl Buttons {
    /// No button pressed.
    pub const NONE: Buttons = Buttons(0x0000);
    /// UP (move up while held).
    pub const UP: Buttons = Buttons(0x0001);
    /// DOWN (move down while held).
    pub const DOWN: Buttons = Buttons(0x0002);
    /// Preset 1.
    pub const PRESET1: Buttons = Buttons(0x0004);
    /// Preset 2.
    pub const PRESET2: Buttons = Buttons(0x0008);
    /// Labelled "stand" on some keypads.
    pub const PRESET3: Buttons = Buttons(0x0010);
    /// M (memory): followed by a preset button, stores the current height.
    pub const MEMORY: Buttons = Buttons(0x0020);
    /// Labelled "sit" on some keypads. Lives in payload byte 1.
    pub const PRESET4: Buttons = Buttons(0x0100);

    /// Preset button for slot 1–4.
    pub const fn preset(slot: u8) -> Option<Buttons> {
        match slot {
            1 => Some(Self::PRESET1),
            2 => Some(Self::PRESET2),
            3 => Some(Self::PRESET3),
            4 => Some(Self::PRESET4),
            _ => None,
        }
    }

    /// The raw bits: payload byte 0 is the low byte, byte 1 the high byte.
    pub const fn bits(self) -> u16 {
        self.0
    }

    /// Buttons from raw bits, including bits without a named constant.
    pub const fn from_bits(bits: u16) -> Buttons {
        Buttons(bits)
    }

    /// Decode the payload of a button frame, e.g. one sent by an original
    /// keypad on the same bus. `None` if it is not a 2-byte payload.
    pub fn from_payload(payload: &[u8]) -> Option<Buttons> {
        match payload {
            [lo, hi] => Some(Buttons(u16::from_le_bytes([*lo, *hi]))),
            _ => None,
        }
    }

    /// No button pressed.
    pub const fn is_none(self) -> bool {
        self.0 == 0
    }

    /// All buttons in `other` are pressed.
    pub const fn contains(self, other: Buttons) -> bool {
        self.0 & other.0 == other.0
    }

    /// The 2-byte payload of the button frame.
    pub const fn payload(self) -> [u8; 2] {
        [self.0 as u8, (self.0 >> 8) as u8]
    }

    /// The reply frame reporting these buttons.
    pub fn frame(self) -> Frame {
        // A 2-byte payload always fits.
        Frame::encode(TYPE_BUTTONS, &self.payload()).unwrap()
    }
}

impl core::ops::BitOr for Buttons {
    type Output = Buttons;
    fn bitor(self, rhs: Buttons) -> Buttons {
        Buttons(self.0 | rhs.0)
    }
}

impl core::fmt::Debug for Buttons {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        const NAMES: [(Buttons, &str); 7] = [
            (Buttons::UP, "UP"),
            (Buttons::DOWN, "DOWN"),
            (Buttons::PRESET1, "P1"),
            (Buttons::PRESET2, "P2"),
            (Buttons::PRESET3, "P3"),
            (Buttons::PRESET4, "P4"),
            (Buttons::MEMORY, "M"),
        ];
        if self.is_none() {
            return f.write_str("NONE");
        }
        let mut first = true;
        let mut known = 0;
        for (b, name) in NAMES {
            known |= b.0;
            if self.contains(b) {
                if !first {
                    f.write_str("+")?;
                }
                f.write_str(name)?;
                first = false;
            }
        }
        let rest = self.0 & !known;
        if rest != 0 {
            if !first {
                f.write_str("+")?;
            }
            write!(f, "{rest:#06x}")?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn frames_match_known_packets() {
        let cases: [(Buttons, [u8; 8]); 8] = [
            (Buttons::NONE, [0x9B, 0x06, 0x02, 0x00, 0x00, 0x6C, 0xA1, 0x9D]),
            (Buttons::UP, [0x9B, 0x06, 0x02, 0x01, 0x00, 0xFC, 0xA0, 0x9D]),
            (Buttons::DOWN, [0x9B, 0x06, 0x02, 0x02, 0x00, 0x0C, 0xA0, 0x9D]),
            (Buttons::PRESET1, [0x9B, 0x06, 0x02, 0x04, 0x00, 0xAC, 0xA3, 0x9D]),
            (Buttons::PRESET2, [0x9B, 0x06, 0x02, 0x08, 0x00, 0xAC, 0xA6, 0x9D]),
            (Buttons::PRESET3, [0x9B, 0x06, 0x02, 0x10, 0x00, 0xAC, 0xAC, 0x9D]),
            (Buttons::PRESET4, [0x9B, 0x06, 0x02, 0x00, 0x01, 0xAC, 0x60, 0x9D]),
            (Buttons::MEMORY, [0x9B, 0x06, 0x02, 0x20, 0x00, 0xAC, 0xB8, 0x9D]),
        ];
        for (b, expected) in cases {
            assert_eq!(b.frame().as_bytes(), &expected, "{b:?}");
            assert_eq!(Buttons::from_payload(b.frame().payload()), Some(b));
        }
    }

    #[test]
    fn combinations_and_debug() {
        let mp = Buttons::MEMORY | Buttons::PRESET4;
        assert!(mp.contains(Buttons::PRESET4) && !mp.contains(Buttons::UP));
        assert_eq!(format!("{mp:?}"), "P4+M");
        assert_eq!(format!("{:?}", Buttons::from_bits(0x8001)), "UP+0x8000");
        assert_eq!(Buttons::from_payload(&[1]), None);
    }
}
