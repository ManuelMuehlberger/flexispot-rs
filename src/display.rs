//! Decoding the three 7-segment bytes of a type `0x12` frame.
//!
//! Bit layout per byte: `DP G F E D C B A` (bit 7 = decimal point).

use crate::Height;

/// Frame type of the control box's display content.
pub const TYPE_DISPLAY: u8 = 0x12;

const DOT: u8 = 0x80;

/// What the keypad display shows.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Reading {
    /// All segments off: the display is asleep.
    Blank,
    /// A height in centimetres, e.g. `79.5` or `116`.
    Height(Height),
    /// Anything else, as three ASCII characters (`?` for unknown patterns):
    /// error codes like `E01` / `A5r`, or `S -` while storing a preset.
    Text([u8; 3]),
}

impl Reading {
    /// The text, if this is a [`Reading::Text`].
    pub fn text(&self) -> Option<&str> {
        match self {
            Reading::Text(t) => core::str::from_utf8(t).ok(),
            _ => None,
        }
    }
}

fn digit(seg: u8) -> Option<u8> {
    Some(match seg & !DOT {
        0x3F => 0,
        0x06 => 1,
        0x5B => 2,
        0x4F => 3,
        0x66 => 4,
        0x6D => 5,
        0x7D => 6,
        0x07 => 7,
        0x7F => 8,
        0x6F => 9,
        _ => return None,
    })
}

/// Best-effort character for any segment pattern. Digits win over look-alike
/// letters (`5`/`S`, `0`/`O`), so `ASr` reads as `A5r`.
pub fn segment_char(seg: u8) -> u8 {
    if let Some(d) = digit(seg) {
        return b'0' + d;
    }
    match seg & !DOT {
        0x00 => b' ',
        0x40 => b'-',
        0x08 => b'_',
        0x77 => b'A',
        0x7C => b'b',
        0x39 => b'C',
        0x58 => b'c',
        0x5E => b'd',
        0x79 => b'E',
        0x71 => b'F',
        0x3D => b'G',
        0x76 => b'H',
        0x74 => b'h',
        0x30 => b'I',
        0x1E => b'J',
        0x38 => b'L',
        0x54 => b'n',
        0x5C => b'o',
        0x73 => b'P',
        0x67 => b'q',
        0x50 | 0x31 => b'r',
        0x78 => b't',
        0x3E => b'U',
        0x1C => b'u',
        0x6E => b'Y',
        _ => b'?',
    }
}

/// Decode the three segment bytes of a display frame.
///
/// Assumes the desk displays centimetres (the factory setting). On a desk set
/// to inches the "height" is in tenths of an inch.
pub fn decode(segs: [u8; 3]) -> Reading {
    if segs.iter().all(|&s| s & !DOT == 0) {
        return Reading::Blank;
    }

    // A leading blank digit counts as 0 (heights below 100 cm on some boxes).
    let first = if segs[0] & !DOT == 0 { Some(0) } else { digit(segs[0]) };
    let digits = [first, digit(segs[1]), digit(segs[2])];

    if let [Some(a), Some(b), Some(c)] = digits {
        let value = a as u16 * 100 + b as u16 * 10 + c as u16;
        // Digits after the decimal point. The point belongs to the digit it follows.
        let decimals = if segs[0] & DOT != 0 {
            2
        } else if segs[1] & DOT != 0 {
            1
        } else {
            0
        };
        // Height in millimetres = value * 10 / 10^decimals.
        let mm = match decimals {
            0 => value * 10,
            1 => value,
            _ => value / 10,
        };
        return Reading::Height(Height::from_mm(mm));
    }

    Reading::Text([segment_char(segs[0]), segment_char(segs[1]), segment_char(segs[2])])
}

#[cfg(test)]
mod tests {
    use super::*;

    fn h(mm: u16) -> Reading {
        Reading::Height(Height::from_mm(mm))
    }

    #[test]
    fn decodes_captured_heights() {
        assert_eq!(decode([0x07, 0xEF, 0x3F]), h(790)); // 79.0
        assert_eq!(decode([0x07, 0xEF, 0x6F]), h(799)); // 79.9
        assert_eq!(decode([0x7F, 0xBF, 0x3F]), h(800)); // 80.0
        assert_eq!(decode([0x7F, 0xBF, 0x06]), h(801)); // 80.1
    }

    #[test]
    fn decodes_integer_height() {
        assert_eq!(decode([0x06, 0x06, 0x7D]), h(1160)); // 116
    }

    #[test]
    fn decodes_blank() {
        assert_eq!(decode([0x00, 0x00, 0x00]), Reading::Blank);
    }

    #[test]
    fn decodes_error_text() {
        assert_eq!(decode([0x79, 0x3F, 0x06]), Reading::Text(*b"E01"));
        assert_eq!(decode([0x79, 0x3F, 0x06]).text(), Some("E01"));
        assert_eq!(decode([0x77, 0x6D, 0x50]), Reading::Text(*b"A5r"));
        assert_eq!(decode([0x76, 0x3F, 0x78]), Reading::Text(*b"H0t"));
    }
}
