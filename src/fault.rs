//! Error codes the control box shows on the display.

use core::fmt;

/// A fault code shown on the display, e.g. `E01`, `A5r` (ASR), `H0t`.
#[derive(Clone, Copy, PartialEq, Eq, Hash)]
pub struct Fault([u8; 3]);

impl Fault {
    /// Recognise a fault from display text. Other text (such as `S -` while
    /// storing a preset) is not a fault.
    pub fn from_text(text: [u8; 3]) -> Option<Fault> {
        let is_e_code = text[0] == b'E' && text[1].is_ascii_digit() && text[2].is_ascii_digit();
        let known = matches!(&text, b"A5r" | b"H0t" | b"Hot" | b"HOt");
        (is_e_code || known).then_some(Fault(text))
    }

    /// The code as shown on the display, e.g. `"E01"`.
    pub fn code(&self) -> &str {
        core::str::from_utf8(&self.0).unwrap_or("???")
    }

    /// Short human-readable meaning, where known.
    pub fn description(&self) -> &'static str {
        match &self.0 {
            b"E01" => "over-current / excess load",
            b"E02" => "motor timeout",
            b"E03" | b"E04" | b"E05" | b"E06" | b"E07" => "hall sensor error",
            b"E08" => "communication error",
            b"E10" => "motor short circuit",
            b"E11" => "over-temperature",
            b"E30" => "overload protection",
            b"A5r" => "anti-collision stop (ASR)",
            b"H0t" | b"Hot" | b"HOt" => "motor overheated, let it cool down",
            _ => "unknown fault",
        }
    }

    /// Faults the user can clear by holding DOWN until the desk reaches its
    /// lowest position and reports a height again.
    pub fn resettable_by_holding_down(&self) -> bool {
        matches!(&self.0, b"A5r" | b"E03" | b"E04" | b"E05" | b"E06" | b"E07" | b"E30")
    }
}

impl fmt::Debug for Fault {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.code())
    }
}

impl fmt::Display for Fault {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{} ({})", self.code(), self.description())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn classifies() {
        assert!(Fault::from_text(*b"E01").is_some());
        assert!(Fault::from_text(*b"A5r").unwrap().resettable_by_holding_down());
        assert!(Fault::from_text(*b"S -").is_none());
        assert!(Fault::from_text(*b"5 -").is_none());
    }
}
