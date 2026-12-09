//! Wire framing: `9B LEN TYPE PAYLOAD.. CRC_HI CRC_LO 9D`.
//!
//! `LEN` counts the bytes after itself up to and including the `9D` end byte,
//! so a whole frame is `LEN + 2` bytes long. The CRC is CRC-16/Modbus over
//! `LEN`, `TYPE` and `PAYLOAD`, sent high byte first.

use core::fmt;

/// First byte of every frame.
pub const START: u8 = 0x9B;
/// Last byte of every frame.
pub const END: u8 = 0x9D;

/// Longest frame we accept. Real frames are 6–12 bytes long.
pub const MAX_FRAME_LEN: usize = 16;

/// Smallest valid `LEN`: type + CRC (2) + end.
const MIN_LEN_FIELD: u8 = 4;

/// CRC-16/Modbus (poly 0xA001 reflected, init 0xFFFF), as used by the bus.
pub fn crc16_modbus(data: &[u8]) -> u16 {
    let mut crc: u16 = 0xFFFF;
    for &b in data {
        crc ^= b as u16;
        for _ in 0..8 {
            crc = if crc & 1 != 0 { (crc >> 1) ^ 0xA001 } else { crc >> 1 };
        }
    }
    crc
}

/// One complete, CRC-checked frame.
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct Frame {
    bytes: [u8; MAX_FRAME_LEN],
    len: u8,
}

impl Frame {
    /// Build a frame with a correct length byte and CRC.
    /// Returns `None` if the payload does not fit.
    pub fn encode(kind: u8, payload: &[u8]) -> Option<Frame> {
        let total = payload.len() + 6;
        if total > MAX_FRAME_LEN {
            return None;
        }
        let mut bytes = [0u8; MAX_FRAME_LEN];
        bytes[0] = START;
        bytes[1] = (total - 2) as u8;
        bytes[2] = kind;
        bytes[3..3 + payload.len()].copy_from_slice(payload);
        let crc = crc16_modbus(&bytes[1..3 + payload.len()]);
        bytes[total - 3] = (crc >> 8) as u8;
        bytes[total - 2] = crc as u8;
        bytes[total - 1] = END;
        Some(Frame {
            bytes,
            len: total as u8,
        })
    }

    /// The frame type, e.g. `0x11` for a poll.
    pub fn kind(&self) -> u8 {
        self.bytes[2]
    }

    /// The bytes between the type and the CRC.
    pub fn payload(&self) -> &[u8] {
        &self.bytes[3..self.len as usize - 3]
    }

    /// The frame exactly as it goes over the wire.
    pub fn as_bytes(&self) -> &[u8] {
        &self.bytes[..self.len as usize]
    }
}

impl fmt::Debug for Frame {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        for (i, b) in self.as_bytes().iter().enumerate() {
            if i > 0 {
                f.write_str(" ")?;
            }
            write!(f, "{b:02x}")?;
        }
        Ok(())
    }
}

/// Why received bytes did not form a valid frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FrameError {
    /// The length byte is impossible.
    BadLength(u8),
    /// The byte where `9D` belongs is something else.
    MissingEnd,
    /// Checksum mismatch.
    BadCrc,
    /// The line went quiet in the middle of a frame (see [`Parser::line_idle`]).
    Truncated,
}

/// Byte-at-a-time frame parser. Never panics and never allocates.
///
/// If a stray `9B` makes it lock on to the wrong start, the real frame may
/// end up inside the bad one. The parser re-reads those bytes, and if they
/// hold a complete valid frame it returns that frame instead of the error, so
/// a poll is not left unanswered. [`Parser::recoveries`] counts these cases.
#[derive(Debug, Clone)]
pub struct Parser {
    buf: [u8; MAX_FRAME_LEN],
    idx: usize,
    recoveries: u32,
}

impl Default for Parser {
    fn default() -> Self {
        Self::new()
    }
}

impl Parser {
    /// A parser waiting for the start of a frame.
    pub const fn new() -> Self {
        Parser {
            buf: [0; MAX_FRAME_LEN],
            idx: 0,
            recoveries: 0,
        }
    }

    /// How often a valid frame was recovered from inside a bad one (wraps).
    pub fn recoveries(&self) -> u32 {
        self.recoveries
    }

    /// True while a frame has been started but not finished.
    pub fn in_frame(&self) -> bool {
        self.idx > 0
    }

    /// Call when the line has been quiet for a few byte times. Bytes of one
    /// frame arrive back to back, so a gap means the frame was cut short and
    /// the parser must not swallow the start of the next one.
    pub fn line_idle(&mut self) -> Option<FrameError> {
        if self.idx > 0 {
            self.idx = 0;
            Some(FrameError::Truncated)
        } else {
            None
        }
    }

    /// Feed one received byte. Returns a result when a frame ends.
    pub fn push(&mut self, b: u8) -> Option<Result<Frame, FrameError>> {
        match self.idx {
            0 => {
                if b == START {
                    self.buf[0] = b;
                    self.idx = 1;
                }
                None
            }
            1 => {
                if b < MIN_LEN_FIELD || b as usize + 2 > MAX_FRAME_LEN {
                    self.idx = 0;
                    // The bad "length" may itself be the start of the next frame.
                    if b == START {
                        self.buf[0] = b;
                        self.idx = 1;
                    }
                    return Some(Err(FrameError::BadLength(b)));
                }
                self.buf[1] = b;
                self.idx = 2;
                None
            }
            _ => {
                self.buf[self.idx] = b;
                self.idx += 1;
                let total = self.buf[1] as usize + 2;
                if self.idx < total {
                    return None;
                }
                self.idx = 0;
                let result = self.check(total);
                if result.is_err() {
                    if let Some(frame) = self.resync(total) {
                        self.recoveries = self.recoveries.wrapping_add(1);
                        return Some(Ok(frame));
                    }
                }
                Some(result)
            }
        }
    }

    fn check(&self, total: usize) -> Result<Frame, FrameError> {
        if self.buf[total - 1] != END {
            return Err(FrameError::MissingEnd);
        }
        let crc = crc16_modbus(&self.buf[1..total - 3]);
        let got = ((self.buf[total - 3] as u16) << 8) | self.buf[total - 2] as u16;
        if crc != got {
            return Err(FrameError::BadCrc);
        }
        let mut bytes = [0u8; MAX_FRAME_LEN];
        bytes[..total].copy_from_slice(&self.buf[..total]);
        Ok(Frame {
            bytes,
            len: total as u8,
        })
    }

    /// After a bad frame, the real start byte may be among the bytes we just
    /// consumed (we locked onto a stray `9B`). Re-feed everything after the
    /// next `9B`: this either completes the frame that was hidden in there
    /// (returned) or leaves the parser in the middle of the one in progress.
    fn resync(&mut self, total: usize) -> Option<Frame> {
        let pos = self.buf[1..total].iter().position(|&x| x == START)?;
        let mut tail = [0u8; MAX_FRAME_LEN];
        let n = total - (pos + 1);
        tail[..n].copy_from_slice(&self.buf[pos + 1..total]);
        let mut found = None;
        for &x in &tail[..n] {
            // Each nested call works on strictly fewer bytes, so this ends.
            if let Some(Ok(frame)) = self.push(x) {
                found = Some(frame);
            }
        }
        found
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn parse_all(bytes: &[u8]) -> Vec<Result<Frame, FrameError>> {
        let mut p = Parser::new();
        bytes.iter().filter_map(|&b| p.push(b)).collect()
    }

    #[test]
    fn crc_matches_captured_frames() {
        assert_eq!(crc16_modbus(&[0x06, 0x02, 0x00, 0x00]), 0x6CA1);
        assert_eq!(crc16_modbus(&[0x04, 0x11]), 0x7CC3);
        assert_eq!(crc16_modbus(&[0x07, 0x12, 0x07, 0xEF, 0x3F]), 0x5929);
    }

    #[test]
    fn encode_matches_original_keypad() {
        let f = Frame::encode(0x02, &[0x00, 0x01]).unwrap();
        assert_eq!(f.as_bytes(), &[0x9B, 0x06, 0x02, 0x00, 0x01, 0xAC, 0x60, 0x9D]);
        let poll = Frame::encode(0x11, &[]).unwrap();
        assert_eq!(poll.as_bytes(), &[0x9B, 0x04, 0x11, 0x7C, 0xC3, 0x9D]);
    }

    #[test]
    fn parses_back_to_back_frames() {
        let stream = [
            0x9B, 0x04, 0x15, 0xBF, 0xC2, 0x9D, //
            0x9B, 0x07, 0x12, 0x07, 0xEF, 0x3F, 0x59, 0x29, 0x9D, //
            0x9B, 0x04, 0x11, 0x7C, 0xC3, 0x9D,
        ];
        let out = parse_all(&stream);
        assert_eq!(out.len(), 3);
        let kinds: Vec<u8> = out.iter().map(|r| r.unwrap().kind()).collect();
        assert_eq!(kinds, vec![0x15, 0x12, 0x11]);
        assert_eq!(out[1].unwrap().payload(), &[0x07, 0xEF, 0x3F]);
    }

    #[test]
    fn skips_garbage_between_frames() {
        let stream = [0xFF, 0x00, 0x12, 0x9B, 0x04, 0x11, 0x7C, 0xC3, 0x9D, 0xFF];
        let out = parse_all(&stream);
        assert_eq!(out.len(), 1);
        assert_eq!(out[0].unwrap().kind(), 0x11);
    }

    #[test]
    fn rejects_bad_crc() {
        let out = parse_all(&[0x9B, 0x04, 0x11, 0x7C, 0xC4, 0x9D]);
        assert_eq!(out, vec![Err(FrameError::BadCrc)]);
    }

    #[test]
    fn recovers_from_stray_start_byte() {
        // A stray 9B followed by a length that swallows the real frame start.
        let stream = [
            0x9B, 0x07, 0x00, //
            0x9B, 0x04, 0x11, 0x7C, 0xC3, 0x9D, //
            0x9B, 0x04, 0x15, 0xBF, 0xC2, 0x9D,
        ];
        let frames: Vec<u8> = parse_all(&stream)
            .into_iter()
            .filter_map(|r| r.ok())
            .map(|f| f.kind())
            .collect();
        // The poll hidden inside the bad frame is not lost, nor is the next frame.
        assert_eq!(frames, vec![0x11, 0x15]);
    }

    /// Valid frames separated by random noise: never panics, and every frame
    /// that follows a quiet gap (as on the real bus) is received.
    #[test]
    fn survives_noise() {
        let poll = [0x9B, 0x04, 0x11, 0x7C, 0xC3, 0x9D];
        let mut seed: u32 = 0x1234_5678;
        let mut rand = move || {
            seed ^= seed << 13;
            seed ^= seed >> 17;
            seed ^= seed << 5;
            seed
        };
        let mut p = Parser::new();
        let mut received = 0;
        for _ in 0..10_000 {
            for _ in 0..rand() % 20 {
                let mut b = rand() as u8;
                if rand() % 4 == 0 {
                    b = START;
                }
                let _ = p.push(b);
            }
            p.line_idle();
            for &b in &poll {
                if let Some(Ok(f)) = p.push(b) {
                    assert_eq!(f.kind(), 0x11);
                    received += 1;
                }
            }
        }
        assert_eq!(received, 10_000);
    }

    #[test]
    fn line_idle_drops_partial_frame() {
        let mut p = Parser::new();
        for b in [0x9B, 0x07, 0x12, 0x07] {
            assert!(p.push(b).is_none());
        }
        assert_eq!(p.line_idle(), Some(FrameError::Truncated));
        let out: Vec<_> = [0x9B, 0x04, 0x11, 0x7C, 0xC3, 0x9D]
            .iter()
            .filter_map(|&b| p.push(b))
            .collect();
        assert_eq!(out.len(), 1);
        assert!(out[0].is_ok());
    }

    #[test]
    fn bad_length_does_not_panic() {
        for len in 0u8..=255 {
            let mut p = Parser::new();
            p.push(START);
            p.push(len);
            for _ in 0..40 {
                let _ = p.push(0x00);
            }
        }
    }
}
