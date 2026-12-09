//! Replays the control box side of a logic-analyzer capture of the original
//! keypad (sit preset pressed at ~3.38 s) through the parser and `Desk`, and
//! checks that we would have answered exactly like the original keypad did.

use flexispot::{Buttons, Command, Config, Desk, Height, Parser, State};

const FIXTURE: &str = include_str!("fixtures/capture_motor_tx.txt");

/// Bytes of one frame are back to back (1.04 ms apart at 9600 baud).
const GAP_US: u64 = 3_000;

fn bytes() -> Vec<(u64, u8)> {
    FIXTURE
        .lines()
        .filter(|l| !l.starts_with('#') && !l.trim().is_empty())
        .map(|l| {
            let mut it = l.split_whitespace();
            let t: u64 = it.next().unwrap().parse().unwrap();
            let b = u8::from_str_radix(it.next().unwrap(), 16).unwrap();
            (t, b)
        })
        .collect()
}

struct Replay {
    desk: Desk,
    replies: Vec<(u64, [u8; 2])>,
    heights: Vec<Height>,
}

fn replay(mut on_time: impl FnMut(&mut Desk, u64)) -> Replay {
    let mut desk = Desk::new(Config::default());
    let mut parser = Parser::new();
    let mut replies = vec![];
    let mut heights = vec![];
    let mut last_t = 0;
    for (t_us, b) in bytes() {
        let now = t_us / 1000;
        if t_us - last_t > GAP_US {
            if let Some(e) = parser.line_idle() {
                desk.handle_frame_error(e);
            }
        }
        last_t = t_us;
        on_time(&mut desk, t_us);
        desk.tick(now);
        match parser.push(b) {
            Some(Ok(frame)) => {
                if let Some(reply) = desk.handle_frame(&frame, now) {
                    let p = reply.payload();
                    replies.push((t_us, [p[0], p[1]]));
                }
                if let Some(h) = desk.status(now).height {
                    if heights.last() != Some(&h) {
                        heights.push(h);
                    }
                }
            }
            Some(Err(e)) => desk.handle_frame_error(e),
            None => {}
        }
    }
    Replay { desk, replies, heights }
}

#[test]
fn parses_whole_capture_cleanly() {
    let r = replay(|_, _| {});
    let s = r.desk.status(7_300).stats;
    assert_eq!(s.polls, 245, "{s:?}");
    assert_eq!(s.replies, 245);
    assert_eq!(s.crc_errors, 0, "{s:?}");
    // The capture starts mid-frame; nothing else may be lost.
    assert!(s.framing_errors <= 1, "{s:?}");
    assert_eq!(s.display_frames, 160, "{s:?}");
}

#[test]
fn idle_keypad_answers_every_poll_with_no_buttons() {
    let r = replay(|_, _| {});
    assert!(r.replies.iter().all(|(_, p)| *p == [0, 0]));
}

#[test]
fn tracks_the_preset_move_seen_in_the_capture() {
    let r = replay(|_, _| {});
    let mm: Vec<u16> = r.heights.iter().map(|h| h.mm()).collect();
    assert_eq!(mm.first(), Some(&790));
    assert_eq!(mm.last(), Some(&800));
    assert!(mm.contains(&801), "overshoot to 80.1 then back: {mm:?}");
}

#[test]
fn preset_command_reproduces_original_keypad_replies() {
    // The original keypad started reporting P4 in the reply at 3.386 s.
    let mut sent = false;
    let r = replay(|desk, t_us| {
        if !sent && t_us >= 3_375_000 {
            sent = true;
            desk.command(Command::Preset(4), t_us / 1000).unwrap();
        }
    });
    let p4 = Buttons::PRESET4.payload();
    let taps: Vec<u64> = r.replies.iter().filter(|(_, p)| *p == p4).map(|(t, _)| *t).collect();
    assert_eq!(taps.len(), 3, "a tap is three consecutive replies");
    // Same poll slots as the original keypad (its replies began at 3.386/3.409/3.441 s;
    // we record the time of the poll's last byte, just before).
    assert!(taps[0] > 3_375_000 && taps[2] < 3_445_000, "{taps:?}");
    assert_eq!(r.desk.state(), State::Idle, "preset finished, desk at rest");
}
