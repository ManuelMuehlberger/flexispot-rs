//! Feeds a real capture of the control box through `Desk`, presses preset 4
//! halfway through, and prints every reply and height change.
//!
//! ```sh
//! cargo run --example replay
//! ```

use flexispot::{Command, Config, Desk, Parser};

const CAPTURE: &str = include_str!("../tests/fixtures/capture_motor_tx.txt");

fn main() {
    let mut desk = Desk::new(Config::default());
    let mut parser = Parser::new();
    let mut last_height = None;
    let mut pressed = false;

    for line in CAPTURE.lines().filter(|l| !l.starts_with('#') && !l.trim().is_empty()) {
        let mut it = line.split_whitespace();
        let now = it.next().unwrap().parse::<u64>().unwrap() / 1000; // µs -> ms
        let byte = u8::from_str_radix(it.next().unwrap(), 16).unwrap();

        if !pressed && now >= 3_375 {
            pressed = true;
            println!(
                "{now:>5} ms  command Preset(4): {:?}",
                desk.command(Command::Preset(4), now)
            );
        }

        // In firmware: bytes come from the UART, and the reply goes straight back out.
        if let Some(Ok(frame)) = parser.push(byte) {
            if let Some(reply) = desk.handle_frame(&frame, now) {
                if reply.payload() != [0, 0] {
                    println!("{now:>5} ms  reply {:02X?}", reply.as_bytes());
                }
            }
        }
        desk.tick(now); // returns the WAKE pin level

        let status = desk.status(now);
        if status.height != last_height {
            last_height = status.height;
            if let Some(h) = status.height {
                println!("{now:>5} ms  height {h}");
            }
        }
    }
    println!("stats: {:?}", desk.status(u64::MAX / 2).stats);
}
