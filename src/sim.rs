//! A simulated control box, for testing without a desk (feature `sim`).
//!
//! [`ControlBox`] models what the real box does on the bus: every 31 ms it
//! sends a display frame and a poll, and it acts on the buttons in the
//! replies. It has a motor with a start-up delay, a top speed and a coast
//! after release, four preset slots, M + preset storing, a display that
//! sleeps, fault codes, and the WAKE line.
//!
//! [`Bench`] connects a [`Desk`] to a [`ControlBox`] byte by byte, through
//! the real [`Parser`], optionally with line noise:
//!
//! ```
//! use flexispot::sim::{Bench, BoxConfig};
//! use flexispot::{Command, Config, Height};
//!
//! let mut bench = Bench::new(Config::default(), BoxConfig::default(), Height::from_mm(720));
//! bench.run_for(500);
//! // The display is asleep, so give the desk a starting point (the firmware
//! // uses the height saved before the last reboot).
//! bench.desk.assume_height(Height::from_mm(720));
//! bench.command(Command::MoveTo(Height::from_mm(900))).unwrap();
//! bench.run_for(10_000);
//! let result = bench.desk.status(bench.now()).last_move.unwrap();
//! assert!(result.completed && result.error_mm().abs() <= 5);
//! ```
//!
//! # Testing robustness
//!
//! The defaults match a FlexiSpot E7 as measured (speed ~35 mm/s, coast
//! ~6 mm up and ~7.5 mm down). To check that a solution does not depend on
//! those exact numbers, [`BoxConfig`] can make the box slower or faster,
//! less predictable (`coast_jitter_mm`, `speed_jitter`,
//! `start_delay_jitter_ms`), report heights less often (`display_every`)
//! or late (`display_lag_ms`), and poll at a different rate (`cycle_ms`).
//! [`Bench::set_noise`] corrupts bytes on the wire. All randomness comes
//! from `seed`, so a failing case can be replayed exactly:
//!
//! ```
//! use flexispot::sim::{Bench, BoxConfig};
//! use flexispot::{Command, Config, Height};
//!
//! for seed in 1..=5 {
//!     let rough = BoxConfig {
//!         coast_jitter_mm: 3.0,
//!         speed_jitter: 0.15,
//!         display_every: 3,
//!         display_lag_ms: 100,
//!         seed,
//!         ..BoxConfig::default()
//!     };
//!     let mut bench = Bench::new(Config::default(), rough, Height::from_mm(720));
//!     bench.desk.assume_height(Height::from_mm(720));
//!     bench.command(Command::MoveTo(Height::from_mm(900))).unwrap();
//!     bench.run_for(15_000);
//!     let r = bench.desk.status(bench.now()).last_move.unwrap();
//!     assert!(r.completed, "seed {seed}: {r:?}");
//! }
//! ```
//!
//! The model is still simple: constant acceleration, no load dependence, no
//! soft-start curve. Treat its millimetres as plausible, not exact.

use crate::buttons::{Buttons, TYPE_BUTTONS};
use crate::desk::{Command, Config, Desk, Rejected, TYPE_POLL};
use crate::display::TYPE_DISPLAY;
use crate::frame::{Frame, Parser};
use crate::{Height, Millis};

/// Time between two bus cycles of the real box (the default `cycle_ms`).
pub const CYCLE_MS: u32 = 31;

/// Longest supported `display_lag_ms`.
pub const MAX_DISPLAY_LAG_MS: u32 = 500;
const HISTORY: usize = MAX_DISPLAY_LAG_MS as usize + 1;

/// The frame type the box sends before each display frame (meaning unknown).
const TYPE_UNKNOWN_15: u8 = 0x15;

/// How the simulated box behaves.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BoxConfig {
    /// Lowest position.
    pub min: Height,
    /// Highest position.
    pub max: Height,
    /// Top speed moving up, mm/s.
    pub speed_up_mm_s: f32,
    /// Top speed moving down, mm/s.
    pub speed_down_mm_s: f32,
    /// Distance from top speed to standstill once the button is let go,
    /// moving up.
    pub coast_up_mm: f32,
    /// The same, moving down.
    pub coast_down_mm: f32,
    /// Delay from a button press until the motor starts.
    pub start_delay_ms: u32,
    /// Each movement's coast differs by up to ± this much.
    pub coast_jitter_mm: f32,
    /// Each movement's top speed differs by up to ± this fraction (0.1 = 10 %).
    pub speed_jitter: f32,
    /// Each movement's start delay is longer by up to this much.
    pub start_delay_jitter_ms: u32,
    /// Time between bus cycles. The real box: [`CYCLE_MS`].
    pub cycle_ms: u32,
    /// Send a display frame only every n-th cycle (1 = every cycle).
    pub display_every: u8,
    /// The display shows where the desk was this long ago (at most
    /// [`MAX_DISPLAY_LAG_MS`]).
    pub display_lag_ms: u32,
    /// Seed for all randomness (jitter). Same seed, same run.
    pub seed: u32,
    /// The display goes blank after this long without buttons or motion.
    pub display_timeout_ms: u32,
    /// Keep polling while the display is blank (the E7 does). If `false`,
    /// polls stop once asleep until WAKE is pulled low.
    pub polls_when_asleep: bool,
    /// After M, a preset button within this time stores the height.
    pub memory_window_ms: u32,
    /// Polls without a valid reply before held buttons count as released.
    pub missed_reply_tolerance: u8,
    /// Preset slots 1–4.
    pub presets: [Option<Height>; 4],
}

impl Default for BoxConfig {
    fn default() -> Self {
        BoxConfig {
            min: Height::from_mm(620),
            max: Height::from_mm(1270),
            speed_up_mm_s: 35.0,
            speed_down_mm_s: 38.0,
            coast_up_mm: 6.0,
            coast_down_mm: 7.5,
            start_delay_ms: 300,
            coast_jitter_mm: 0.0,
            speed_jitter: 0.0,
            start_delay_jitter_ms: 0,
            cycle_ms: CYCLE_MS,
            display_every: 1,
            display_lag_ms: 0,
            seed: 1,
            display_timeout_ms: 10_000,
            polls_when_asleep: true,
            memory_window_ms: 5_000,
            missed_reply_tolerance: 2,
            presets: [Some(Height::from_mm(720)), Some(Height::from_mm(1050)), None, None],
        }
    }
}

/// The frames the box sends in one bus cycle.
#[derive(Debug, Clone, Copy)]
pub struct Cycle {
    /// Type `0x15`, `0x12` (display) and `0x11` (poll), in order. All `None`
    /// while the box is asleep and not polling.
    pub frames: [Option<Frame>; 3],
}

/// A simulated control box. See the [module docs](self).
#[derive(Debug, Clone)]
pub struct ControlBox {
    cfg: BoxConfig,
    now: Millis,
    pos_mm: f32,
    vel_mm_s: f32,
    /// Buttons from the last valid reply.
    buttons: Buttons,
    missed: u8,
    /// Buttons whose press was used up (e.g. to stop a preset move): they do
    /// nothing until released.
    consumed: Buttons,
    drive_since: Option<Millis>,
    preset_target: Option<Height>,
    memory_until: Option<Millis>,
    fault: Option<[u8; 3]>,
    last_activity: Option<Millis>,
    polling: bool,
    wake_low_since: Option<Millis>,
    polls: u32,
    cycles: u32,
    rng: u32,
    /// This movement's coast, speed factor and start delay (jittered).
    coast_now: f32,
    speed_factor: f32,
    start_delay_now: u32,
    /// Position over the last [`HISTORY`] ms, for the display lag.
    history: [f32; HISTORY],
}

impl ControlBox {
    /// A box at rest at `height`, display asleep.
    pub fn new(cfg: BoxConfig, height: Height) -> Self {
        ControlBox {
            cfg,
            now: 0,
            pos_mm: height.mm() as f32,
            vel_mm_s: 0.0,
            buttons: Buttons::NONE,
            missed: 0,
            consumed: Buttons::NONE,
            drive_since: None,
            preset_target: None,
            memory_until: None,
            fault: None,
            last_activity: None,
            polling: true,
            wake_low_since: None,
            polls: 0,
            cycles: 0,
            rng: scramble(cfg.seed),
            coast_now: cfg.coast_up_mm,
            speed_factor: 1.0,
            start_delay_now: cfg.start_delay_ms,
            history: [height.mm() as f32; HISTORY],
        }
    }

    /// The box's configuration.
    pub fn config(&self) -> &BoxConfig {
        &self.cfg
    }

    /// The box's clock.
    pub fn now(&self) -> Millis {
        self.now
    }

    /// The true height, rounded to a millimetre.
    pub fn height(&self) -> Height {
        Height::from_mm(round(self.pos_mm) as u16)
    }

    /// The motor is turning.
    pub fn is_moving(&self) -> bool {
        self.vel_mm_s != 0.0
    }

    /// The current preset slots.
    pub fn presets(&self) -> [Option<Height>; 4] {
        self.cfg.presets
    }

    /// Polls sent so far.
    pub fn polls(&self) -> u32 {
        self.polls
    }

    /// The box is sending polls (not in deep sleep).
    pub fn is_polling(&self) -> bool {
        self.polling
    }

    /// The display is on.
    pub fn is_awake(&self) -> bool {
        self.last_activity
            .is_some_and(|t| self.now.saturating_sub(t) < self.cfg.display_timeout_ms as u64)
    }

    /// Show a fault code such as `*b"A5r"` and stop the motor at once.
    /// `A5r` clears itself once DOWN is held to the lowest position; other
    /// codes stay until [`ControlBox::clear_fault`].
    pub fn inject_fault(&mut self, code: [u8; 3]) {
        self.fault = Some(code);
        self.vel_mm_s = 0.0;
        self.preset_target = None;
        self.drive_since = None;
        self.touch();
    }

    /// Clear a fault.
    pub fn clear_fault(&mut self) {
        self.fault = None;
    }

    /// Drive the WAKE line. Low for 50 ms or more wakes a sleeping box.
    pub fn set_wake(&mut self, high: bool) {
        if high {
            if let Some(since) = self.wake_low_since.take() {
                if self.now.saturating_sub(since) >= 50 {
                    self.polling = true;
                    self.touch();
                }
            }
        } else if self.wake_low_since.is_none() {
            self.wake_low_since = Some(self.now);
        }
    }

    /// The frames of one bus cycle, sent at [`ControlBox::now`].
    pub fn cycle(&mut self) -> Cycle {
        if !self.cfg.polls_when_asleep && !self.is_awake() && !self.is_moving() {
            self.polling = false;
        }
        if !self.polling {
            return Cycle { frames: [None; 3] };
        }
        self.polls += 1;
        self.cycles += 1;
        let show = self.cycles % self.cfg.display_every.max(1) as u32 == 0;
        Cycle {
            frames: [
                Frame::encode(TYPE_UNKNOWN_15, &[]),
                if show {
                    Frame::encode(TYPE_DISPLAY, &self.display())
                } else {
                    None
                },
                Frame::encode(TYPE_POLL, &[]),
            ],
        }
    }

    /// The keypad's reply to the last poll: a valid frame, or `None` if
    /// nothing (valid) came back.
    pub fn on_reply(&mut self, reply: Option<&Frame>) {
        let buttons = reply
            .filter(|f| f.kind() == TYPE_BUTTONS)
            .and_then(|f| Buttons::from_payload(f.payload()));
        let buttons = match buttons {
            Some(b) => {
                self.missed = 0;
                b
            }
            None => {
                self.missed = self.missed.saturating_add(1);
                if self.missed > self.cfg.missed_reply_tolerance {
                    Buttons::NONE
                } else {
                    self.buttons
                }
            }
        };
        let pressed = Buttons::from_bits(buttons.bits() & !self.buttons.bits());
        self.buttons = buttons;
        self.consumed = Buttons::from_bits(self.consumed.bits() & buttons.bits());
        if buttons.is_none() {
            return;
        }
        self.touch();
        if self.fault.is_some() || pressed.is_none() {
            return;
        }
        // Any press stops a preset move, and is used up doing so.
        if self.preset_target.take().is_some() {
            self.consumed = pressed;
            return;
        }
        if pressed.contains(Buttons::MEMORY) {
            self.memory_until = Some(self.now + self.cfg.memory_window_ms as u64);
            return;
        }
        for slot in 1..=4u8 {
            let Some(b) = Buttons::preset(slot) else { continue };
            if !pressed.contains(b) {
                continue;
            }
            let i = slot as usize - 1;
            if self.memory_until.take().is_some_and(|until| self.now <= until) {
                self.cfg.presets[i] = Some(self.height());
            } else if let Some(target) = self.cfg.presets[i] {
                self.preset_target = Some(target);
            }
            return;
        }
    }

    /// Let `ms` milliseconds pass.
    pub fn advance(&mut self, ms: u32) {
        for _ in 0..ms {
            self.now += 1;
            self.physics_step();
        }
    }

    fn touch(&mut self) {
        self.last_activity = Some(self.now);
    }

    /// Uniform in [-1, 1].
    fn random(&mut self) -> f32 {
        self.rng ^= self.rng << 13;
        self.rng ^= self.rng >> 17;
        self.rng ^= self.rng << 5;
        (self.rng >> 8) as f32 / (1u32 << 23) as f32 - 1.0
    }

    /// Draw this movement's coast, speed and start delay.
    fn new_movement(&mut self, dir: f32) {
        let base = if dir > 0.0 {
            self.cfg.coast_up_mm
        } else {
            self.cfg.coast_down_mm
        };
        self.coast_now = (base + self.random() * self.cfg.coast_jitter_mm).max(0.1);
        self.speed_factor = (1.0 + self.random() * self.cfg.speed_jitter).max(0.1);
        let extra = (self.random() + 1.0) / 2.0 * self.cfg.start_delay_jitter_ms as f32;
        self.start_delay_now = self.cfg.start_delay_ms + extra as u32;
    }

    /// The direction the motor should go: +1, -1 or 0, and for a preset move
    /// whether to start braking now.
    fn wanted(&mut self) -> (f32, bool) {
        let held = Buttons::from_bits(self.buttons.bits() & !self.consumed.bits());
        let up = held.contains(Buttons::UP);
        let down = held.contains(Buttons::DOWN);
        if self.fault.is_some() {
            // Only holding DOWN does anything: it is how ASR is reset.
            return (if down && !up { -1.0 } else { 0.0 }, false);
        }
        if let Some(target) = self.preset_target {
            let remaining = target.mm() as f32 - self.pos_mm;
            let dir = if remaining > 0.0 { 1.0 } else { -1.0 };
            // Brake so that the coast ends at the target.
            let speed = self.speed(dir);
            let stop = self.coast_now * (self.vel_mm_s / speed) * (self.vel_mm_s / speed);
            return (dir, abs(remaining) <= stop.max(0.5));
        }
        match (up, down) {
            (true, false) => (1.0, false),
            (false, true) => (-1.0, false),
            _ => (0.0, false),
        }
    }

    fn speed(&self, dir: f32) -> f32 {
        self.speed_factor
            * if dir > 0.0 {
                self.cfg.speed_up_mm_s
            } else {
                self.cfg.speed_down_mm_s
            }
    }

    fn physics_step(&mut self) {
        let (dir, braking) = self.wanted();
        let dt = 0.001;
        let target_vel = if dir == 0.0 || braking {
            self.drive_since = None;
            0.0
        } else {
            if self.drive_since.is_none() && self.vel_mm_s == 0.0 {
                self.new_movement(dir);
            }
            let since = *self.drive_since.get_or_insert(self.now);
            let started = self.vel_mm_s != 0.0 || self.now - since >= self.start_delay_now as u64;
            if started {
                dir * self.speed(dir)
            } else {
                0.0
            }
        };
        // Constant acceleration chosen so that braking from top speed takes
        // this movement's coast.
        let top = self.speed(if self.vel_mm_s != 0.0 {
            self.vel_mm_s
        } else {
            dir.max(-1.0)
        });
        let accel = top * top / (2.0 * self.coast_now);
        let dv = accel * dt;
        if abs(target_vel - self.vel_mm_s) <= dv {
            self.vel_mm_s = target_vel;
        } else if target_vel > self.vel_mm_s {
            self.vel_mm_s += dv;
        } else {
            self.vel_mm_s -= dv;
        }
        self.pos_mm += self.vel_mm_s * dt;

        let (min, max) = (self.cfg.min.mm() as f32, self.cfg.max.mm() as f32);
        if self.pos_mm <= min {
            self.pos_mm = min;
            self.vel_mm_s = self.vel_mm_s.max(0.0);
            if self.fault == Some(*b"A5r") {
                self.fault = None;
            }
        }
        if self.pos_mm >= max {
            self.pos_mm = max;
            self.vel_mm_s = self.vel_mm_s.min(0.0);
        }
        if self.vel_mm_s != 0.0 {
            self.touch();
        }
        if braking && self.vel_mm_s == 0.0 {
            self.preset_target = None;
        }
        self.history[(self.now % HISTORY as u64) as usize] = self.pos_mm;
    }

    /// Where the display thinks the desk is.
    fn shown_mm(&self) -> f32 {
        let lag = self.cfg.display_lag_ms.min(MAX_DISPLAY_LAG_MS) as u64;
        if lag == 0 {
            return self.pos_mm;
        }
        self.history[(self.now.saturating_sub(lag) % HISTORY as u64) as usize]
    }

    fn display(&self) -> [u8; 3] {
        if let Some(code) = self.fault {
            return code.map(segments_for_char);
        }
        if self.memory_until.is_some_and(|until| self.now <= until) {
            return b"S -".map(segments_for_char);
        }
        if !self.is_awake() {
            return [0; 3];
        }
        let mm = round(self.shown_mm()) as u16;
        if mm < 1000 {
            [
                DIGITS[(mm / 100 % 10) as usize],
                DIGITS[(mm / 10 % 10) as usize] | 0x80,
                DIGITS[(mm % 10) as usize],
            ]
        } else {
            let cm = (mm + 5) / 10;
            [
                DIGITS[(cm / 100 % 10) as usize],
                DIGITS[(cm / 10 % 10) as usize],
                DIGITS[(cm % 10) as usize],
            ]
        }
    }
}

const DIGITS: [u8; 10] = [0x3F, 0x06, 0x5B, 0x4F, 0x66, 0x6D, 0x7D, 0x07, 0x7F, 0x6F];

fn segments_for_char(c: u8) -> u8 {
    match c {
        b'0'..=b'9' => DIGITS[(c - b'0') as usize],
        b'S' => DIGITS[5],
        b'O' => DIGITS[0],
        b'A' => 0x77,
        b'E' => 0x79,
        b'H' => 0x76,
        b'r' => 0x50,
        b't' => 0x78,
        b'o' => 0x5C,
        b'-' => 0x40,
        _ => 0x00,
    }
}

/// Spread a small seed over all bits: xorshift started from 1, 2, 3, ...
/// gives nearly the same first numbers for every seed.
fn scramble(seed: u32) -> u32 {
    let mut x = seed.wrapping_add(0x9E37_79B9);
    x = (x ^ (x >> 16)).wrapping_mul(0x85EB_CA6B);
    x = (x ^ (x >> 13)).wrapping_mul(0xC2B2_AE35);
    x ^= x >> 16;
    x.max(1)
}

/// `f32::abs` is only in `core` since Rust 1.85.
fn abs(x: f32) -> f32 {
    if x < 0.0 {
        -x
    } else {
        x
    }
}

fn round(x: f32) -> i32 {
    if x >= 0.0 {
        (x + 0.5) as i32
    } else {
        (x - 0.5) as i32
    }
}

/// A [`Desk`] wired to a [`ControlBox`]. See the [module docs](self).
#[derive(Debug, Clone)]
pub struct Bench {
    /// The keypad emulator under test.
    pub desk: Desk,
    /// The simulated control box.
    pub ctrl: ControlBox,
    desk_rx: Parser,
    box_rx: Parser,
    noise_permille: u16,
    rng: u32,
}

impl Bench {
    /// A desk with `cfg`, connected to a box with `box_cfg` resting at `height`.
    pub fn new(cfg: Config, box_cfg: BoxConfig, height: Height) -> Self {
        Bench {
            desk: Desk::new(cfg),
            ctrl: ControlBox::new(box_cfg, height),
            desk_rx: Parser::new(),
            box_rx: Parser::new(),
            noise_permille: 0,
            rng: 0x2545_F491,
        }
    }

    /// The current simulated time.
    pub fn now(&self) -> Millis {
        self.ctrl.now()
    }

    /// Corrupt this many bytes per thousand on the wire (both directions).
    pub fn set_noise(&mut self, permille: u16) {
        self.noise_permille = permille;
    }

    /// Give the desk a command now.
    pub fn command(&mut self, cmd: Command) -> Result<(), Rejected> {
        self.desk.command(cmd, self.now())
    }

    /// One bus cycle: the box's frames to the desk, the reply back, then
    /// `cycle_ms` of time with a desk tick every 10 ms.
    pub fn step(&mut self) {
        let now = self.now();
        let cycle = self.ctrl.cycle();
        let mut reply = None;
        let mut polled = false;
        for frame in cycle.frames.into_iter().flatten() {
            polled |= frame.kind() == TYPE_POLL;
            for &b in frame.as_bytes() {
                let b = self.wire(b);
                match self.desk_rx.push(b) {
                    Some(Ok(f)) => {
                        if let Some(r) = self.desk.handle_frame(&f, now) {
                            reply = Some(r);
                        }
                    }
                    Some(Err(e)) => self.desk.handle_frame_error(e),
                    None => {}
                }
            }
            // The gap between frames.
            if let Some(e) = self.desk_rx.line_idle() {
                self.desk.handle_frame_error(e);
            }
        }
        if polled {
            let mut received = None;
            if let Some(r) = reply {
                for &b in r.as_bytes() {
                    let b = self.wire(b);
                    if let Some(Ok(f)) = self.box_rx.push(b) {
                        received = Some(f);
                    }
                }
                self.box_rx.line_idle();
            }
            self.ctrl.on_reply(received.as_ref());
        }
        let mut left = self.ctrl.config().cycle_ms.max(1);
        while left > 0 {
            let dt = left.min(10);
            self.ctrl.advance(dt);
            left -= dt;
            let wake = self.desk.tick(self.now());
            self.ctrl.set_wake(wake);
        }
    }

    /// Run whole bus cycles for at least `ms` milliseconds.
    pub fn run_for(&mut self, ms: u64) {
        let end = self.now() + ms;
        while self.now() < end {
            self.step();
        }
    }

    /// Run until `done` returns true (checked after each cycle) or `max_ms`
    /// passed. Returns whether `done` became true.
    pub fn run_until(&mut self, max_ms: u64, mut done: impl FnMut(&Bench) -> bool) -> bool {
        let end = self.now() + max_ms;
        while self.now() < end {
            self.step();
            if done(self) {
                return true;
            }
        }
        false
    }

    /// Keep refreshing a hold for `ms`, as a held button would.
    pub fn hold_for(&mut self, dir: crate::Direction, ms: u64) {
        let end = self.now() + ms;
        while self.now() < end {
            let _ = self.command(Command::Hold(dir));
            self.step();
        }
    }

    fn wire(&mut self, b: u8) -> u8 {
        if self.noise_permille == 0 {
            return b;
        }
        self.rng ^= self.rng << 13;
        self.rng ^= self.rng >> 17;
        self.rng ^= self.rng << 5;
        if self.rng % 1000 < self.noise_permille as u32 {
            b ^ (1 << ((self.rng >> 16) % 8))
        } else {
            b
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Direction, MoveResult, State};

    fn bench_at(mm: u16) -> Bench {
        Bench::new(Config::default(), BoxConfig::default(), Height::from_mm(mm))
    }

    fn idle(b: &Bench) -> bool {
        b.desk.state() == State::Idle && !b.ctrl.is_moving()
    }

    #[test]
    fn display_wakes_on_buttons_and_desk_learns_height() {
        let mut b = bench_at(800);
        b.run_for(500);
        assert_eq!(b.desk.status(b.now()).height, None, "display asleep at start");
        b.hold_for(Direction::Up, 100);
        b.command(Command::Release).unwrap();
        b.run_for(200);
        assert_eq!(b.desk.status(b.now()).height, Some(Height::from_mm(800)));
        assert!(!b.ctrl.is_moving(), "a 100 ms press is shorter than the start delay");
    }

    #[test]
    fn hold_moves_then_coasts() {
        let mut b = bench_at(800);
        b.run_for(200); // polls arriving, so no wake sequence first
        b.hold_for(Direction::Up, 3_000);
        b.command(Command::Release).unwrap();
        let released = b.ctrl.height();
        assert!(released.mm() > 850, "moved to {released:?}");
        b.run_until(3_000, idle);
        let coast = b.ctrl.height().diff(released);
        assert!((5..=15).contains(&coast), "coast {coast} mm");
    }

    #[test]
    fn preset_recall_end_to_end() {
        let mut b = bench_at(800);
        b.command(Command::Preset(2)).unwrap();
        assert!(b.run_until(30_000, |b| b.ctrl.height().mm() > 1000 && idle(b)));
        assert!(b.ctrl.height().diff(Height::from_mm(1050)).abs() <= 2);
        assert_eq!(b.desk.status(b.now()).height.unwrap().mm(), 1050);
    }

    #[test]
    fn store_then_recall() {
        let mut b = bench_at(800);
        b.hold_for(Direction::Up, 1_500);
        b.command(Command::Release).unwrap();
        b.run_until(3_000, idle);
        let stored = b.ctrl.height();
        b.command(Command::StorePreset(3)).unwrap();
        b.run_until(3_000, idle);
        assert_eq!(b.ctrl.presets()[2], Some(stored));

        b.command(Command::Preset(1)).unwrap();
        assert!(b.run_until(30_000, |b| b.ctrl.height().mm() < 730 && idle(b)));
        b.command(Command::Preset(3)).unwrap();
        assert!(b.run_until(30_000, |b| b.ctrl.height().diff(stored).abs() <= 2 && idle(b)));
    }

    #[test]
    fn stop_during_preset_stops_close_to_where_it_was() {
        let mut b = bench_at(720);
        b.command(Command::Preset(2)).unwrap();
        b.run_for(2_000);
        let at_stop = b.ctrl.height();
        b.command(Command::Stop).unwrap();
        b.run_until(3_000, idle);
        let overrun = b.ctrl.height().diff(at_stop);
        assert!((0..=15).contains(&overrun), "overran {overrun} mm");
        assert!(b.ctrl.height().mm() < 1000);
    }

    #[test]
    fn move_to_lands_within_a_few_mm() {
        for (from, to) in [(720, 950), (950, 700), (650, 990)] {
            let mut b = bench_at(from);
            b.desk.assume_height(Height::from_mm(from));
            b.command(Command::MoveTo(Height::from_mm(to))).unwrap();
            b.run_until(30_000, |b| b.desk.status(b.now()).last_move.is_some() && idle(b));
            let r = b.desk.status(b.now()).last_move.unwrap();
            assert!(r.completed, "{from}->{to}: {r:?}");
            assert!(r.error_mm().abs() <= 4, "{from}->{to}: error {} mm", r.error_mm());
            assert!(r.coast_mm().is_some_and(|c| c > 0));
        }
    }

    #[test]
    fn move_to_from_a_wrong_estimate_replans() {
        // After a reboot the firmware assumes the last saved height, but
        // someone moved the desk with the original keypad in between.
        let mut b = bench_at(1000);
        b.run_for(200);
        b.desk.assume_height(Height::from_mm(800));
        assert!(b.desk.status(b.now()).height_estimated);
        b.command(Command::MoveTo(Height::from_mm(900))).unwrap();
        assert!(b.run_until(30_000, |b| b.desk.status(b.now()).last_move.is_some() && idle(b)));
        let r = b.desk.status(b.now()).last_move.unwrap();
        assert!(r.completed, "{r:?}");
        assert!(r.error_mm().abs() <= 4, "error {}", r.error_mm());
        assert_eq!(r.start, Height::from_mm(1000), "start is the real height");
        assert!(!b.desk.status(b.now()).height_estimated);
    }

    #[test]
    fn fault_aborts_and_holding_down_resets() {
        let mut b = bench_at(800);
        b.desk.assume_height(Height::from_mm(800));
        b.command(Command::MoveTo(Height::from_mm(1000))).unwrap();
        b.run_for(1_500);
        b.ctrl.inject_fault(*b"A5r");
        b.run_for(200);
        let s = b.desk.status(b.now());
        assert_eq!(s.fault.map(|f| f.code() == "A5r"), Some(true));
        assert!(!s.last_move.unwrap().completed);
        assert_eq!(b.command(Command::Preset(1)), Err(Rejected::Fault));
        // The reset procedure: hold DOWN until the bottom.
        b.hold_for(Direction::Down, 10_000);
        b.command(Command::Release).unwrap();
        b.run_for(500);
        assert_eq!(b.ctrl.height(), Height::from_mm(620));
        assert!(b.desk.status(b.now()).fault.is_none());
    }

    #[test]
    fn works_through_line_noise() {
        let mut b = bench_at(720);
        b.set_noise(3);
        b.desk.assume_height(Height::from_mm(720));
        b.command(Command::MoveTo(Height::from_mm(900))).unwrap();
        b.run_until(30_000, |b| b.desk.status(b.now()).last_move.is_some() && idle(b));
        let s = b.desk.status(b.now());
        assert!(s.last_move.unwrap().completed);
        assert!(s.last_move.unwrap().error_mm().abs() <= 6, "{:?}", s.last_move);
        assert!(s.stats.crc_errors + s.stats.framing_errors > 0, "noise had no effect");
    }

    #[test]
    fn wakes_a_box_that_stopped_polling() {
        let cfg = BoxConfig {
            polls_when_asleep: false,
            display_timeout_ms: 2_000,
            ..BoxConfig::default()
        };
        let mut b = Bench::new(Config::default(), cfg, Height::from_mm(800));
        b.run_for(500);
        assert!(!b.ctrl.is_polling());
        b.command(Command::Preset(1)).unwrap();
        assert_eq!(b.desk.state(), State::Waking);
        assert!(b.run_until(30_000, |b| b.ctrl.height().mm() < 730 && idle(b)));
    }

    // ── Configurable box: physics, timing, randomness ──────────────────────

    /// Hold for `ms`, release, and return how far the desk moved after the
    /// box saw the release.
    fn coast_after_hold(b: &mut Bench, dir: Direction, ms: u64) -> i32 {
        b.hold_for(dir, ms);
        b.command(Command::Release).unwrap();
        b.step(); // the box sees the release in this cycle's reply
        let released = b.ctrl.height();
        b.run_until(3_000, idle);
        b.ctrl.height().diff(released).abs()
    }

    #[test]
    fn coast_differs_up_and_down() {
        let mut b = bench_at(800);
        b.run_for(200);
        let up = coast_after_hold(&mut b, Direction::Up, 2_000);
        let down = coast_after_hold(&mut b, Direction::Down, 2_000);
        assert!((4..=8).contains(&up), "up coast {up}");
        assert!((6..=10).contains(&down), "down coast {down}");
        assert!(down > up);
    }

    fn rough(seed: u32) -> BoxConfig {
        BoxConfig {
            coast_jitter_mm: 3.0,
            speed_jitter: 0.15,
            start_delay_jitter_ms: 400,
            seed,
            ..BoxConfig::default()
        }
    }

    fn move_once(box_cfg: BoxConfig, from: u16, to: u16) -> MoveResult {
        let mut b = Bench::new(Config::default(), box_cfg, Height::from_mm(from));
        b.desk.assume_height(Height::from_mm(from));
        b.command(Command::MoveTo(Height::from_mm(to))).unwrap();
        b.run_until(40_000, |b| b.desk.status(b.now()).last_move.is_some() && idle(b));
        b.desk.status(b.now()).last_move.expect("move finished")
    }

    #[test]
    fn same_seed_same_run_different_seed_different_run() {
        let a = move_once(rough(7), 720, 950);
        assert_eq!(a, move_once(rough(7), 720, 950));
        let others: Vec<_> = (8..14).map(|s| move_once(rough(s), 720, 950).reached).collect();
        assert!(others.iter().any(|&r| r != a.reached), "jitter has no effect");
    }

    /// Every move must complete, for every combination of a rough motor,
    /// sparse and late height reports and line noise. The error grows with
    /// the jitter, but stays bounded.
    #[test]
    fn move_to_is_robust_to_a_rough_desk() {
        for seed in 1..=6u32 {
            // (display every n-th cycle, display lag, allowed error). Late reports
            // make the desk let go late: it overshoots by about the distance
            // travelled during the lag (35 mm/s × 150 ms ≈ 5 mm) plus the gap
            // between reports.
            for (display_every, display_lag_ms, max_error) in [(1, 0, 5), (2, 60, 8), (4, 150, 15)] {
                for (from, to) in [(720u16, 950u16), (950, 700)] {
                    let cfg = BoxConfig {
                        display_every,
                        display_lag_ms,
                        ..rough(seed)
                    };
                    let mut b = Bench::new(Config::default(), cfg, Height::from_mm(from));
                    b.set_noise(2);
                    b.desk.assume_height(Height::from_mm(from));
                    b.command(Command::MoveTo(Height::from_mm(to))).unwrap();
                    b.run_until(40_000, |b| b.desk.status(b.now()).last_move.is_some() && idle(b));
                    let r = b.desk.status(b.now()).last_move;
                    let case = format!("seed {seed}, every {display_every}, lag {display_lag_ms}, {from}->{to}");
                    let r = r.unwrap_or_else(|| panic!("{case}: did not finish"));
                    assert!(r.completed, "{case}: {r:?}");
                    assert!(r.error_mm().abs() <= max_error, "{case}: error {} mm", r.error_mm());
                    assert!(b.desk.status(b.now()).fault.is_none(), "{case}");
                }
            }
        }
    }

    #[test]
    fn move_to_stops_safely_when_height_reports_stop() {
        // A display frame only every ~1.5 s: longer than the telemetry timeout.
        let cfg = BoxConfig {
            display_every: 50,
            ..BoxConfig::default()
        };
        let mut b = Bench::new(Config::default(), cfg, Height::from_mm(720));
        b.desk.assume_height(Height::from_mm(720));
        b.command(Command::MoveTo(Height::from_mm(1000))).unwrap();
        b.run_until(20_000, |b| b.desk.status(b.now()).last_move.is_some() && idle(b));
        let r = b.desk.status(b.now()).last_move.unwrap();
        assert!(!r.completed, "should abort without telemetry: {r:?}");
        assert!(b.ctrl.height().mm() < 1000, "kept moving to {:?}", b.ctrl.height());
        assert!(!b.ctrl.is_moving());
    }

    #[test]
    fn works_with_a_different_poll_rate() {
        for cycle_ms in [20, 50] {
            let cfg = BoxConfig {
                cycle_ms,
                ..BoxConfig::default()
            };
            let r = move_once(cfg, 720, 900);
            assert!(r.completed && r.error_mm().abs() <= 6, "cycle {cycle_ms} ms: {r:?}");
        }
    }
}
