//! The desk controller: a keypad emulator plus a little automation.
//!
//! [`Desk`] is a pure state machine. The caller feeds it:
//!
//! * every frame received from the control box ([`Desk::handle_frame`]) —
//!   for polls it returns the reply, which must be sent right away;
//! * user commands ([`Desk::command`]);
//! * a periodic [`Desk::tick`] (every 10–20 ms is plenty), which returns the
//!   level to drive on the WAKE line.
//!
//! Design rules, learned the hard way on the previous firmware:
//!
//! * We only ever transmit in reply to a poll. There are no timers, no
//!   heartbeats and no unsolicited packets.
//! * Movement the desk does on its own (presets) is started with a short tap,
//!   exactly like the original keypad, and then only watched.
//! * Every movement we drive has a lease or a timeout. If the caller stops
//!   refreshing a hold, or height reports stop, the desk is released.

use crate::buttons::Buttons;
use crate::display::{self, Reading, TYPE_DISPLAY};
use crate::fault::Fault;
use crate::frame::{Frame, FrameError};
use crate::{Height, Millis};

/// Frame type of the control box's poll ("keypad, which buttons are down?").
pub const TYPE_POLL: u8 = 0x11;

/// Give up waiting for the desk to come to rest after this long.
const SETTLE_GIVE_UP_MS: u64 = 5_000;

/// Milliseconds from `since` to `now`, never negative.
fn elapsed(now: Millis, since: Millis) -> u64 {
    now.saturating_sub(since)
}

/// Tunables. The defaults match a FlexiSpot E7 (CB38M2B control box).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// Lowest target accepted by [`Command::MoveTo`].
    pub min_height: Height,
    /// Highest target accepted by [`Command::MoveTo`].
    pub max_height: Height,
    /// How many consecutive poll replies a "tap" lasts. The original keypad
    /// reports a short preset press in 3 replies.
    pub tap_polls: u8,
    /// Poll replies with no button between `M` and the preset button when
    /// storing a preset.
    pub store_gap_polls: u8,
    /// A [`Command::Hold`] keeps the button down for this long unless it is
    /// repeated. Callers refresh it while their button is held.
    pub hold_lease_ms: u32,
    /// The bus counts as alive if a poll arrived within this time.
    pub link_timeout_ms: u32,
    /// Wake sequence: WAKE low for this long …
    pub wake_low_ms: u32,
    /// … then high for this long before commands are sent.
    pub wake_high_ms: u32,
    /// Never start the wake sequence more often than this. Without a link
    /// every held-button refresh would otherwise pulse WAKE low again.
    pub wake_cooldown_ms: u32,
    /// Also run the wake sequence before a command when the display is blank
    /// (desk asleep). Off by default: on the E7 a reply to a poll is enough.
    /// Some boxes (reportedly the E7 Pro) need it.
    pub wake_when_asleep: bool,
    /// [`Command::MoveTo`]: release the button this far before the target,
    /// because the desk keeps going after release. Measured on an E7: it
    /// coasts less going up (~6 mm) than down (~7.5 mm).
    pub lead_up_mm: u16,
    /// Like `lead_up_mm`, when moving down.
    pub lead_down_mm: u16,
    /// [`Command::MoveTo`] is a no-op if already this close.
    pub tolerance_mm: u16,
    /// Abort a [`Command::MoveTo`] after this long in total.
    pub move_timeout_ms: u32,
    /// Abort a [`Command::MoveTo`] if the height does not move toward the
    /// target for this long (also covers the start-up delay of the motors).
    pub stall_timeout_ms: u32,
    /// Abort a [`Command::MoveTo`] if no height report arrives for this long.
    pub telemetry_timeout_ms: u32,
    /// The desk counts as stopped once the height has not changed for this long.
    pub motion_idle_ms: u32,
    /// After a preset tap, give up watching if the desk has not moved by then.
    pub preset_start_timeout_ms: u32,
}

impl Default for Config {
    fn default() -> Self {
        Config {
            min_height: Height::from_mm(620),
            max_height: Height::from_mm(1270),
            tap_polls: 3,
            store_gap_polls: 10,
            // Long enough to ride out WiFi latency spikes of the web UI (a
            // gap in a hold makes the desk stutter); short enough to stop
            // promptly if a "release" is lost.
            hold_lease_ms: 1_000,
            link_timeout_ms: 300,
            wake_low_ms: 100,
            wake_high_ms: 1100,
            wake_cooldown_ms: 10_000,
            wake_when_asleep: false,
            lead_up_mm: 7,
            lead_down_mm: 8,
            tolerance_mm: 5,
            move_timeout_ms: 45_000,
            stall_timeout_ms: 2_000,
            telemetry_timeout_ms: 1_000,
            motion_idle_ms: 800,
            preset_start_timeout_ms: 3_000,
        }
    }
}

/// Direction of travel.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Direction {
    /// Up.
    Up,
    /// Down.
    Down,
}

impl Direction {
    fn button(self) -> Buttons {
        match self {
            Direction::Up => Buttons::UP,
            Direction::Down => Buttons::DOWN,
        }
    }
}

/// Something the user wants the desk to do. See [`Desk::command`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Command {
    /// Hold UP or DOWN. Must be repeated within `hold_lease_ms` to keep moving.
    Hold(Direction),
    /// Let go of UP/DOWN.
    Release,
    /// Stop whatever is happening, including a preset move the desk runs itself.
    Stop,
    /// Move to the height stored in the control box's preset slot 1–4.
    Preset(u8),
    /// Store the current height in the control box's preset slot 1–4 (M + preset).
    StorePreset(u8),
    /// Move to an arbitrary height by holding UP/DOWN.
    MoveTo(Height),
    /// Run the WAKE-line sequence.
    Wake,
}

/// Why [`Desk::command`] refused a command.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum Rejected {
    /// Preset slots are 1–4.
    InvalidSlot,
    /// The target is outside [`Config::min_height`]..=[`Config::max_height`].
    OutOfRange,
    /// The current height is unknown (display blank since boot) or stale.
    NoHeight,
    /// The desk shows a fault; only holding DOWN/UP is allowed.
    Fault,
    /// No polls from the control box, and a wake attempt was made recently.
    NoLink,
    /// Refused to pulse the WAKE line while the desk is moving: pulling it
    /// low can act as a brake and trigger an ASR fault.
    DeskMoving,
}

/// What the controller is doing, for display and the web UI.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum State {
    /// Not pressing anything. The desk may still be moving (see [`Status::moving`]).
    Idle,
    /// Running the WAKE-line sequence.
    Waking,
    /// Holding UP or DOWN.
    Holding(Direction),
    /// Tapping a preset button, then watching the desk move there.
    Preset(u8),
    /// Pressing M + preset.
    StoringPreset(u8),
    /// Holding UP or DOWN until the target height is reached.
    MovingTo(Height),
    /// Button released, waiting for the desk to come to rest.
    Settling,
}

/// Outcome of the last [`Command::MoveTo`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub struct MoveResult {
    /// The height asked for.
    pub target: Height,
    /// The height when the move started (after re-planning, if it started
    /// from an estimate; see [`Desk::assume_height`]).
    pub start: Height,
    /// The height when the button was let go. `None` if the move was aborted
    /// before that, or if no movement was needed.
    pub released: Option<Height>,
    /// The height the desk ended at.
    pub reached: Height,
    /// `false` if the move was aborted (timeout, stall, fault, stop).
    pub completed: bool,
}

impl MoveResult {
    /// `reached - target`: positive means it ended above the target.
    pub fn error_mm(&self) -> i32 {
        self.reached.diff(self.target)
    }

    /// How far the desk travelled after the button was let go.
    pub fn coast_mm(&self) -> Option<u32> {
        self.released.map(|r| self.reached.diff(r).unsigned_abs())
    }

    /// Distance travelled from start to end.
    pub fn distance_mm(&self) -> u32 {
        self.reached.diff(self.start).unsigned_abs()
    }
}

/// Bus counters since start. They wrap around instead of overflowing.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
#[non_exhaustive]
pub struct Stats {
    /// Valid frames received.
    pub frames: u32,
    /// Polls received.
    pub polls: u32,
    /// Replies returned. Equal to `polls`: every poll is answered.
    pub replies: u32,
    /// Display frames received.
    pub display_frames: u32,
    /// Valid frames of other types (e.g. `0x15`).
    pub other_frames: u32,
    /// Frames with a checksum mismatch.
    pub crc_errors: u32,
    /// Other receive errors (bad length, missing end byte, truncated).
    pub framing_errors: u32,
}

/// Snapshot for display and web UI.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub struct Status {
    /// What the controller is doing.
    pub state: State,
    /// The last height the display showed, if any since start, or the
    /// estimate given to [`Desk::assume_height`].
    pub height: Option<Height>,
    /// `height` is only an estimate: the display has not shown a height yet.
    pub height_estimated: bool,
    /// The desk reported a different height within `motion_idle_ms`.
    pub moving: bool,
    /// The fault the display shows, until a height is shown again.
    pub fault: Option<Fault>,
    /// Raw display content.
    pub display: Reading,
    /// Polls are arriving.
    pub link_up: bool,
    /// The level of the WAKE line.
    pub wake_pin: bool,
    /// Outcome of the last [`Command::MoveTo`].
    pub last_move: Option<MoveResult>,
    /// Bus counters.
    pub stats: Stats,
}

/// A short, fixed sequence of poll replies, e.g. "M ×3, none ×10, P1 ×3".
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Script {
    steps: [(Buttons, u8); 3],
    len: u8,
    step: u8,
    sent: u8,
}

impl Script {
    fn new(steps: &[(Buttons, u8)]) -> Script {
        let mut s = Script {
            steps: [(Buttons::NONE, 0); 3],
            len: steps.len() as u8,
            step: 0,
            sent: 0,
        };
        s.steps[..steps.len()].copy_from_slice(steps);
        s
    }

    /// Buttons for the next reply, or `None` when finished.
    fn next(&mut self) -> Option<Buttons> {
        while self.step < self.len {
            let (buttons, count) = self.steps[self.step as usize];
            if self.sent < count {
                self.sent += 1;
                return Some(buttons);
            }
            self.step += 1;
            self.sent = 0;
        }
        None
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum AfterScript {
    WatchPreset(u8),
    StoredPreset(u8),
    Settle,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Mode {
    Idle,
    Waking {
        low_until: Millis,
        high_until: Millis,
        pending: Option<Command>,
    },
    Holding {
        dir: Direction,
        lease_until: Millis,
    },
    Script {
        script: Script,
        after: AfterScript,
    },
    /// The control box runs a preset move by itself; we only watch.
    WatchPreset {
        slot: u8,
        since: Millis,
    },
    MoveTo {
        target: Height,
        dir: Direction,
        start: Height,
        since: Millis,
        progress_at: Millis,
        best: Height,
        /// Planned from an estimated height: re-plan on the first real one.
        estimated: bool,
    },
    Settling {
        since: Millis,
        /// The move to record once the desk is at rest.
        finish: Option<Track>,
    },
}

/// A [`Command::MoveTo`] in progress, for its [`MoveResult`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Track {
    target: Height,
    start: Height,
    released: Option<Height>,
}

/// The keypad emulator and desk state machine. See the [module docs](self).
///
/// Time comes from the caller as [`Millis`]. It may come from several threads
/// and need not be strictly ordered: a timestamp older than one already seen
/// is treated as the newest one seen.
#[derive(Debug, Clone)]
pub struct Desk {
    cfg: Config,
    /// Latest time passed in by the caller.
    now: Millis,
    mode: Mode,
    height: Option<Height>,
    height_estimated: bool,
    height_at: Millis,
    height_changed_at: Option<Millis>,
    motion: Option<Direction>,
    display: Reading,
    fault: Option<Fault>,
    last_poll_at: Option<Millis>,
    last_wake_at: Option<Millis>,
    last_move: Option<MoveResult>,
    stats: Stats,
}

impl Desk {
    /// A desk in the idle state that has not seen the bus yet.
    pub fn new(cfg: Config) -> Self {
        Desk {
            cfg,
            now: 0,
            mode: Mode::Idle,
            height: None,
            height_estimated: false,
            height_at: 0,
            height_changed_at: None,
            motion: None,
            display: Reading::Blank,
            fault: None,
            last_poll_at: None,
            last_wake_at: None,
            last_move: None,
            stats: Stats::default(),
        }
    }

    /// The configuration this desk was created with.
    pub fn config(&self) -> &Config {
        &self.cfg
    }

    /// Replace the configuration, e.g. after the user changed a setting.
    /// Takes effect immediately, also for a move in progress.
    pub fn set_config(&mut self, cfg: Config) {
        self.cfg = cfg;
    }

    /// Seed the height before the display has shown one, e.g. with the last
    /// height saved before a reboot. Ignored once a real height was seen.
    ///
    /// [`Status::height_estimated`] stays `true` until the display shows a
    /// height. A [`Command::MoveTo`] started from an estimate re-plans its
    /// direction on the first real height report.
    pub fn assume_height(&mut self, height: Height) {
        if self.height.is_none() || self.height_estimated {
            self.height = Some(height);
            self.height_estimated = true;
        }
    }

    /// Record `now` and return the latest time seen, so time never runs backwards.
    fn clock(&mut self, now: Millis) -> Millis {
        self.now = self.now.max(now);
        self.now
    }

    // ── Inputs ──────────────────────────────────────────────────────────────

    /// Handle one frame from the control box. If it returns a frame, send it
    /// immediately: it is the reply to a poll.
    pub fn handle_frame(&mut self, frame: &Frame, now: Millis) -> Option<Frame> {
        let now = self.clock(now);
        bump(&mut self.stats.frames);
        match frame.kind() {
            TYPE_POLL => {
                bump(&mut self.stats.polls);
                self.last_poll_at = Some(now);
                let buttons = self.reply_buttons(now);
                bump(&mut self.stats.replies);
                Some(buttons.frame())
            }
            TYPE_DISPLAY if frame.payload().len() >= 3 => {
                bump(&mut self.stats.display_frames);
                let p = frame.payload();
                self.on_display(display::decode([p[0], p[1], p[2]]), now);
                None
            }
            _ => {
                bump(&mut self.stats.other_frames);
                None
            }
        }
    }

    /// Count a receive error reported by the [`Parser`](crate::Parser), for [`Stats`].
    pub fn handle_frame_error(&mut self, err: FrameError) {
        match err {
            FrameError::BadCrc => bump(&mut self.stats.crc_errors),
            _ => bump(&mut self.stats.framing_errors),
        }
    }

    /// Ask for something to happen. Takes effect on the following polls.
    ///
    /// If no polls are arriving, the WAKE sequence runs first and the command
    /// is carried out after it (see [`Config::wake_cooldown_ms`]).
    pub fn command(&mut self, cmd: Command, now: Millis) -> Result<(), Rejected> {
        let now = self.clock(now);
        self.validate(cmd)?;
        match cmd {
            Command::Release => {
                match &mut self.mode {
                    Mode::Holding { .. } => self.set_mode(Mode::Idle),
                    Mode::Waking { pending, .. } if matches!(pending, Some(Command::Hold(_))) => {
                        *pending = None;
                    }
                    _ => {}
                }
                Ok(())
            }
            Command::Stop => {
                self.stop(now);
                Ok(())
            }
            Command::Wake => {
                if self.is_moving(now) {
                    return Err(Rejected::DeskMoving);
                }
                self.start_wake(None, now);
                Ok(())
            }
            _ => {
                if let Mode::Waking { pending, .. } = &mut self.mode {
                    *pending = Some(cmd);
                } else if self.needs_wake(now) {
                    if self.is_moving(now) {
                        return Err(Rejected::DeskMoving);
                    }
                    let cooling = self
                        .last_wake_at
                        .is_some_and(|t| elapsed(now, t) < self.cfg.wake_cooldown_ms as u64);
                    if !cooling {
                        self.start_wake(Some(cmd), now);
                    } else if self.link_up(now) {
                        // Only asleep, and we tried waking it recently: the
                        // poll replies are the best we can do.
                        self.apply(cmd, now);
                    } else {
                        return Err(Rejected::NoLink);
                    }
                } else {
                    self.apply(cmd, now);
                }
                Ok(())
            }
        }
    }

    /// Advance timers. Call every 10–20 ms. Returns the WAKE line level.
    pub fn tick(&mut self, now: Millis) -> bool {
        let now = self.clock(now);
        let cfg = self.cfg;
        match self.mode {
            Mode::Idle => {}
            Mode::Waking {
                high_until, pending, ..
            } => {
                if now >= high_until {
                    self.set_mode(Mode::Idle);
                    match pending {
                        Some(cmd) if self.link_up(now) => {
                            // Re-validate: the world may have changed while waking.
                            if self.validate(cmd).is_ok() {
                                self.apply(cmd, now);
                            }
                        }
                        Some(cmd) => log::warn!("desk: no polls after wake, dropping {cmd:?}"),
                        None => {}
                    }
                }
            }
            Mode::Holding { lease_until, .. } => {
                if now >= lease_until {
                    log::info!("desk: hold lease expired, releasing");
                    self.set_mode(Mode::Idle);
                }
            }
            Mode::Script { .. } => {
                if !self.link_up(now) {
                    log::warn!("desk: lost polls during button sequence");
                    self.set_mode(Mode::Idle);
                }
            }
            Mode::WatchPreset { slot, since } => {
                let moved = self.height_changed_at.is_some_and(|t| t > since);
                if !moved && elapsed(now, since) > cfg.preset_start_timeout_ms as u64 {
                    log::warn!("desk: preset {slot}: desk did not move");
                    self.set_mode(Mode::Idle);
                } else if moved && !self.is_moving(now) {
                    log::info!("desk: preset {slot} done at {:?}", self.height);
                    self.set_mode(Mode::Idle);
                }
            }
            Mode::MoveTo {
                target,
                start,
                since,
                progress_at,
                ..
            } => {
                let why = if !self.link_up(now) {
                    Some("lost polls")
                } else if elapsed(now, self.height_at) > cfg.telemetry_timeout_ms as u64 {
                    Some("no height reports")
                } else if elapsed(now, progress_at) > cfg.stall_timeout_ms as u64 {
                    Some("desk not moving toward target")
                } else if elapsed(now, since) > cfg.move_timeout_ms as u64 {
                    Some("timeout")
                } else {
                    None
                };
                if let Some(why) = why {
                    log::warn!("desk: move to {target:?} aborted: {why}");
                    self.finish_move(
                        Track {
                            target,
                            start,
                            released: None,
                        },
                        false,
                    );
                    self.set_mode(Mode::Settling {
                        since: now,
                        finish: None,
                    });
                }
            }
            Mode::Settling { since, finish } => {
                let rest = !self.is_moving(now) && elapsed(now, since) >= cfg.motion_idle_ms as u64;
                // Never wait forever, e.g. if height reports stopped.
                let give_up = elapsed(now, since) > SETTLE_GIVE_UP_MS;
                if rest || give_up {
                    if let Some(track) = finish {
                        self.finish_move(track, true);
                    }
                    self.set_mode(Mode::Idle);
                }
            }
        }
        self.wake_pin(now)
    }

    // ── Outputs ─────────────────────────────────────────────────────────────

    /// A snapshot of everything worth showing.
    pub fn status(&self, now: Millis) -> Status {
        let now = now.max(self.now);
        Status {
            state: self.state(),
            height: self.height,
            height_estimated: self.height_estimated,
            moving: self.is_moving(now),
            fault: self.fault,
            display: self.display,
            link_up: self.link_up(now),
            wake_pin: self.wake_pin(now),
            last_move: self.last_move,
            stats: self.stats,
        }
    }

    /// What the controller is doing.
    pub fn state(&self) -> State {
        match self.mode {
            Mode::Idle => State::Idle,
            Mode::Waking { .. } => State::Waking,
            Mode::Holding { dir, .. } => State::Holding(dir),
            Mode::Script {
                after: AfterScript::WatchPreset(n),
                ..
            } => State::Preset(n),
            Mode::Script {
                after: AfterScript::StoredPreset(n),
                ..
            } => State::StoringPreset(n),
            Mode::Script {
                after: AfterScript::Settle,
                ..
            } => State::Settling,
            Mode::WatchPreset { slot, .. } => State::Preset(slot),
            Mode::MoveTo { target, .. } => State::MovingTo(target),
            Mode::Settling { .. } => State::Settling,
        }
    }

    /// The level to drive on the WAKE line (`true` = high, the idle level).
    pub fn wake_pin(&self, now: Millis) -> bool {
        let now = now.max(self.now);
        match self.mode {
            Mode::Waking { low_until, .. } => now >= low_until,
            _ => true,
        }
    }

    /// Polls are arriving from the control box.
    pub fn link_up(&self, now: Millis) -> bool {
        let now = now.max(self.now);
        self.last_poll_at
            .is_some_and(|t| elapsed(now, t) <= self.cfg.link_timeout_ms as u64)
    }

    // ── Internals ───────────────────────────────────────────────────────────

    fn is_moving(&self, now: Millis) -> bool {
        let now = now.max(self.now);
        self.height_changed_at
            .is_some_and(|t| elapsed(now, t) < self.cfg.motion_idle_ms as u64)
    }

    fn validate(&self, cmd: Command) -> Result<(), Rejected> {
        match cmd {
            Command::Preset(n) | Command::StorePreset(n) => {
                if Buttons::preset(n).is_none() {
                    return Err(Rejected::InvalidSlot);
                }
                if self.fault.is_some() {
                    return Err(Rejected::Fault);
                }
            }
            Command::MoveTo(target) => {
                if target < self.cfg.min_height || target > self.cfg.max_height {
                    return Err(Rejected::OutOfRange);
                }
                if self.fault.is_some() {
                    return Err(Rejected::Fault);
                }
                // A blank display while idle is normal; we only need a height
                // we have seen at some point, the reports resume once moving.
                if self.height.is_none() {
                    return Err(Rejected::NoHeight);
                }
            }
            Command::Hold(_) | Command::Release | Command::Stop | Command::Wake => {}
        }
        Ok(())
    }

    fn needs_wake(&self, now: Millis) -> bool {
        !self.link_up(now) || (self.cfg.wake_when_asleep && self.display == Reading::Blank)
    }

    fn start_wake(&mut self, pending: Option<Command>, now: Millis) {
        log::info!("desk: wake sequence (pending: {pending:?})");
        self.last_wake_at = Some(now);
        let low_until = now + self.cfg.wake_low_ms as u64;
        let high_until = low_until + self.cfg.wake_high_ms as u64;
        self.set_mode(Mode::Waking {
            low_until,
            high_until,
            pending,
        });
    }

    fn apply(&mut self, cmd: Command, now: Millis) {
        let cfg = self.cfg;
        match cmd {
            Command::Hold(dir) => {
                let lease_until = now + cfg.hold_lease_ms as u64;
                if let Mode::MoveTo { target, start, .. } = self.mode {
                    self.finish_move(
                        Track {
                            target,
                            start,
                            released: None,
                        },
                        false,
                    );
                }
                match &mut self.mode {
                    Mode::Holding { dir: d, lease_until: l } if *d == dir => *l = lease_until,
                    _ => self.set_mode(Mode::Holding { dir, lease_until }),
                }
            }
            Command::Preset(n) => {
                let b = Buttons::preset(n).unwrap_or(Buttons::NONE);
                let script = Script::new(&[(b, cfg.tap_polls)]);
                self.set_mode(Mode::Script {
                    script,
                    after: AfterScript::WatchPreset(n),
                });
            }
            Command::StorePreset(n) => {
                let b = Buttons::preset(n).unwrap_or(Buttons::NONE);
                let script = Script::new(&[
                    (Buttons::MEMORY, cfg.tap_polls),
                    (Buttons::NONE, cfg.store_gap_polls),
                    (b, cfg.tap_polls),
                ]);
                self.set_mode(Mode::Script {
                    script,
                    after: AfterScript::StoredPreset(n),
                });
            }
            Command::MoveTo(target) => {
                let Some(start) = self.height else { return };
                let delta = target.diff(start);
                if delta.unsigned_abs() <= cfg.tolerance_mm as u32 {
                    self.last_move = Some(MoveResult {
                        target,
                        start,
                        released: None,
                        reached: start,
                        completed: true,
                    });
                    self.set_mode(Mode::Idle);
                    return;
                }
                let dir = if delta > 0 { Direction::Up } else { Direction::Down };
                self.set_mode(Mode::MoveTo {
                    target,
                    dir,
                    start,
                    since: now,
                    // Pretend fresh height/progress: reports resume once the desk moves.
                    progress_at: now,
                    best: start,
                    estimated: self.height_estimated,
                });
                self.height_at = now;
            }
            Command::Release | Command::Stop | Command::Wake => {}
        }
    }

    fn stop(&mut self, now: Millis) {
        match self.mode {
            Mode::WatchPreset { .. }
            | Mode::Script {
                after: AfterScript::WatchPreset(_),
                ..
            } => {
                // The original keypad stops a preset move with any button press.
                // Tap the button of the direction the desk is already going, so
                // the worst case is a few millimetres more in the same direction.
                if let (true, Some(dir)) = (self.is_moving(now), self.motion) {
                    let script = Script::new(&[(dir.button(), 1)]);
                    self.set_mode(Mode::Script {
                        script,
                        after: AfterScript::Settle,
                    });
                } else {
                    self.set_mode(Mode::Idle);
                }
            }
            Mode::MoveTo { target, start, .. } => {
                self.finish_move(
                    Track {
                        target,
                        start,
                        released: None,
                    },
                    false,
                );
                self.set_mode(Mode::Settling {
                    since: now,
                    finish: None,
                });
            }
            Mode::Idle | Mode::Settling { .. } => {}
            _ => self.set_mode(Mode::Idle),
        }
    }

    /// The buttons to report in reply to a poll.
    fn reply_buttons(&mut self, now: Millis) -> Buttons {
        match &mut self.mode {
            Mode::Holding { dir, .. } => dir.button(),
            Mode::MoveTo { dir, .. } => dir.button(),
            Mode::Script { script, after } => {
                if let Some(b) = script.next() {
                    return b;
                }
                let after = *after;
                match after {
                    AfterScript::WatchPreset(slot) => self.set_mode(Mode::WatchPreset { slot, since: now }),
                    AfterScript::StoredPreset(slot) => {
                        log::info!("desk: stored preset {slot} at {:?}", self.height);
                        self.set_mode(Mode::Idle);
                    }
                    AfterScript::Settle => self.set_mode(Mode::Settling {
                        since: now,
                        finish: None,
                    }),
                }
                Buttons::NONE
            }
            Mode::Idle | Mode::Waking { .. } | Mode::WatchPreset { .. } | Mode::Settling { .. } => Buttons::NONE,
        }
    }

    fn on_display(&mut self, reading: Reading, now: Millis) {
        self.display = reading;
        match reading {
            Reading::Height(h) => {
                if let Some(f) = self.fault.take() {
                    log::info!("desk: fault {f:?} cleared");
                }
                // The jump from an estimate to the first real height is not motion.
                let prev = if self.height_estimated { None } else { self.height };
                self.height_estimated = false;
                if let Some(prev) = prev {
                    if prev != h {
                        self.motion = Some(if h > prev { Direction::Up } else { Direction::Down });
                        self.height_changed_at = Some(now);
                    }
                }
                self.height = Some(h);
                self.height_at = now;
                self.on_height(h, now);
            }
            Reading::Text(text) => {
                if let Some(fault) = Fault::from_text(text) {
                    if self.fault != Some(fault) {
                        log::warn!("desk: fault {fault}");
                    }
                    self.fault = Some(fault);
                    // Abort automation. A hold stays: holding DOWN is how ASR is reset.
                    match self.mode {
                        Mode::MoveTo { target, start, .. } => {
                            self.finish_move(
                                Track {
                                    target,
                                    start,
                                    released: None,
                                },
                                false,
                            );
                            self.set_mode(Mode::Idle);
                        }
                        Mode::Script { .. } | Mode::WatchPreset { .. } => self.set_mode(Mode::Idle),
                        _ => {}
                    }
                }
            }
            Reading::Blank => {}
        }
    }

    fn on_height(&mut self, h: Height, now: Millis) {
        let cfg = self.cfg;
        let Mode::MoveTo {
            target,
            dir,
            start,
            progress_at,
            best,
            estimated,
            ..
        } = &mut self.mode
        else {
            return;
        };
        if *estimated {
            // Planned from a guess; now we know where the desk really is.
            *estimated = false;
            *start = h;
            *best = h;
            *progress_at = now;
            let delta = target.diff(h);
            if delta.unsigned_abs() <= cfg.tolerance_mm as u32 {
                let track = Track {
                    target: *target,
                    start: h,
                    released: Some(h),
                };
                self.set_mode(Mode::Settling {
                    since: now,
                    finish: Some(track),
                });
                return;
            }
            *dir = if delta > 0 { Direction::Up } else { Direction::Down };
        }
        let (remaining, gained, wrong_way) = match dir {
            Direction::Up => (target.diff(h), h > *best, start.diff(h) > 10),
            Direction::Down => (h.diff(*target), h < *best, h.diff(*start) > 10),
        };
        if gained {
            *best = h;
            *progress_at = now;
        }
        let (target, start) = (*target, *start);
        let lead = match dir {
            Direction::Up => cfg.lead_up_mm,
            Direction::Down => cfg.lead_down_mm,
        } as i32;
        if wrong_way {
            log::warn!("desk: move to {target:?} aborted: moving the wrong way");
            self.finish_move(
                Track {
                    target,
                    start,
                    released: None,
                },
                false,
            );
            self.set_mode(Mode::Settling {
                since: now,
                finish: None,
            });
        } else if remaining <= lead {
            let track = Track {
                target,
                start,
                released: Some(h),
            };
            self.set_mode(Mode::Settling {
                since: now,
                finish: Some(track),
            });
        }
    }

    fn finish_move(&mut self, track: Track, completed: bool) {
        let Track {
            target,
            start,
            released,
        } = track;
        let reached = self.height.unwrap_or(target);
        let result = MoveResult {
            target,
            start,
            released,
            reached,
            completed,
        };
        if completed {
            log::info!(
                "desk: move to {target:?} done at {reached:?} (error {} mm)",
                result.error_mm()
            );
        }
        self.last_move = Some(result);
    }

    fn set_mode(&mut self, mode: Mode) {
        if core::mem::discriminant(&self.mode) != core::mem::discriminant(&mode) {
            log::debug!("desk: {:?} -> {:?}", self.mode_name(), mode_name(&mode));
        }
        self.mode = mode;
    }

    fn mode_name(&self) -> &'static str {
        mode_name(&self.mode)
    }
}

fn bump(counter: &mut u32) {
    *counter = counter.wrapping_add(1);
}

fn mode_name(m: &Mode) -> &'static str {
    match m {
        Mode::Idle => "Idle",
        Mode::Waking { .. } => "Waking",
        Mode::Holding { .. } => "Holding",
        Mode::Script { .. } => "Script",
        Mode::WatchPreset { .. } => "WatchPreset",
        Mode::MoveTo { .. } => "MoveTo",
        Mode::Settling { .. } => "Settling",
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const POLL_MS: u64 = 31;

    fn poll() -> Frame {
        Frame::encode(TYPE_POLL, &[]).unwrap()
    }

    fn height_frame(mm: u16) -> Frame {
        // Encode as "dd.d" like the E7 does below 100 cm, else "ddd.d" won't fit — use "ddd".
        const SEG: [u8; 10] = [0x3F, 0x06, 0x5B, 0x4F, 0x66, 0x6D, 0x7D, 0x07, 0x7F, 0x6F];
        let p = if mm < 1000 {
            [
                SEG[(mm / 100) as usize],
                SEG[(mm / 10 % 10) as usize] | 0x80,
                SEG[(mm % 10) as usize],
            ]
        } else {
            let cm = mm / 10;
            [
                SEG[(cm / 100) as usize],
                SEG[(cm / 10 % 10) as usize],
                SEG[(cm % 10) as usize],
            ]
        };
        Frame::encode(TYPE_DISPLAY, &p).unwrap()
    }

    fn text_frame(segs: [u8; 3]) -> Frame {
        Frame::encode(TYPE_DISPLAY, &segs).unwrap()
    }

    /// A simulated bus: polls every 31 ms, the caller decides heights.
    struct Sim {
        desk: Desk,
        now: Millis,
        replies: Vec<Buttons>,
    }

    impl Sim {
        fn new() -> Sim {
            Sim::with(Config::default())
        }

        /// Polls arriving and the desk known to be at 80.0 cm.
        fn with(cfg: Config) -> Sim {
            let mut s = Sim {
                desk: Desk::new(cfg),
                now: 1_000,
                replies: vec![],
            };
            s.cycle(Some(800));
            s
        }

        /// Polls arriving but the display blank, as after a reboot.
        fn blank() -> Sim {
            let mut s = Sim {
                desk: Desk::new(Config::default()),
                now: 1_000,
                replies: vec![],
            };
            s.cycle(None);
            s
        }

        /// One bus cycle: optional height report, then a poll. Returns the reply.
        fn cycle(&mut self, height_mm: Option<u16>) -> Buttons {
            self.now += POLL_MS;
            self.desk.tick(self.now);
            if let Some(mm) = height_mm {
                assert!(self.desk.handle_frame(&height_frame(mm), self.now).is_none());
            }
            let reply = self
                .desk
                .handle_frame(&poll(), self.now)
                .expect("every poll gets a reply");
            let b = Buttons::from_payload(reply.payload()).unwrap();
            self.replies.push(b);
            b
        }

        fn cmd(&mut self, c: Command) -> Result<(), Rejected> {
            self.desk.command(c, self.now)
        }
    }

    #[test]
    fn idle_replies_no_buttons_and_never_transmits_otherwise() {
        let mut s = Sim::new();
        for _ in 0..50 {
            assert_eq!(s.cycle(Some(800)), Buttons::NONE);
        }
        // Non-poll frames never produce output.
        let other = Frame::encode(0x15, &[]).unwrap();
        assert!(s.desk.handle_frame(&other, s.now).is_none());
    }

    #[test]
    fn preset_is_a_three_poll_tap_then_watched() {
        let mut s = Sim::new();
        s.cmd(Command::Preset(4)).unwrap();
        let r: Vec<_> = (0..5).map(|_| s.cycle(Some(800))).collect();
        assert_eq!(&r[..3], &[Buttons::PRESET4; 3]);
        assert_eq!(&r[3..], &[Buttons::NONE; 2]);
        assert_eq!(s.desk.state(), State::Preset(4));
        // Desk moves by itself, then stops.
        for mm in (720..800).rev().step_by(2) {
            assert_eq!(s.cycle(Some(mm)), Buttons::NONE);
        }
        for _ in 0..40 {
            s.cycle(Some(720));
        }
        assert_eq!(s.desk.state(), State::Idle);
    }

    #[test]
    fn preset_that_never_moves_times_out() {
        let mut s = Sim::new();
        s.cmd(Command::Preset(1)).unwrap();
        for _ in 0..200 {
            s.cycle(Some(800));
        }
        assert_eq!(s.desk.state(), State::Idle);
    }

    #[test]
    fn store_preset_sends_memory_then_slot() {
        let mut s = Sim::new();
        s.cmd(Command::StorePreset(2)).unwrap();
        let r: Vec<_> = (0..18).map(|_| s.cycle(Some(800))).collect();
        assert_eq!(&r[..3], &[Buttons::MEMORY; 3]);
        assert_eq!(&r[3..13], &[Buttons::NONE; 10]);
        assert_eq!(&r[13..16], &[Buttons::PRESET2; 3]);
        assert_eq!(&r[16..], &[Buttons::NONE; 2]);
        assert_eq!(s.desk.state(), State::Idle);
    }

    #[test]
    fn hold_needs_refreshing() {
        let mut s = Sim::new();
        s.cmd(Command::Hold(Direction::Up)).unwrap();
        // Refreshed every cycle: stays held.
        for _ in 0..30 {
            s.cmd(Command::Hold(Direction::Up)).unwrap();
            assert_eq!(s.cycle(Some(800)), Buttons::UP);
        }
        // Not refreshed: released within the lease (1000 ms ≈ 32 polls).
        let held = (0..60).take_while(|_| s.cycle(Some(800)) == Buttons::UP).count();
        assert!((30..=33).contains(&held), "held for {held} polls");
        assert_eq!(s.desk.state(), State::Idle);
    }

    #[test]
    fn release_is_immediate() {
        let mut s = Sim::new();
        s.cmd(Command::Hold(Direction::Down)).unwrap();
        assert_eq!(s.cycle(Some(800)), Buttons::DOWN);
        s.cmd(Command::Release).unwrap();
        assert_eq!(s.cycle(Some(800)), Buttons::NONE);
    }

    #[test]
    fn move_to_releases_at_lead_and_reports_result() {
        let mut s = Sim::new();
        s.cmd(Command::MoveTo(Height::from_mm(900))).unwrap();
        let mut mm = 800;
        // Desk rises 1 mm per poll while UP is reported.
        loop {
            let b = s.cycle(Some(mm));
            if b != Buttons::UP {
                break;
            }
            mm += 1;
            assert!(mm < 1000, "never released");
        }
        // Released `lead_up_mm` early; the desk coasts exactly that far.
        let lead = s.desk.config().lead_up_mm;
        assert_eq!(mm, 900 - lead);
        for _ in 0..lead {
            mm += 1;
            assert_eq!(s.cycle(Some(mm)), Buttons::NONE);
        }
        for _ in 0..40 {
            s.cycle(Some(mm));
        }
        assert_eq!(s.desk.state(), State::Idle);
        let r = s.desk.status(s.now).last_move.unwrap();
        assert!(r.completed);
        assert_eq!(r.error_mm(), 0);
        assert_eq!(r.start, Height::from_mm(800));
        assert_eq!(r.released, Some(Height::from_mm(900 - lead)));
        assert_eq!(r.coast_mm(), Some(lead as u32));
        assert_eq!(r.distance_mm(), 100);
    }

    #[test]
    fn move_to_aborts_when_desk_does_not_move() {
        let mut s = Sim::new();
        s.cmd(Command::MoveTo(Height::from_mm(900))).unwrap();
        for _ in 0..120 {
            s.cycle(Some(800));
        }
        assert_eq!(s.desk.state(), State::Idle);
        assert!(!s.desk.status(s.now).last_move.unwrap().completed);
        // And it really let go of the button.
        assert_eq!(s.cycle(Some(800)), Buttons::NONE);
    }

    #[test]
    fn move_to_aborts_without_height_reports() {
        let mut s = Sim::new();
        s.cmd(Command::MoveTo(Height::from_mm(700))).unwrap();
        let downs = (0..100).take_while(|_| s.cycle(None) == Buttons::DOWN).count();
        assert!(downs <= 40, "held DOWN for {downs} polls without telemetry");
    }

    #[test]
    fn move_to_validates() {
        let mut s = Sim::new();
        assert_eq!(s.cmd(Command::MoveTo(Height::from_mm(100))), Err(Rejected::OutOfRange));
        assert_eq!(s.cmd(Command::Preset(5)), Err(Rejected::InvalidSlot));
        let mut fresh = Desk::new(Config::default());
        assert_eq!(
            fresh.command(Command::MoveTo(Height::from_mm(800)), 0),
            Err(Rejected::NoHeight)
        );
    }

    #[test]
    fn fault_aborts_automation_but_allows_hold_down() {
        let mut s = Sim::new();
        s.cmd(Command::MoveTo(Height::from_mm(1000))).unwrap();
        assert_eq!(s.cycle(Some(800)), Buttons::UP);
        // Display shows A5r.
        s.desk.handle_frame(&text_frame([0x77, 0x6D, 0x50]), s.now);
        assert_eq!(s.cycle(None), Buttons::NONE);
        assert_eq!(s.desk.status(s.now).fault.unwrap().code(), "A5r");
        assert_eq!(s.cmd(Command::Preset(1)), Err(Rejected::Fault));
        // Holding DOWN is the reset procedure.
        s.cmd(Command::Hold(Direction::Down)).unwrap();
        assert_eq!(s.cycle(None), Buttons::DOWN);
        // A height report again clears the fault.
        s.cycle(Some(650));
        assert!(s.desk.status(s.now).fault.is_none());
    }

    #[test]
    fn stop_during_preset_taps_current_direction_once() {
        let mut s = Sim::new();
        s.cmd(Command::Preset(3)).unwrap();
        for _ in 0..4 {
            s.cycle(Some(800));
        }
        // Desk is now rising on its own.
        for mm in 801..820 {
            s.cycle(Some(mm));
        }
        s.cmd(Command::Stop).unwrap();
        assert_eq!(s.cycle(Some(820)), Buttons::UP);
        assert_eq!(s.cycle(Some(821)), Buttons::NONE);
        assert_eq!(s.desk.state(), State::Settling);
    }

    #[test]
    fn command_without_polls_wakes_first() {
        let mut desk = Desk::new(Config::default());
        let mut now = 0;
        desk.command(Command::Preset(1), now).unwrap();
        assert_eq!(desk.state(), State::Waking);
        assert!(!desk.tick(now), "WAKE goes low first");
        now += 100;
        assert!(desk.tick(now), "then high");
        // Polls start arriving.
        while now < 1300 {
            now += 31;
            desk.tick(now);
            desk.handle_frame(&height_frame(800), now);
            let r = desk.handle_frame(&poll(), now).unwrap();
            if desk.state() == State::Waking {
                assert_eq!(Buttons::from_payload(r.payload()), Some(Buttons::NONE));
            }
        }
        // The queued preset ran after the wake sequence.
        assert_eq!(desk.state(), State::Preset(1));
    }

    #[test]
    fn no_link_wakes_at_most_once_per_cooldown() {
        let mut desk = Desk::new(Config::default());
        // A button held for 5 s with nothing on the bus: refreshed every 10 ms.
        let mut lows = 0;
        let mut last_level = true;
        for t in (0..5_000).step_by(10) {
            let _ = desk.command(Command::Hold(Direction::Up), t);
            let level = desk.tick(t);
            if last_level && !level {
                lows += 1;
            }
            last_level = level;
        }
        assert_eq!(lows, 1, "WAKE pulsed {lows} times");
        assert_eq!(desk.command(Command::Hold(Direction::Up), 5_000), Err(Rejected::NoLink));
        // After the cooldown, one more attempt is allowed.
        assert_eq!(desk.command(Command::Hold(Direction::Up), 10_001), Ok(()));
        assert_eq!(desk.state(), State::Waking);
    }

    #[test]
    fn never_pulses_wake_while_desk_moves() {
        let mut desk = Desk::new(Config::default());
        // Someone else moves the desk (height changing) but we see no polls,
        // e.g. the original keypad drives the box on a shared bus.
        desk.handle_frame(&height_frame(800), 0);
        desk.handle_frame(&height_frame(801), 50);
        assert_eq!(desk.command(Command::Wake, 60), Err(Rejected::DeskMoving));
        assert_eq!(desk.command(Command::Preset(1), 60), Err(Rejected::DeskMoving));
        assert!(desk.tick(60), "WAKE stays high");
    }

    #[test]
    fn wake_without_polls_drops_command() {
        let mut desk = Desk::new(Config::default());
        desk.command(Command::Preset(1), 0).unwrap();
        for t in (0..3000).step_by(10) {
            assert!(desk.tick(t) || t < 100);
        }
        assert_eq!(desk.state(), State::Idle);
    }

    /// Commands come from another thread with a timestamp taken a little
    /// later than the bus thread's. That must not look like a huge time jump.
    #[test]
    fn timestamps_from_other_threads_may_be_out_of_order() {
        let mut s = Sim::new();
        s.cmd(Command::MoveTo(Height::from_mm(900))).unwrap();
        // The bus thread now ticks with a time 5 ms *before* the command.
        let earlier = s.now - 5;
        s.desk.tick(earlier);
        s.desk.handle_frame(&height_frame(801), earlier);
        let reply = s.desk.handle_frame(&poll(), earlier).unwrap();
        assert_eq!(Buttons::from_payload(reply.payload()), Some(Buttons::UP));
        assert_eq!(s.desk.state(), State::MovingTo(Height::from_mm(900)));
        assert!(s.desk.status(earlier).link_up);
    }

    #[test]
    fn stop_during_move_to_releases_and_records_abort() {
        let mut s = Sim::new();
        s.cmd(Command::MoveTo(Height::from_mm(900))).unwrap();
        assert_eq!(s.cycle(Some(801)), Buttons::UP);
        s.cmd(Command::Stop).unwrap();
        assert_eq!(s.cycle(Some(802)), Buttons::NONE);
        let r = s.desk.status(s.now).last_move.unwrap();
        assert!(!r.completed);
        assert_eq!(r.target, Height::from_mm(900));
    }

    #[test]
    fn hold_overrides_move_to_and_records_abort() {
        let mut s = Sim::new();
        s.cmd(Command::MoveTo(Height::from_mm(900))).unwrap();
        assert_eq!(s.cycle(Some(801)), Buttons::UP);
        s.cmd(Command::Hold(Direction::Down)).unwrap();
        assert_eq!(s.cycle(Some(801)), Buttons::DOWN);
        assert!(!s.desk.status(s.now).last_move.unwrap().completed);
    }

    #[test]
    fn release_cancels_a_hold_queued_behind_wake() {
        let mut desk = Desk::new(Config::default());
        desk.command(Command::Hold(Direction::Up), 0).unwrap();
        assert_eq!(desk.state(), State::Waking);
        desk.command(Command::Release, 50).unwrap();
        let mut now = 100;
        while now < 1_500 {
            now += 31;
            desk.tick(now);
            let r = desk.handle_frame(&poll(), now).unwrap();
            assert_eq!(Buttons::from_payload(r.payload()), Some(Buttons::NONE));
        }
        assert_eq!(desk.state(), State::Idle);
    }

    #[test]
    fn wake_when_asleep_does_not_block_commands_during_cooldown() {
        let cfg = Config {
            wake_when_asleep: true,
            ..Config::default()
        };
        let mut s = Sim {
            desk: Desk::new(cfg),
            now: 1_000,
            replies: vec![],
        };
        s.cycle(None); // polls arrive, display blank: asleep
        s.cmd(Command::Hold(Direction::Up)).unwrap();
        assert_eq!(s.desk.state(), State::Waking);
        for _ in 0..45 {
            s.cycle(None);
        }
        // Wake done; the desk is still asleep (display blank) and we are in
        // the cooldown. The link is up, so the command goes through.
        s.cmd(Command::Release).unwrap();
        assert_eq!(s.cmd(Command::Hold(Direction::Down)), Ok(()));
        assert_eq!(s.cycle(None), Buttons::DOWN);
    }

    #[test]
    fn counters_wrap_instead_of_overflowing() {
        let mut s = Sim::new();
        s.desk.stats.polls = u32::MAX;
        s.desk.stats.crc_errors = u32::MAX;
        s.cycle(None);
        s.desk.handle_frame_error(FrameError::BadCrc);
        assert_eq!(s.desk.status(s.now).stats.polls, 0);
        assert_eq!(s.desk.status(s.now).stats.crc_errors, 0);
    }

    // ── assume_height, set_config, MoveResult details ──────────────────────

    #[test]
    fn assumed_height_is_ignored_once_a_real_height_was_seen() {
        let mut s = Sim::new(); // display showed 80.0
        s.desk.assume_height(Height::from_mm(700));
        let st = s.desk.status(s.now);
        assert_eq!(st.height, Some(Height::from_mm(800)));
        assert!(!st.height_estimated);
    }

    #[test]
    fn assumed_height_can_be_replaced_until_confirmed() {
        let mut s = Sim::blank();
        s.desk.assume_height(Height::from_mm(700));
        s.desk.assume_height(Height::from_mm(710));
        let st = s.desk.status(s.now);
        assert_eq!(st.height, Some(Height::from_mm(710)));
        assert!(st.height_estimated);
    }

    #[test]
    fn jump_from_estimate_to_real_height_is_not_motion() {
        let mut s = Sim::blank();
        s.desk.assume_height(Height::from_mm(700));
        s.cycle(Some(800));
        let st = s.desk.status(s.now);
        assert_eq!(st.height, Some(Height::from_mm(800)));
        assert!(!st.height_estimated);
        assert!(!st.moving, "the correction must not look like movement");
        // So the WAKE line is not refused as "desk moving".
        assert_eq!(s.cmd(Command::Wake), Ok(()));
    }

    #[test]
    fn move_to_from_estimate_already_at_target_stops_at_once() {
        let mut s = Sim::blank();
        s.desk.assume_height(Height::from_mm(700)); // wrong: really 800
        s.cmd(Command::MoveTo(Height::from_mm(802))).unwrap();
        // Planned from 700: presses UP until the first real height arrives.
        assert_eq!(s.cycle(None), Buttons::UP);
        // The display wakes showing 80.0: within tolerance of 80.2.
        assert_eq!(s.cycle(Some(800)), Buttons::NONE);
        for _ in 0..40 {
            s.cycle(Some(800));
        }
        assert_eq!(s.desk.state(), State::Idle);
        let r = s.desk.status(s.now).last_move.unwrap();
        assert!(r.completed);
        assert_eq!(
            r.start,
            Height::from_mm(800),
            "start is the real height, not the estimate"
        );
        assert_eq!(r.released, Some(Height::from_mm(800)));
        assert_eq!(r.error_mm(), -2);
    }

    #[test]
    fn move_to_from_estimate_reverses_direction() {
        let mut s = Sim::blank();
        s.desk.assume_height(Height::from_mm(700)); // wrong: really 800
        s.cmd(Command::MoveTo(Height::from_mm(750))).unwrap();
        assert_eq!(s.cycle(None), Buttons::UP, "planned up from the estimate");
        assert_eq!(
            s.cycle(Some(800)),
            Buttons::DOWN,
            "re-planned down from the real height"
        );
        assert_eq!(s.desk.state(), State::MovingTo(Height::from_mm(750)));
    }

    #[test]
    fn set_config_applies_to_a_move_in_progress() {
        let mut s = Sim::new();
        s.cmd(Command::MoveTo(Height::from_mm(900))).unwrap();
        let mut mm = 800;
        for _ in 0..20 {
            mm += 1;
            assert_eq!(s.cycle(Some(mm)), Buttons::UP);
        }
        // Lead raised to 50 mm mid-move: release at 850.
        let cfg = Config {
            lead_up_mm: 50,
            ..*s.desk.config()
        };
        s.desk.set_config(cfg);
        while s.cycle(Some(mm)) == Buttons::UP {
            mm += 1;
            assert!(mm < 900, "new lead ignored");
        }
        assert_eq!(mm, 850);
    }

    #[test]
    fn aborted_and_trivial_moves_report_no_release() {
        let mut s = Sim::new();
        // Already there: nothing to do.
        s.cmd(Command::MoveTo(Height::from_mm(803))).unwrap();
        let r = s.desk.status(s.now).last_move.unwrap();
        assert!(r.completed);
        assert_eq!((r.released, r.distance_mm(), r.coast_mm()), (None, 0, None));
        // Stopped after the first height report.
        s.cmd(Command::MoveTo(Height::from_mm(900))).unwrap();
        s.cycle(Some(810));
        s.cmd(Command::Stop).unwrap();
        let r = s.desk.status(s.now).last_move.unwrap();
        assert!(!r.completed);
        assert_eq!(r.start, Height::from_mm(800));
        assert_eq!((r.released, r.coast_mm()), (None, None));
        assert_eq!(r.reached, Height::from_mm(810));
    }
}
