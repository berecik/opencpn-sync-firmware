//! A control panel: joystick, knob, keys and a switch, turned into what the
//! endpoint sends. No hardware here: the firmware reads its pins and calls
//! [`Controller::update`] at a steady rate (20 to 50 times a second).
use sync_proto::{command, Error};

use crate::Endpoint;

/// What the pins say right now.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Inputs {
    /// Joystick deflection, -1.0 (west / north) to 1.0 (east / south).
    pub joystick: (f32, f32),
    /// Detents the knob turned since the last update; clockwise positive
    /// (zooms in).
    pub knob: i32,
    /// Keys held down, bit 0 = key 1.
    pub keys: u16,
    /// The "follow the shared view" switch.
    pub follow: bool,
}

/// How the panel feels.
#[derive(Debug, Clone, Copy)]
pub struct Feel {
    /// Deflection below this is a stick at rest.
    pub dead_zone: f32,
    /// Pixels per second at full deflection.
    pub speed: f32,
    /// Zoom steps per detent of the knob (four steps double the scale).
    pub zoom_steps: i32,
}

impl Default for Feel {
    fn default() -> Self {
        Feel { dead_zone: 0.12, speed: 600.0, zoom_steps: 1 }
    }
}

pub struct Controller {
    feel: Feel,
    keys: u16,
    follow: Option<bool>,
    /// A press or flip waiting for a moment when the endpoint may send.
    pending_keys: u16,
    last_ms: Option<u64>,
}

impl Controller {
    pub const fn new(feel: Feel) -> Controller {
        Controller { feel, keys: 0, follow: None, pending_keys: 0, last_ms: None }
    }

    /// Speed for a deflection: nothing in the dead zone, then growing with
    /// the square, so that small moves are fine and full tilt is fast.
    fn speed(&self, deflection: f32) -> f32 {
        let size = if deflection < 0.0 { -deflection } else { deflection };
        if size <= self.feel.dead_zone {
            return 0.0;
        }
        let reach = ((size - self.feel.dead_zone) / (1.0 - self.feel.dead_zone)).min(1.0);
        let speed = reach * reach * self.feel.speed;
        if deflection < 0.0 { -speed } else { speed }
    }

    /// Takes the inputs and gives the next unit to put on the bus, if any:
    /// its length in `out`, 0 for none. Call again right away while it
    /// returns units (a key press and a move can be due together).
    pub fn update(&mut self, endpoint: &mut Endpoint, inputs: Inputs, now_ms: u64, out: &mut [u8]) -> Result<usize, Error> {
        let elapsed = self.last_ms.map_or(0, |at| now_ms.saturating_sub(at).min(200)) as f32 / 1000.0;
        self.last_ms = Some(now_ms);
        endpoint.nudge(self.speed(inputs.joystick.0) * elapsed, self.speed(inputs.joystick.1) * elapsed, inputs.knob * self.feel.zoom_steps);

        // Keys act when they go down.
        self.pending_keys |= inputs.keys & !self.keys;
        self.keys = inputs.keys;
        if !endpoint.may_transmit(now_ms) {
            // Nobody listens: a press now is not kept for later.
            self.pending_keys = 0;
            return Ok(0);
        }
        if self.pending_keys != 0 {
            let key = self.pending_keys.trailing_zeros();
            self.pending_keys &= !(1 << key);
            return endpoint.command(0, command::KEY, key as i32 + 1, out);
        }
        // The switch says how things are, not that something happened: it
        // is told when it changes and once when a node is first heard.
        if self.follow != Some(inputs.follow) {
            self.follow = Some(inputs.follow);
            return endpoint.command(0, command::FOLLOW, i32::from(inputs.follow), out);
        }
        endpoint.view_unit(now_ms, out)
    }

    /// The node went away: when one is heard again it is told the switch.
    pub fn forget(&mut self) {
        self.follow = None;
    }
}
