//! An endpoint of an OpenCPN Sync network: a sensor, a display, a button, a
//! relay on a small microcontroller. It talks to the nearest node through
//! the instrument bus (NMEA 2000 or NMEA 0183), publishes measurements and
//! obeys commands. It keeps no state of the network and passes nothing on.
//!
//! This crate is the protocol side only. The firmware around it owns the
//! bus: it hands over what it receives ([`Endpoint::receive`]) and transmits
//! the units it is given ([`Endpoint::measurement`], [`Endpoint::beacon`]).
//! A unit is the data of the tunnel PGN (a fast packet, broadcast,
//! priority 6) on NMEA 2000, a `$PSYNC` sentence without its line end on
//! NMEA 0183.
//!
//! An endpoint can also be a control: a joystick or a knob moves the view
//! all nodes share ([`Endpoint::nudge`], [`Endpoint::view_unit`]), keys and
//! switches ask things of the node next to them ([`Endpoint::command`]).
//! [`controller`] turns raw inputs into those calls, [`device`] is the NMEA
//! 2000 side of such a device.
//!
//! Like a node, an endpoint is quiet on a bus where it hears no node:
//! [`Endpoint::may_transmit`] says when it may speak. On every bus at least
//! one node has to be set to call.
#![cfg_attr(not(test), no_std)]

pub mod controller;
pub mod device;

use sync_proto as proto;
use sync_proto::{Command, Error, Header, Kind, Measurement, View};

/// A node counts as present this long after its last frame (as for nodes).
pub const HEARD_MS: u64 = 90_000;

/// Shortest time between two moves of the shared view from one endpoint.
pub const VIEW_MS: u64 = 250;

/// Scale limits a knob can reach: about the whole world on a screen, and a
/// few metres per pixel.
const PPM_MIN: f64 = 2.0e-6;
const PPM_MAX: f64 = 2.0;

/// cos of an angle in degrees between -90 and 90, good to 1e-4: no maths
/// library on a small chip.
fn cos_degrees(degrees: f64) -> f64 {
    let x = degrees * (core::f64::consts::PI / 180.0);
    let x2 = x * x;
    1.0 - x2 / 2.0 + x2 * x2 / 24.0 - x2 * x2 * x2 / 720.0 + x2 * x2 * x2 * x2 / 40320.0
}

/// `view` moved by so many pixels east and south and zoomed by so many
/// quarter-octave steps. The scale is in pixels per metre at the equator
/// (Mercator), so a pixel is fewer metres on the ground at high latitude.
fn moved(view: View, east: f32, south: f32, zoom: i32) -> View {
    const METRES_PER_DEGREE: f64 = 111_319.49;
    const STEP: f64 = 1.189_207_115; // 2^(1/4)
    let mut ppm = view.ppm;
    for _ in 0..zoom.unsigned_abs() {
        ppm = if zoom > 0 { ppm * STEP } else { ppm / STEP };
    }
    let ppm = ppm.clamp(PPM_MIN, PPM_MAX);
    let degrees_per_pixel = 1.0 / (view.ppm * METRES_PER_DEGREE);
    let mut lon = view.lon + f64::from(east) * degrees_per_pixel;
    let lat = (view.lat - f64::from(south) * degrees_per_pixel * cos_degrees(view.lat)).clamp(-85.0, 85.0);
    if lon > 180.0 {
        lon -= 360.0;
    } else if lon < -180.0 {
        lon += 360.0;
    }
    View { lat, lon, ppm, rot: view.rot }
}

/// The bus the endpoint is on.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Link {
    Nmea2000,
    Nmea0183,
}

impl Link {
    /// Size of the buffer a unit needs.
    pub const fn unit_max(self) -> usize {
        match self {
            Link::Nmea2000 => 223,
            Link::Nmea0183 => proto::TUNNEL_0183_MAX,
        }
    }
}

/// Largest message an endpoint sends or takes: one frame of the slower bus.
const MESSAGE_MAX: usize = proto::TUNNEL_0183_FRAME - proto::HEADER_LEN;

pub struct Endpoint {
    id: u64,
    link: Link,
    seq: u32,
    heard: Option<u64>,
    seen: proto::Dedup<16>,
    /// The view the nodes share, as last heard or last sent from here.
    view: Option<View>,
    /// Movement asked for and not sent yet: pixels east and south, zoom steps.
    nudge: (f32, f32, i32),
    view_sent: u64,
}

impl Endpoint {
    /// `id`: unique in the network and not 0; a serial number of the chip
    /// will do.
    pub const fn new(id: u64, link: Link) -> Endpoint {
        Endpoint { id, link, seq: 0, heard: None, seen: proto::Dedup::new(), view: None, nudge: (0.0, 0.0, 0), view_sent: 0 }
    }

    pub fn id(&self) -> u64 {
        self.id
    }

    /// A node was heard recently, so the endpoint may put units on the bus.
    pub fn may_transmit(&self, now_ms: u64) -> bool {
        self.heard.is_some_and(|at| now_ms.saturating_sub(at) <= HEARD_MS)
    }

    fn unit(&mut self, kind: Kind, payload: &[u8], out: &mut [u8]) -> Result<usize, Error> {
        if payload.len() > MESSAGE_MAX {
            return Err(Error::TooLarge);
        }
        self.seq = self.seq.wrapping_add(1);
        let mut frame = [0u8; proto::TUNNEL_0183_FRAME];
        let header = Header::new(kind, self.id, self.seq);
        let len = proto::write_frame(&header, payload, frame.len(), 0, &mut frame)?;
        match self.link {
            Link::Nmea2000 => proto::tunnel_n2k_encode(&frame[..len], out),
            Link::Nmea0183 => proto::tunnel0183_encode(&frame[..len], out),
        }
    }

    /// The unit that tells the network a measured value. `out` must hold
    /// [`Link::unit_max`] bytes; returns the length of the unit.
    pub fn measurement(&mut self, measurement: Measurement, out: &mut [u8]) -> Result<usize, Error> {
        let mut payload = [0u8; Measurement::LEN];
        measurement.encode(&mut payload)?;
        self.unit(Kind::Measurement, &payload, out)
    }

    /// The unit that shows the endpoint in the nodes' lists; send it every
    /// few seconds while [`Endpoint::may_transmit`]. `name`: at most 20
    /// bytes are used.
    pub fn beacon(&mut self, name: &str, version: u16, out: &mut [u8]) -> Result<usize, Error> {
        let mut end = name.len().min(20);
        while !name.is_char_boundary(end) {
            end -= 1;
        }
        let mut payload = [0u8; MESSAGE_MAX];
        let len = proto::Beacon { version, caps: 0, name: &name[..end] }.encode(&mut payload)?;
        self.unit(Kind::Beacon, &payload[..len], out)
    }

    /// The shared view, once a node has told it.
    pub fn view(&self) -> Option<View> {
        self.view
    }

    /// The user asks to move the shared view: `east` and `south` in pixels
    /// of the screens that follow, `zoom` in steps (four steps double the
    /// scale; positive zooms in). Adds up until [`Endpoint::view_unit`]
    /// sends it.
    pub fn nudge(&mut self, east: f32, south: f32, zoom: i32) {
        if self.view.is_none() {
            return; // nowhere to move from yet; not saved up for later
        }
        // What cannot be sent for a while (no node heard) does not grow
        // into a leap across the chart.
        self.nudge.0 = (self.nudge.0 + east).clamp(-2000.0, 2000.0);
        self.nudge.1 = (self.nudge.1 + south).clamp(-2000.0, 2000.0);
        self.nudge.2 = (self.nudge.2 + zoom).clamp(-16, 16);
    }

    /// The unit that moves the shared view by what [`Endpoint::nudge`]
    /// gathered, if there is something to send: `Ok(0)` when nothing is
    /// asked, no node is heard, the view is not known yet, or the last one
    /// went out less than [`VIEW_MS`] ago. The bus is slow and the nodes
    /// redraw charts: a few moves a second are plenty.
    pub fn view_unit(&mut self, now_ms: u64, out: &mut [u8]) -> Result<usize, Error> {
        let (east, south, zoom) = self.nudge;
        let asked = east != 0.0 || south != 0.0 || zoom != 0;
        let Some(view) = self.view else { return Ok(0) };
        if !asked || !self.may_transmit(now_ms) || now_ms.saturating_sub(self.view_sent) < VIEW_MS {
            return Ok(0);
        }
        let next = moved(view, east, south, zoom);
        let mut payload = [0u8; View::LEN];
        next.encode(&mut payload)?;
        let len = self.unit(Kind::View, &payload, out)?;
        self.view = Some(next);
        self.nudge = (0.0, 0.0, 0);
        self.view_sent = now_ms;
        Ok(len)
    }

    /// The unit that asks something of a node (see `sync_proto::command`):
    /// `target` 0 means the node this device is wired next to.
    pub fn command(&mut self, target: u64, code: u16, value: i32, out: &mut [u8]) -> Result<usize, Error> {
        let mut payload = [0u8; Command::LEN];
        Command { target, code, value }.encode(&mut payload)?;
        self.unit(Kind::Command, &payload, out)
    }

    /// Takes a unit received from the bus. Returns the command it carries,
    /// if it is one meant for this endpoint (or for all) and not seen
    /// before; anything else only shows that a node is there.
    pub fn receive(&mut self, unit: &[u8], now_ms: u64) -> Option<Command> {
        let mut buffer = [0u8; proto::TUNNEL_0183_FRAME];
        let frame = match self.link {
            Link::Nmea2000 => proto::tunnel_n2k_decode(unit)?,
            Link::Nmea0183 => {
                let len = proto::tunnel0183_decode(unit, &mut buffer).ok()?;
                &buffer[..len]
            }
        };
        let (header, payload) = Header::decode(frame).ok()?;
        if header.origin == self.id {
            return None; // our own unit, back through the wiring
        }
        self.heard = Some(now_ms);
        // What an endpoint takes fits one frame; what is split is not for it.
        if header.count != 1 {
            return None;
        }
        if header.kind == Kind::View as u8 {
            // Where everybody looks now: the place a joystick moves from.
            if let Ok(view) = View::decode(payload) {
                if view.ppm > 0.0 && view.lat.abs() <= 90.0 && self.seen.insert(header.origin, header.seq) {
                    self.view = Some(view);
                }
            }
            return None;
        }
        if header.kind != Kind::Command as u8 {
            return None;
        }
        let command = Command::decode(payload).ok()?;
        if command.target != 0 && command.target != self.id {
            return None;
        }
        self.seen.insert(header.origin, header.seq).then_some(command)
    }
}
