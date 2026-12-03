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
//! Like a node, an endpoint is quiet on a bus where it hears no node:
//! [`Endpoint::may_transmit`] says when it may speak. On every bus at least
//! one node has to be set to call.
#![cfg_attr(not(test), no_std)]

use sync_proto as proto;
use sync_proto::{Command, Error, Header, Kind, Measurement};

/// A node counts as present this long after its last frame (as for nodes).
pub const HEARD_MS: u64 = 90_000;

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
}

impl Endpoint {
    /// `id`: unique in the network and not 0; a serial number of the chip
    /// will do.
    pub const fn new(id: u64, link: Link) -> Endpoint {
        Endpoint { id, link, seq: 0, heard: None, seen: proto::Dedup::new() }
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
        // Commands fit one frame; what is split is not for an endpoint.
        if header.kind != Kind::Command as u8 || header.count != 1 {
            return None;
        }
        let command = Command::decode(payload).ok()?;
        if command.target != 0 && command.target != self.id {
            return None;
        }
        self.seen.insert(header.origin, header.seq).then_some(command)
    }
}
