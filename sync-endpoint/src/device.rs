//! The NMEA 2000 side of an endpoint device: claims an address, puts the
//! frames of the tunnel PGN together and takes units apart into frames.
//! The firmware owns the CAN controller and moves frames (29-bit identifier
//! and up to 8 bytes) in and out.
use sync_proto::n2k::{self, AddressClaim, CanId, FastPackets};
use sync_proto::TUNNEL_PGN;

/// One frame for the CAN controller.
pub type Frame = (u32, [u8; 8], usize);

pub struct N2kDevice {
    claim: AddressClaim,
    claimed: bool,
    packets: FastPackets<4>,
    sequence: u8,
    /// The unit being sent: bytes, length, next frame.
    sending: ([u8; 223], usize, usize),
    reply: Option<n2k::Reply>,
}

impl N2kDevice {
    /// `unique`: tells this device from others of its kind (a chip serial).
    pub fn new(unique: u64) -> N2kDevice {
        N2kDevice { claim: AddressClaim::new(unique), claimed: false, packets: FastPackets::new(), sequence: 0, sending: ([0; 223], 0, 0), reply: None }
    }

    /// Takes a received frame. Returns a unit for [`crate::Endpoint::receive`]
    /// when the frame completes one.
    pub fn received(&mut self, id: u32, data: &[u8], now_ms: u64) -> Option<&[u8]> {
        let id = CanId::decode(id);
        if self.claimed {
            if let Some(reply) = self.claim.heard(&id, data, now_ms) {
                self.reply = Some(reply);
            }
        }
        if id.pgn != TUNNEL_PGN {
            return None;
        }
        self.packets.push(&id, data, now_ms)
    }

    /// True while the last unit is still going out.
    pub fn busy(&self) -> bool {
        self.sending.2 < n2k::fast_packet_frames(self.sending.1) && self.sending.1 > 0
    }

    /// Queues a unit (from the endpoint) for sending; false while busy.
    pub fn send(&mut self, unit: &[u8]) -> bool {
        if self.busy() || unit.is_empty() || unit.len() > 223 {
            return false;
        }
        self.sending.0[..unit.len()].copy_from_slice(unit);
        self.sending.1 = unit.len();
        self.sending.2 = 0;
        self.sequence = (self.sequence + 1) & 7;
        true
    }

    /// The next frame to transmit, if any: address claims first, then the
    /// unit in hand once the address is settled. Call until `None` as the
    /// controller takes frames.
    pub fn next_frame(&mut self, now_ms: u64) -> Option<Frame> {
        let claim = if self.claimed { self.reply.take() } else {
            self.claimed = true;
            Some(self.claim.claim(now_ms))
        };
        if let Some((pgn, destination, data)) = claim {
            let id = CanId { priority: 6, pgn, source: self.claim.source(), destination };
            return Some((id.encode(), data, 8));
        }
        let source = self.claim.address(now_ms)?;
        if !self.busy() {
            return None;
        }
        let frame = n2k::fast_packet_frame(self.sequence, &self.sending.0[..self.sending.1], self.sending.2)?;
        self.sending.2 += 1;
        let id = CanId { priority: 6, pgn: TUNNEL_PGN, source, destination: n2k::BROADCAST };
        Some((id.encode(), frame, 8))
    }
}
