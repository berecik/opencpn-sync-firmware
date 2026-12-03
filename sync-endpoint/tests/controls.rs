//! A control panel (joystick, knob, keys, switch) on an NMEA 2000 bus next
//! to a real node, which is on a network with a second node. The test is
//! the CAN bus: frames go both ways, the node's side packs and unpacks
//! fast packets the way the daemon does.
use sync_endpoint::controller::{Controller, Feel, Inputs};
use sync_endpoint::device::N2kDevice;
use sync_endpoint::{Endpoint, Link};
use sync_node::clock::ManualClock;
use sync_node::transport::mem::MemHub;
use sync_node::transport::tunnel::{self, TunnelConfig};
use sync_node::transport::Class;
use sync_node::{Config, Event, Node};
use sync_proto::n2k::{self, CanId, FastPackets};
use sync_proto::{command, View, TUNNEL_PGN};

const START: View = View { lat: 60.0, lon: 20.0, ppm: 0.01, rot: 0.0 };

struct Rig {
    clock: ManualClock,
    now: u64,
    near: Node,
    far: Node,
    tunnel: usize,
    node_packets: FastPackets<4>,
    node_sequence: u8,
    endpoint: Endpoint,
    device: N2kDevice,
    panel: Controller,
    inputs: Inputs,
    /// Frames the panel put on the bus: (pgn, source).
    panel_frames: Vec<(u32, u8)>,
    near_events: Vec<Event>,
    far_events: Vec<Event>,
}

impl Rig {
    fn new(node_calls: bool) -> Rig {
        let clock = ManualClock::default();
        let lan = MemHub::new("udp", Class::Ip, 1200);
        let node = |name: &str, id| {
            let mut node = Node::new(Config { name: name.into(), id: Some(id), ..Config::default() }, Box::new(clock.clone()));
            node.add_transport(Box::new(lan.attach()));
            node
        };
        let (mut near, far) = (node("near", 1), node("far", 2));
        let tunnel = near.add_tunnel(TunnelConfig { call: node_calls, ..TunnelConfig::new(tunnel::Link::N2k { pgn: TUNNEL_PGN }) });
        Rig {
            clock, now: 0, near, far, tunnel,
            node_packets: FastPackets::new(), node_sequence: 0,
            endpoint: Endpoint::new(0xC0, Link::Nmea2000), device: N2kDevice::new(0xC0), panel: Controller::new(Feel::default()),
            inputs: Inputs::default(), panel_frames: Vec::new(), near_events: Vec::new(), far_events: Vec::new(),
        }
    }

    /// Lets `ms` pass in steps of 25 (the panel's update rate).
    fn run(&mut self, ms: u64) {
        for _ in 0..ms / 25 {
            self.near.poll();
            self.far.poll();
            // Node to bus to panel.
            while let Some(unit) = self.near.tunnel_next(self.tunnel) {
                self.node_sequence = (self.node_sequence + 1) & 7;
                let id = CanId { priority: 6, pgn: TUNNEL_PGN, source: 9, destination: 255 }.encode();
                for frame in (0..).map_while(|i| n2k::fast_packet_frame(self.node_sequence, &unit, i)) {
                    if let Some(unit) = self.device.received(id, &frame, self.now) {
                        let unit = unit.to_vec();
                        self.endpoint.receive(&unit, self.now);
                    }
                }
            }
            // Panel: read the inputs, queue what is due.
            let mut unit = [0u8; 223];
            while !self.device.busy() {
                let inputs = self.inputs;
                self.inputs.knob = 0; // detents are read once
                let len = self.panel.update(&mut self.endpoint, inputs, self.now, &mut unit).unwrap();
                if len == 0 || !self.device.send(&unit[..len]) {
                    break;
                }
            }
            // Panel to bus to node.
            while let Some((id, data, len)) = self.device.next_frame(self.now) {
                let id = CanId::decode(id);
                self.panel_frames.push((id.pgn, id.source));
                if id.pgn == TUNNEL_PGN {
                    if let Some(unit) = self.node_packets.push(&id, &data[..len], self.now) {
                        let unit = unit.to_vec();
                        assert!(self.near.tunnel_receive(self.tunnel, &unit));
                    }
                }
            }
            while let Some(event) = self.near.next_event() {
                self.near_events.push(event);
            }
            while let Some(event) = self.far.next_event() {
                self.far_events.push(event);
            }
            self.clock.advance(25);
            self.now += 25;
        }
    }

    fn views(events: &[Event]) -> Vec<View> {
        events.iter().filter_map(|e| if let Event::View(v) = e { Some(*v) } else { None }).collect()
    }

    fn commands(events: &[Event]) -> Vec<(u16, i32, bool)> {
        events.iter().filter_map(|e| if let Event::Command { code, value, direct, .. } = e { Some((*code, *value, *direct)) } else { None }).collect()
    }

    /// Up and talking, the shared view known to the panel.
    fn started() -> Rig {
        let mut rig = Rig::new(true);
        rig.far.publish_view(START);
        rig.run(40_000);
        assert_eq!(rig.endpoint.view(), Some(START));
        rig.near_events.clear();
        rig.far_events.clear();
        rig
    }
}

#[test]
fn the_joystick_moves_the_view_every_node_shares() {
    let mut rig = Rig::started();
    rig.inputs.joystick = (1.0, 0.0);
    rig.run(2_000);
    rig.inputs.joystick = (0.0, 0.0);
    rig.run(1_000);
    for views in [Rig::views(&rig.near_events), Rig::views(&rig.far_events)] {
        assert!((6..=9).contains(&views.len()), "{} moves in 2 s", views.len());
        assert!(views.windows(2).all(|w| w[1].lon > w[0].lon));
        assert!(views.iter().all(|v| v.lat == START.lat && v.ppm == START.ppm));
        // 600 px/s for 2 s at 0.01 px/m: 120 km of equator, 1.078 degrees.
        let moved = views.last().unwrap().lon - START.lon;
        assert!((moved - 1.078).abs() < 0.03, "moved {moved} degrees");
    }
    // South: the same pixels are half the latitude at 60 degrees north.
    rig.inputs.joystick = (0.0, 1.0);
    rig.run(2_000);
    rig.inputs.joystick = (0.0, 0.0);
    rig.run(1_000);
    let last = *Rig::views(&rig.far_events).last().unwrap();
    assert!((START.lat - last.lat - 0.539).abs() < 0.02, "moved {} degrees south", START.lat - last.lat);
}

#[test]
fn a_stick_at_rest_sends_nothing_and_a_light_touch_moves_slowly() {
    let mut rig = Rig::started();
    let before = rig.panel_frames.len();
    rig.inputs.joystick = (0.08, -0.1); // inside the dead zone: a stick that does not quite centre
    rig.run(5_000);
    assert!(Rig::views(&rig.far_events).is_empty());
    assert!(rig.panel_frames[before..].iter().all(|(pgn, _)| *pgn != TUNNEL_PGN), "nothing but silence");
    rig.inputs.joystick = (0.3, 0.0);
    rig.run(2_000);
    let moved = Rig::views(&rig.far_events).last().unwrap().lon - START.lon;
    assert!(moved > 0.0 && moved < 0.1, "moved {moved} degrees");
}

#[test]
fn the_knob_zooms_four_clicks_to_the_octave() {
    let mut rig = Rig::started();
    for _ in 0..4 {
        rig.inputs.knob = 1;
        rig.run(100);
    }
    rig.run(1_000);
    let last = *Rig::views(&rig.far_events).last().unwrap();
    assert!((last.ppm / START.ppm - 2.0).abs() < 1e-6);
    assert_eq!((last.lat, last.lon), (START.lat, START.lon));
    for _ in 0..8 {
        rig.inputs.knob = -1;
        rig.run(100);
    }
    rig.run(1_000);
    assert!((Rig::views(&rig.far_events).last().unwrap().ppm / START.ppm - 0.5).abs() < 1e-6);
    // The panel follows what others do with the view.
    rig.far.publish_view(View { lat: -10.0, ..START });
    rig.run(2_000);
    rig.inputs.knob = 1;
    rig.run(1_000);
    assert_eq!(Rig::views(&rig.far_events).last().unwrap().lat, -10.0);
}

#[test]
fn a_key_is_told_once_to_the_node_next_to_the_panel() {
    let mut rig = Rig::started();
    rig.inputs.keys = 0b100; // key 3 down, and held
    rig.run(2_000);
    rig.inputs.keys = 0b101; // key 1 as well
    rig.run(1_000);
    rig.inputs.keys = 0;
    rig.run(1_000);
    let keys = |events: &[Event]| Rig::commands(events).into_iter().filter(|c| c.0 == command::KEY).collect::<Vec<_>>();
    assert_eq!(keys(&rig.near_events), vec![(command::KEY, 3, true), (command::KEY, 1, true)]);
    assert_eq!(keys(&rig.far_events), vec![(command::KEY, 3, false), (command::KEY, 1, false)]);
}

#[test]
fn the_switch_is_told_when_a_node_appears_and_when_it_is_flipped() {
    let mut rig = Rig::new(true);
    rig.inputs.follow = true;
    rig.run(40_000);
    let follow = |events: &[Event]| Rig::commands(events).into_iter().filter(|c| c.0 == command::FOLLOW).collect::<Vec<_>>();
    assert_eq!(follow(&rig.near_events), vec![(command::FOLLOW, 1, true)]);
    rig.inputs.follow = false;
    rig.run(1_000);
    rig.inputs.follow = true;
    rig.run(1_000);
    assert_eq!(follow(&rig.near_events), vec![(command::FOLLOW, 1, true), (command::FOLLOW, 0, true), (command::FOLLOW, 1, true)]);
}

#[test]
fn a_panel_alone_on_the_bus_only_claims_its_address() {
    let mut rig = Rig::new(false); // the node does not call, so nobody is heard
    rig.inputs = Inputs { joystick: (1.0, 1.0), knob: 1, keys: 1, follow: true };
    rig.run(60_000);
    assert_eq!(rig.panel_frames.len(), 1, "{:?}", rig.panel_frames);
    assert_eq!(rig.panel_frames[0].0, n2k::PGN_ADDRESS_CLAIM);
    assert!(rig.near_events.is_empty());
}

#[test]
fn nothing_moves_before_the_view_is_known() {
    let mut rig = Rig::new(true);
    rig.run(40_000); // heard each other, but nobody has said where they look
    assert_eq!(rig.endpoint.view(), None);
    rig.inputs.joystick = (1.0, 0.0);
    rig.run(3_000);
    assert!(Rig::views(&rig.near_events).is_empty());
    // Once somebody says it, the stick works; what was pushed meanwhile is
    // not replayed as one big jump.
    rig.inputs.joystick = (0.0, 0.0);
    rig.far.publish_view(START);
    rig.run(2_000);
    assert!(Rig::views(&rig.far_events).is_empty(), "the panel did not move anything");
    rig.inputs.joystick = (1.0, 0.0);
    rig.run(1_000);
    let moved = Rig::views(&rig.far_events).last().unwrap().lon - START.lon;
    assert!(moved > 0.3 && moved < 0.7, "one second of travel, not four: {moved}");
}
