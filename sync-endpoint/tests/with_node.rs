//! An endpoint on a bus with a real node (from opencpn-sync-core), which is
//! on a network with a second node. The test is the bus.
use sync_endpoint::{Endpoint, Link};
use sync_node::clock::ManualClock;
use sync_node::transport::mem::MemHub;
use sync_node::transport::tunnel::{self, TunnelConfig};
use sync_node::transport::Class;
use sync_node::{Config, Event, Node};
use sync_proto::{Command, Kind, Measurement};

struct Rig {
    clock: ManualClock,
    now: u64,
    near: Node,
    far: Node,
    tunnel: usize,
    endpoint: Endpoint,
    link: Link,
    /// Units the endpoint was not allowed to send.
    held_back: usize,
    commands: Vec<Command>,
    raw: Vec<(u8, u64, Vec<u8>)>,
}

impl Rig {
    fn new(link: Link, call: bool) -> Rig {
        let clock = ManualClock::default();
        let lan = MemHub::new("udp", Class::Ip, 1200);
        let node = |name: &str, id| {
            let mut node = Node::new(Config { name: name.into(), id: Some(id), ..Config::default() }, Box::new(clock.clone()));
            node.add_transport(Box::new(lan.attach()));
            node
        };
        let (mut near, far) = (node("near", 1), node("far", 2));
        let on_bus = match link {
            Link::Nmea2000 => tunnel::Link::N2k { pgn: sync_proto::TUNNEL_PGN },
            Link::Nmea0183 => tunnel::Link::Nmea0183,
        };
        let tunnel = near.add_tunnel(TunnelConfig { call, ..TunnelConfig::new(on_bus) });
        Rig { clock, now: 0, near, far, tunnel, endpoint: Endpoint::new(0xE1, link), link, held_back: 0, commands: Vec::new(), raw: Vec::new() }
    }

    /// The endpoint measures once a second and says who it is; the bus
    /// carries units both ways.
    fn run(&mut self, ms: u64) {
        for _ in 0..ms / 50 {
            self.near.poll();
            self.far.poll();
            while let Some(unit) = self.near.tunnel_next(self.tunnel) {
                self.commands.extend(self.endpoint.receive(&unit, self.now));
            }
            if self.now % 1000 == 0 {
                let mut unit = vec![0u8; self.link.unit_max()];
                let value = Measurement { quantity: 7, instance: 1, value: self.now as f32 / 1000.0 };
                for len in [self.endpoint.measurement(value, &mut unit).unwrap(), 0] {
                    let len = if len == 0 { self.endpoint.beacon("thermometer", 1, &mut unit).unwrap() } else { len };
                    if self.endpoint.may_transmit(self.now) {
                        assert!(self.near.tunnel_receive(self.tunnel, &unit[..len]));
                    } else {
                        self.held_back += 1;
                    }
                }
            }
            while self.near.next_event().is_some() {}
            while let Some(event) = self.far.next_event() {
                if let Event::Raw { kind, origin, payload } = event {
                    self.raw.push((kind, origin, payload));
                }
            }
            self.clock.advance(50);
            self.now += 50;
        }
    }

    fn order(&mut self, command: Command) {
        let mut payload = [0u8; Command::LEN];
        command.encode(&mut payload).unwrap();
        self.far.publish_raw(Kind::Command, &payload);
    }
}

fn both() -> [Link; 2] {
    [Link::Nmea2000, Link::Nmea0183]
}

#[test]
fn a_measurement_reaches_a_node_on_the_network_behind_the_bus() {
    for link in both() {
        let mut rig = Rig::new(link, true);
        rig.run(20_000);
        assert!(rig.endpoint.may_transmit(rig.now));
        let values: Vec<Measurement> =
            rig.raw.iter().filter(|(kind, origin, _)| *kind == Kind::Measurement as u8 && *origin == 0xE1).map(|(_, _, p)| Measurement::decode(p).unwrap()).collect();
        assert!(values.len() >= 15, "{link:?}: {} values", values.len());
        assert!(values.windows(2).all(|w| w[1].value > w[0].value));
        assert_eq!((values[0].quantity, values[0].instance), (7, 1));
        // The endpoint shows in the far node's list, reached through the bus.
        let seen = rig.far.nodes();
        let endpoint = seen.iter().find(|n| n.id == 0xE1).expect("listed");
        assert_eq!(endpoint.name, "thermometer");
    }
}

#[test]
fn an_endpoint_is_silent_until_a_node_calls() {
    for link in both() {
        let mut rig = Rig::new(link, false);
        rig.run(60_000);
        assert!(!rig.endpoint.may_transmit(rig.now));
        assert_eq!(rig.held_back, 120);
        assert!(rig.raw.is_empty());
    }
}

#[test]
fn a_command_reaches_the_endpoint_it_names_once() {
    for link in both() {
        let mut rig = Rig::new(link, true);
        rig.run(10_000);
        rig.order(Command { target: 0xE1, code: 3, value: -5 });
        rig.order(Command { target: 0xE2, code: 9, value: 1 });
        rig.order(Command { target: 0, code: 4, value: 6 });
        rig.run(10_000);
        assert_eq!(rig.commands, vec![Command { target: 0xE1, code: 3, value: -5 }, Command { target: 0, code: 4, value: 6 }], "{link:?}");
    }
}

#[test]
fn foreign_and_damaged_units_are_ignored() {
    let mut endpoint = Endpoint::new(0xE1, Link::Nmea0183);
    for unit in [&b"$GPRMC,1*00"[..], b"$PSYNC,AAAA*00", b"", b"$PSYNC,"] {
        assert_eq!(endpoint.receive(unit, 0), None);
    }
    assert!(!endpoint.may_transmit(0));
    // Its own unit coming back does not count as hearing a node.
    let mut unit = [0u8; 80];
    let len = endpoint.beacon("x", 1, &mut unit).unwrap();
    assert_eq!(endpoint.receive(&unit[..len], 0), None);
    assert!(!endpoint.may_transmit(0));
    let mut other = Endpoint::new(0xE2, Link::Nmea0183);
    assert_eq!(other.receive(&unit[..len], 5), None);
    assert!(other.may_transmit(5) && !other.may_transmit(5 + sync_endpoint::HEARD_MS + 1));
    // A name longer than fits is cut, not refused.
    assert!(endpoint.beacon("a very long name for a small device", 1, &mut unit).is_ok());
    assert!(endpoint.measurement(Measurement { quantity: 1, instance: 0, value: 1.0 }, &mut [0u8; 10]).is_err());
}
