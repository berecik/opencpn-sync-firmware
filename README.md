# opencpn-sync-firmware

Code for small devices in an OpenCPN Sync network: sensors, displays,
buttons, relays on cheap microcontrollers (Cortex-M0+ / RP2040, small STM32,
ESP32). Part of [opencpn-sync](https://github.com/berecik/opencpn-sync).

A device is an *endpoint*: it talks to the nearest node through the
instrument bus it is wired to (NMEA 2000 or NMEA 0183), publishes
measurements and obeys commands. It keeps no state of the network.

## `sync-endpoint`

The protocol side of an endpoint: `no_std`, no heap, no assumptions about
the hardware. The firmware around it owns the bus and moves the units.

    let mut endpoint = Endpoint::new(chip_serial, Link::Nmea2000);
    // whatever arrives in the tunnel PGN (130816):
    if let Some(command) = endpoint.receive(data, now_ms) { /* act on it */ }
    // once a second:
    if endpoint.may_transmit(now_ms) {
        let len = endpoint.measurement(Measurement { quantity, instance, value }, &mut unit)?;
        // send unit[..len] as PGN 130816, fast packet, broadcast, priority 6
    }

On NMEA 0183 a unit is a `$PSYNC,...*hh` sentence; add the line end.

Like the nodes, an endpoint transmits only while it hears a node on its
bus, so on every bus one node must be set to call.

## Controls

An endpoint can also be a control panel: `Endpoint::nudge` and `view_unit`
move the view all nodes share (the endpoint learns the view from the bus and
sends a new one, like any node), `Endpoint::command` sends a switch or key
to the node next to the device. `controller::Controller` turns a joystick,
a knob, keys and a switch into those, `device::N2kDevice` is the NMEA 2000
side (address claim, fast packets), shared with the daemon through
`sync-proto`. A design for a sealed panel is in
[docs/control-panel.md](docs/control-panel.md).

## Status

The crate is tested on a host against a real node from
[opencpn-sync-core](https://github.com/berecik/opencpn-sync-core) and builds
for `thumbv6m-none-eabi`. **Nothing here has run on a microcontroller yet**:
there is no board support and no CAN or UART driver, the control panel is a
design on paper, and the registry of measured quantities is not defined.

## Tests

    cargo test
    cargo build -p sync-endpoint --release --target thumbv6m-none-eabi

## Licence

GPL-2.0-or-later.
