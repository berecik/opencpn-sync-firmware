# A control panel for the shared chart

A small sealed box on the NMEA 2000 backbone with a way to move the chart
(direction keys or a joystick), a knob to zoom, a switch for "follow the
shared view", and a row of keys that sit along the edge of a screen. It needs
no network and no configuration: it talks to the nearest node through the
bus and moves the view every OpenCPN shares.

**Nothing here has been built or run on hardware.** The protocol side
(`sync-endpoint`) is tested on a host against real nodes; the circuit below
is a design from datasheets, to be checked on the bench before it goes near a
boat's bus. Part names are examples of a kind of part; prices are rough.

## What each control does

| Control | Effect | Who acts |
|---|---|---|
| Direction keys / joystick | pans the shared view | the panel itself sends the new view; all nodes that follow go there |
| Knob | zooms the shared view, four clicks to double | as above |
| Follow switch (latching, lit) | shared view or own view on the OpenCPN next to the panel | that OpenCPN's Sync plugin (the plugin keeps both views and switches between them) |
| Keys 1..6 | actions set in that OpenCPN (`Keys` in the plugin: zoom, centre on ship, follow ship, north up, day/night, or any keyboard shortcut) | that OpenCPN's Sync plugin, which can show the captions along the screen edge next to the keys (`KeyLabels`) |

"Next to the panel" means: on the same bus. A panel acts on the nodes that
hear it straight through the bus, not on nodes behind them on a network.
The panel is silent until it hears a node; one node on the bus must have its
link set to "call".

## Sealing: the cheap way to IP65 and better

The rule that keeps it cheap: **no shaft and no lever goes through the box.**

- **Knob without a shaft.** A magnetic angle sensor (AS5600 class, I2C)
  sits inside against the wall; the knob outside carries a small diametric
  magnet and turns on a pin or bearing fixed to the box. The wall stays
  closed. Detents are a matter of the knob's mechanics, or done in firmware
  (a step per so many degrees).
- **Keys instead of a joystick.** Four sealed momentary buttons in a cross
  pan the chart; held longer they could speed up. Panel-mount metal buttons
  of 12 to 19 mm with an O-ring are rated IP65 to IP67 and cost little. A
  sealed thumb joystick (hall effect, IP67) does the same more pleasantly at
  several times the price; the firmware takes either (`Inputs::joystick`).
- **Follow switch.** A latching illuminated button of the same family; its
  lamp shows the state.
- **Edge keys.** Either a membrane keypad strip (1 x 6, adhesive, sealed
  face) stuck along the bezel with its tail entering the box through a
  sealed slot, or sealed tactile switches under a silicone overlay in a
  printed bar. The strip is the cheapest and thinnest.
- **Box.** A polycarbonate or ABS enclosure rated IP65/IP66 of about
  115 x 65 x 40 mm; a clear lid if an indicator should show. A pressure
  vent keeps seals from pumping water in when the box warms and cools.
- **Bus connector.** A panel-mount NMEA 2000 Micro-C (M12, 5 pins, A-coded)
  connector, IP67 mated. The panel hangs on a drop cable like any
  instrument.

Capacitive touch through the wall would need no openings at all, but water
on the surface triggers it; not for a cockpit.

## Circuit

Microcontroller: an ESP32-C3 module (it has a CAN controller, "TWAI", so
only a transceiver is needed). An STM32 with CAN or an RP2040 with an
MCP2515 would do as well; the firmware library does not care.

```
NMEA 2000 Micro-C                      power
  pin 2  NET-S (+9..16 V) --[PTC 200 mA]--[diode]--+--[TVS 18 V]-- GND
  pin 3  NET-C (0 V) ------------------------------+-------------- GND
                                   +12 V --> buck converter --> 5 V --> module's regulator --> 3V3
  pin 4  NET-H --+
  pin 5  NET-L --+--> CAN transceiver (3.3 V type, SN65HVD230 class)
  pin 1  shield      not connected in the panel        TXD <-- GPIO6
                                                        RXD --> GPIO7
                                                        no termination resistor: the backbone has its own

I2C (GPIO4 = SDA, GPIO5 = SCL, 4.7 k pull-ups to 3V3)
  magnetic angle sensor (knob)                    address 0x36
  8-bit I/O expander (PCF8574 class) for keys     address 0x20
      P0..P5  edge keys 1..6        each key to GND, expander's weak pull-ups
      P6, P7  spare

Direct pins
  GPIO0  pan west   \
  GPIO1  pan east    |  sealed buttons to GND, internal pull-ups
  GPIO3  pan north   |  (or: GPIO0/GPIO1 as analogue inputs for a joystick's
  GPIO10 pan south  /    two axes, 3V3 across each potentiometer)
  GPIO20 follow switch (latching) to GND, internal pull-up
  GPIO21 --[330 R]--> LED in the follow switch --> GND
```

Notes:

- **Load on the bus.** The module and LED draw well under 50 mA at 12 V,
  that is 1 LEN, the smallest unit an NMEA 2000 device declares.
- **Isolation.** Certified NMEA 2000 devices isolate their electronics from
  the bus. A panel powered only from the bus in a plastic box has no second
  path to ground, so a plain transceiver is acceptable. If anything else is
  ever connected to it (USB while on the boat, an external sensor), use an
  isolated transceiver (ISO1042 class) with an isolated DC/DC converter
  instead.
- **Protection.** The fuse, diode and TVS are there because the bus supply
  on a boat sees load dumps and reversed batteries. Do not leave them out.
- **Strapping pins.** On the ESP32-C3, GPIO2, 8 and 9 decide how the chip
  boots; nothing here hangs on them.

Rough cost of parts: microcontroller module 3-5 EUR, transceiver 1-3, angle
sensor and magnet 3, six to eight sealed buttons 8-15, latching lit button
3-5, converter and protection 3, connector 5-10, box and vent 8-14, keypad
strip 3-6: about 40 to 60 EUR. An isolated transceiver adds about 5.

## Firmware

`sync-endpoint` does the protocol; what is left for the board is reading
pins and moving CAN frames:

```rust
let mut endpoint = Endpoint::new(chip_serial, Link::Nmea2000);
let mut bus = N2kDevice::new(chip_serial);          // address claim, fast packets
let mut panel = Controller::new(Feel::default());   // dead zone, speed, key edges
let mut unit = [0u8; 223];

loop {                                              // every 25 ms
    while let Some((id, data)) = can.receive() {    // extended frames only
        if let Some(received) = bus.received(id, data, now_ms) {
            endpoint.receive(received, now_ms);     // learns the shared view
        }
    }
    let inputs = Inputs {
        joystick: (east_minus_west(), south_minus_north()),   // -1.0 ..= 1.0
        knob: knob_detents_since_last_time(),
        keys: read_expander(),                                // bit 0 = key 1
        follow: follow_switch_closed(),
    };
    while !bus.busy() {
        let len = panel.update(&mut endpoint, inputs, now_ms, &mut unit)?;
        if len == 0 || !bus.send(&unit[..len]) { break; }
    }
    while let Some((id, data, len)) = bus.next_frame(now_ms) {
        can.transmit(id, &data[..len]);             // extended frame, 250 kbit/s
    }
}
```

The loop above is the one the tests run (`tests/controls.rs`), with a
simulated CAN bus and a real node on the other side. Board support (pin
setup, the CAN driver, the I2C reads) is not written yet.

## The other way: a keyboard

For keys that should operate **one** device (a tablet running OpenCPN) and
nothing else, the same box can instead be a Bluetooth or USB keyboard: the
microcontroller sends the keys OpenCPN already has shortcuts for. That needs
no plugin and no bus, but it does not move the shared view of other
screens, and whether OpenCPN on Android takes all shortcuts from an external
keyboard has to be tried on the tablet. The two can live in one firmware.
