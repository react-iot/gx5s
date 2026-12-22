# GX5s wiring

How to wire the GX5s harness connector (U7 on the schematic).

## Harness connector

The harness connector is a **Molex Micro-Fit 3.0, 2 × 6**.

> **Warning:** always check the pin assignment before connecting. The wrong voltage on a pin may cause damage.

![GX5s harness connector pin map](assets/gx5s-harness-pinout.svg)

The view is into the socket on the board with the latch up, which is also the order of the
cable plug seen from the side the wires enter. The plug's mating face is the mirror image.

| Pin | Signal | Schematic net | Voltage | Use |
|---:|---|---|---|---|
| 1 | GND | `GND-IN` | 0 V | Supply return (vehicle ground) |
| 2 | GND | `GND` | 0 V | Ground for signals and the 5 V rail |
| 3 | INT | `INT` | 3.3 V logic | Wake input to GPIO26, high = wake; not used by the base firmware |
| 4 | CANL | `CANL` | −4 to +16 V absolute max | CAN 2.0B low |
| 5 | RX | `SAT-RX` | 3.3 V logic | UART, GPIO21 |
| 6 | SCL | `I2C-SCL` | 3.3 V logic | I2C clock, GPIO27 |
| 7 | VCC | `VCC-IN` | 9–36 V DC | Supply in |
| 8 | 5V0 | `5V0` | 5 V | The board's 5 V rail |
| 9 | ACC | `ACC` | 0–36 V | Ignition sense to GPIO34, high = on |
| 10 | CANH | `CANH` | −4 to +16 V absolute max | CAN 2.0B high |
| 11 | TX | `SAT-TX` | 3.3 V logic | UART, GPIO19 |
| 12 | SDA | `I2C-SDA` | 3.3 V logic | I2C data, GPIO14 |

Pin numbers and signals are those of the schematic symbol U7 and of the table printed on the
board beside the connector (7–12 over 1–6); the two agree.

## Electrical notes

- **VCC:** 9–36 V is the range this document has always given; the schematic shows fuse F2
  `SMD1812P110TF/33`, reverse diode D10 and TVS D5 `SMAJ36A` ahead of a TPS5430 regulator
  (recommended input 5.5–36 V, absolute maximum 40 V per its datasheet). The base firmware
  stops below 11.0 V (`GX5_VCC_CUTOFF_MV`).
- **ACC:** reaches the detection transistor through 470 kΩ (R4), with TVS D6 `SMAJ36A` to ground.
- **CANH / CANL:** SN65HVD230 transceiver (U4), absolute maximum −4 to +16 V on either wire
  per its datasheet, with a PESD2CAN protection diode (D7). There is no termination resistor
  on the board.
- **3.3 V pins** (INT, RX, TX, SCL, SDA) go straight to the ESP32: they are not 5 V tolerant
  (3.6 V absolute maximum per the ESP32 datasheet).
- **I2C** is the on-board bus, not a separate one: 10 kΩ pull-ups to 3.3 V (R7, R26) and an
  LTC4311 active terminator (U9), marked "Auto Capacitance Compensation" on the schematic.
  Addresses 0x20, 0x51 and 0x68 are taken by on-board parts.
- **5V0** is the board's 5 V rail; how much current is spare for an external device is not
  specified here.
- **RX / TX direction is not settled.** On the bench the external device's TX had to go to
  TX, pin 11 (see [ADR 0001](adr/0001-base-firmware.md), decision 14). Check with `gx5 ping` before
  relying on it.
- **Not confirmed:** that pins 1–6 are the row nearest the circuit board. It is inferred from
  the printed table. Check pin 1 or 2 against a GND pad with a meter before wiring. The wire
  colours of the supplied harness are not recorded.

## Vehicle diagnostic connectors

Which harness pin goes to which pin of the vehicle's diagnostic connector. Only four wires
are needed. Harness pins not listed stay unconnected.

> The wiring of the cable supplied in the kit is not recorded here: check it with a meter
> against these tables before relying on it.

### OBD-II (SAE J1962, 16 pin)

![OBD-II connector pin map](assets/gx5s-obd2-pinout.svg)

The view is into the vehicle's socket, with the wide row (pins 1–8) up.

| Harness pin | Signal | OBD-II pin | OBD-II name |
|---:|---|---:|---|
| 7 | VCC | 16 | Battery positive (permanent) |
| 1 | GND | 4 | Chassis ground |
| 10 | CANH | 6 | CAN high |
| 4 | CANL | 14 | CAN low |

- OBD-II pin 5 is signal ground. It may be joined to harness pin 1 as well as pin 4.
- Pin 16 is live with the ignition off, so the device is powered all the time; the firmware's
  11.0 V cutoff is what protects the vehicle battery.
- The other OBD-II pins (2, 7, 10, 15: J1850 and K-line) are not used.

### J1939 (9 pin Deutsch, SAE J1939-13)

![J1939 connector pin map](assets/gx5s-j1939-pinout.svg)

The view is the mating face of the cable plug, as drawn in PEAK-System's PCAN-Cable J1939
data sheet; the vehicle's socket is the mirror image.

| Harness pin | Signal | J1939 pin | J1939 name |
|---:|---|:---:|---|
| 7 | VCC | B | Battery positive |
| 1 | GND | A | Ground |
| 10 | CANH | C | CAN high |
| 4 | CANL | D | CAN low |

- 24 V vehicles are inside the 9–36 V supply range.
- Pin E (shield) and pins F, G, H and J differ between vehicle makers and connector types
  and are not used.
- **Not every 9 pin Deutsch socket is wired this way.** Some Caterpillar equipment has CAN
  on F and G. Check the vehicle's own documentation.
- The green (type 2) socket is for 500 kbit/s buses; the older black (type 1) socket is
  normally 250 kbit/s. Set `bitrate` in the `vehicle` profile to match the vehicle.

### Ignition (ACC, harness pin 9)

Neither connector has an ignition wire. Two choices:

- Leave pin 9 unconnected and let the firmware take ignition from the bus, for example
  `"ign":{"src":"sig","key":"rpm","min":1,"hold_s":10}` in the `vehicle` profile, with
  `"wake":"vcc"` where the port is silent until asked. See [`fw/README.md`](../fw/README.md).
- Run a separate wire from a circuit that is live only with the ignition on (0–36 V) to pin 9.

### CAN termination

The board has no termination resistor and none should be added here: the vehicle's bus is
already terminated, and the device hangs off it as a short stub.

The drawings are generated by [`tools/harness_pinout_svg.py`](../tools/harness_pinout_svg.py) and
[`tools/vehicle_connector_svgs.py`](../tools/vehicle_connector_svgs.py).
