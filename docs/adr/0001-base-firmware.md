# ADR 0001 — GX5s base firmware

Status: accepted (2026-11-15)

## Decisions

1. **ESP-IDF 6.x**, plain C, no managed components. Project lives in `fw/`, split into
   ESP-IDF components (decision 11).
2. **Event driven.** One `GX5_EVENT` base on the default `esp_event` loop. ISRs and
   `esp_timer` callbacks only post events; all state lives in one handler
   (`fw/main/main.c:on_event`), so no locks there. The modem owns one task (blocking AT I/O).
3. **MQTT via the modem's own stack** (Quectel BG96 `AT+QMT*`), not PPP + esp-mqtt.
   TLS is done by the modem (`AT+QSSLCFG`); the CA cert lives on the modem filesystem.
4. **Pin map** (`gx5_core/include/gx5.h`):
   modem UART ESP TX 23 / RX 22, `EXT-PWR` GPIO13 **active low**,
   CAN enable GPIO0, SD CS 18 / CLK 5, expander LED-SVR P12, LED-IG P14, LED-PWR
   P15, CHRG-EN P05. The UART pins, `EXT-PWR` pin and polarity, and CAN enable are
   menuconfig options.
   Bench (2026-11-15): with these defaults the BG96 answers AT and registers, so the
   UART direction is right. `EXT-PWR` is **not** a modem rail: it enables the
   36V->5V buck (TPS5430 via Q2; schematic v210620 sheet 2). Low = the board runs from
   the vehicle supply, high = it runs from the LiPo (or USB). `3V3-PSM` (GPIO15) is the
   3V3 buck-boost's power-save pin (TPS63001 PS/SYNC), not a rail switch. The modem,
   IMU, expander and RTC all hang off 3V3, so they stay powered from the LiPo.
   Both pins measured on the bench (decision 12). `docs/gx5s-board-spec.md` still shows SD CS 5 / CLK 18.
5. **Power states**

   | State | MCU | Modem | Entered when | Wake |
   |---|---|---|---|---|
   | RUN | 80 MHz + auto light sleep | MQTT connected | ignition on | — |
   | LINGER | same | MQTT connected | ignition off / timer or RI wake | — |
   | SLEEP | deep sleep | registered, `QSCLK=1`, GNSS off | linger or connect timeout expired | ignition wire or CAN traffic (ext0), RI or motion (ext1), heartbeat timer |
   | HIBERNATE | deep sleep | radio off (`CFUN=0`), `QSCLK=1`, GNSS off | as SLEEP, when the `psm` setting is `hibernate` | ignition wire or CAN traffic (ext0), motion (ext1), heartbeat timer |
   | PROTECT | deep sleep | radio off (`CFUN=0`), `QSCLK=1`, GNSS off | supply below cutoff | ignition (only if off), recheck timer |

   In all sleep states the regulator is in power-save mode, the charger is off and
   the harness feed is off, so the board lives on its LiPo and draws ~0.15 mA from
   the vehicle (11.4 mA with feed and normal mode left on). The feed stays on
   (6.6 mA) only when the LiPo is below the `bat_min_mv` setting or missing: with neither
   supply the MCU would brown out, the buck enable would float back on and the board
   would reboot in a loop. Bench 2026-11-15: a modem URC (RI pulse) woke the board
   from SLEEP (`wake=modem`) and the modem answered at once. The battery-sense divider alone (R8 1K + R5 1.2K across the LiPo,
   schematic sheet 2) takes ~1.9 mA from it at all times. Both ADC readings go
   through the chip's factory calibration (eFuse Vref).

   **The modem card decides the sleep current (bench 2026-11-19 to 21).**
   - *No power-down.* The BG96 Mini PCIe card has no power-key pin and holds the module's
     power key low itself. After `AT+QPOWD` (`POWERED DOWN`) or a PSM entry
     (`PSM POWER DOWN`) it boots again about 6 s later, with only 3.3 V, UART and reset
     attached, whatever the host does with UART TX/RX, `PERST#` or DTR. Measured at 3.3 V:
     the current goes from idle straight to boot current (~70 mA), never down. So the
     firmware never sends `QPOWD`, and sends `AT+CPSMS=0` at every modem start: a stored
     PSM setting makes the card restart in a loop (every 129 s with no service).
   - *Sleep needs the card's USB-detect link removed.* On the card the module's `USB_VBUS`
     is tied to 3.3 V, so the module always sees USB attached and never reaches real
     sleep: 36 mA awake and 31 mA "asleep" at 3.3 V (radio off, GNSS off, `QSCLK=1`, DTR
     high). `AT+QCFGEXT="disusb",1` and `"usb/psm",1` change nothing. With the link
     resistor removed (underside, beside the SIM holder, under module pins 8-10) the same
     card draws 13.8 mA awake and under 1 mA asleep.
   - *Board asleep at 12 V, feed on, no LiPo:* unmodified card 20.5 mA; modified card
     8.5 mA; no card 6.4 mA. Registered sleep (SLEEP) and radio-off sleep (HIBERNATE)
     cost the same on an unmodified card. For comparison the GX5sV2 build of 2022-10
     slept at 42.8 mA on the same board.
   - *The rest is the 5 V buck.* The TPS5430 draws 2 mA (typ, 4.4 max) before it switches
     and has no light-load mode; with the feed off the harness draws 0.15 mA.
   - Before the radio-off sleep the firmware sets `AT+QCFG="ledmode",1`: in the default
     mode the net LED flashes every 2 s all through the sleep.
   - Debug mode logs every modem command and reply (credentials cut).
   - **One image for every board.** `bat_min_mv`, `hib_mv` and `psm` (`sleep` or `hibernate`) are device settings
     (`{"set":{...}}`, NVS keys `batmin`, `hibmv`, `psm`). A LiPo below `hib_mv` (default 3800) at
     sleep forces hibernate, to spare the vehicle battery (2026-11-27; car LiPo fell 3494 -> 3301 mV
     in six hours of SLEEP with the feed threshold at 3500), like the calibration, debug mode and the
     vehicle profile; `GX5_BAT_MIN_MV` and `GX5_HIBERNATE` are only their defaults. Before
     2026-11-26 the bench and the car needed separate builds, which OTA cannot serve
     under one version number. `GX5_MODEM_AT_LOG` is gone: debug mode does the same.

6. **Never drain the supply.** `VCC < GX5_VCC_CUTOFF_MV` for 3 consecutive samples
   (or once, on a wake with ignition off) forces PROTECT. Leaving PROTECT needs
   `cutoff + GX5_VCC_HYST_MV`. With ignition off, the awake window is always bounded
   (`GX5_CONNECT_TIMEOUT_S`, `GX5_LINGER_S`). A reading below `GX5_VCC_ABSENT_MV`
   means no harness supply (USB / LiPo bench power) and disables protection.
   The cutoff defaults to 11.0 V, as in GX5sV2 (`vccLow = 11`). It was 11.8 V until
   the soak of 2026-11-17: with the hat measuring 12.1 V the board read 11.5 V while
   the LiPo charged (~340 mA) and went to PROTECT with ignition on, then stayed there
   30 minutes because 12.09 V was under cutoff + hysteresis. Where the ~0.6 V goes is
   not found yet; until it is, the cutoff acts that much early whenever the charger runs.
   The same run showed the charger switching every 5 s tick (on: reading under the
   cutoff; off: reading back above it), so it now stops below the cutoff and starts
   again only above cutoff + hysteresis. Not yet run on hardware.
   The LiPo is measured only with the charger off: charging lifted the reading by
   ~0.4 V in that run (3787 mV at wake, 4167 mV seconds later), and the "keep the
   feed on" decision before sleep was made on the lifted value. Before sleep the
   charger is now stopped first (200 ms to settle, not measured); telemetry `bat_mv`
   is the last charger-off reading. Awake and charging, the charger pauses for the
   same 200 ms every 300 s (`BAT_SAMPLE_S`) to refresh it, except during an update:
   in the car (2026-12-06) `bat_mv` stayed at one value for a whole trip. Not yet run
   on hardware; the pause is the condition that silenced the modem below.
   The reading the feed decision is made on is taken after the last publish, so it was
   never reported: telemetry after a wake now carries it as `slp_bat` with the decision
   as `feed` (0.2.8). In the car (2026-12-06/07, hibernate, `bat_min_mv` 3500) `bat_mv`
   at wake fell to 3367 mV and the cause could not be read from the log.
   **Parked top-up (0.2.9, 2026-12-08).** The first `slp_bat` from the car was 3520 mV
   with `feed` 0, and 3362 mV at the wake 54 minutes later: the reading hovers at the
   threshold, so the LiPo (1100 mAh) stays almost empty. Asleep it supplies ~38 mA
   (unmodified modem card), a day parked is ~870 mAh, and the TP4056 (R27 2K on PROG,
   schematic sheet 5: ~580 mA by its datasheet table, not measured) needs ~1.5 h awake
   to put that back; a 27 minute drive raised it 3362 -> 3657 mV. So with the feed on
   for the sleep (`bat_min_mv` above the LiPo, e.g. 5000) the charger now stays on
   too while the LiPo reads below 4100 mV (`BAT_TOPUP_MV`), the supply is above
   cutoff + hysteresis and the board is below 45 C (`BAT_TOPUP_MAX_DC`; the TP4056
   TEMP pin is not wired). Each wake decides again; telemetry reports it as `slp_chg`.
   The expander init at boot stops the charger before the supply is read for PROTECT.
   Not checked: the supply-rise wake (`wake":"vcc"`) when the charge current tapers.
   The charger stops only after the modem is parked: stopped before the last publish,
   with the LiPo at 3.4 V, the modem went silent (`AT+QMTPUB -> no response`, then
   `modem park timed out`; bench 2026-11-18). The same bench showed the supply reading
   0.8-1.0 V under the hat (11.2-11.4 V against 12.2 V) while charging a flat LiPo.
7. **Light sleep while online** needs the modem to announce URCs on RI
   (`urc/ri/other` pulse + `urc/delay`), since UART bytes are lost in light sleep and
   ESP32 UART wake only works on IO_MUX pins. `GX5_LIGHT_SLEEP=n` turns it off.
   Every modem command holds the no-light-sleep lock for its whole exchange (in `at()`
   itself, not in the callers). Bench 2026-11-17: the announcement sent right after
   connecting ran without the lock; with ignition off (CAN is off, so nothing else holds
   one) the MCU slept between the modem's `OK` and its `+QMTPUB:`, lost that reply and
   every incoming message, declared the link dead and reconnected, which the broker
   logged as "Duplicate Client ID". With ignition on, CAN's lock hid it.
   **Deep sleep (0.2.10):** an RI wake used to lose its reason: the URC text follows the
   120 ms pulse while the MCU is still booting. This BG96 has no `urc/cache` (ERROR, car
   2026-12-12), so for a registered sleep the pulse is set to 2 s (`RI_SLEEP_MS`); with
   `urc/delay` the text then comes ~2.6 s after the pulse starts (measured on `+QMTPUB:`).
   A boot with `wake":"modem"` reads the UART before sending anything and reports
   `{"ev":"modem-wake","urc":…}`. First real one (car 2026-12-14 10:26): `"urc":"none"`,
   after an earlier RI wake that spent 180 s without a network and whose text was lost
   with the RAM. **0.2.11:** each entry is `<unix time> <urc or none>; +CEREG: ..;
   +QNWINFO: ..; +QCSQ: ..`, asked before `bringup()` changes anything, and kept in RTC
   memory so a wake that never connects reports on the next connection (entries joined
   by ` | `, 240 bytes). Cause of these wakes still not known.
8. **Provisioning.** The broker is not compiled in. Firmware carries only a
   *bootstrap* broker (menuconfig; default `mqtt.reactiot.com.au:1883`, no TLS, so the
   provisioning message and the credentials in it travel unencrypted). Selection each connect: candidate > stored (NVS
   `gx5/broker`) > bootstrap.
   - Device id = factory MAC with the last byte + 3, as `AA:BB:CC:DD:EE:FF`, printed in a startup banner.
     The modem's IMEI is logged once a boot (`modem imei …`, 0.2.15), before the SIM check: raw
     modem commands need a broker connection, which a board without a SIM never gets.
   - Bootstrap connects anonymously (no username/password), client id = device id, so
     no credential ships in the firmware. Credentials arrive with the broker message.
   - No stored broker: connect to bootstrap, publish `discovery/<id>`
     (`{"id","fw","reason":"unprovisioned"}`), status `provisioning`.
   - Topics: the device publishes under `device/<id>/<location>/` (`status/connected`,
     `telemetry`, `event`, `can`, `ext`) and takes commands on `device/<id>` and
     `location/<location>` (all devices at a location). The location id is `0000`
     until provisioning sets `config.location` (1-9 of `A-Z a-z 0-9 _ -`, NVS
     `gx5/loc`); a change reconnects so the last will and subscription follow. The
     retained status under the old location is not cleared. There is no site id in
     the topics: provisioning decides which broker a device belongs to.
   - Backend answers on `device/<id>` with one provisioning message:
     `{"provision":{"pop":"<PIN>","broker":{"host","port","user","pass","tls"},"config":{"location":"0001","vehicle":{..}}}}`.
     `pop` is a proof-of-possession PIN in the style of ESP BLE provisioning: the last
     three bytes of the device id as one decimal number, 8 digits
     (`C4:DD:57:E0:9F:AF` -> `14720943`); it is also printed in the startup banner.
     A wrong or missing PIN, or a bare `{"broker":..}`, changes nothing and publishes
     `event` `provision-rejected`. `config` is applied first (today: `location` and
     one vehicle-profile message), then the broker is tried at once and stored **only if the connection
     succeeds**; otherwise the device returns to the broker it came from and
     publishes `event` `broker-change-failed`. Messages may be up to 511 bytes.
   - The same message on the production broker re-provisions.
   - **Login on the bootstrap broker itself** (the `mqtt.reactiot.com.au` broker,
     2026-11-16). That broker lets an anonymous device use `discovery/<id>` and nothing
     else, so on the bootstrap broker the firmware sets no last will, subscribes only
     `discovery/<id>`, publishes nothing but the announcement
     (`{"id","hw","fw","reason"}`, repeated on every telemetry tick) and drops the rest.
     The answer comes on the same topic:
     `{"cmd":"config","location":"0001","user":"<id>","pass":"<secret>"}`. Location,
     user and password are all required; a `site` is ignored (no site id in the topics).
     The device keeps host, port and TLS of the bootstrap broker, tries the login at
     once and stores it only if it connects. No PIN: the broker only lets the owner of
     a client id read `discovery/<id>`, and the client id is self-asserted, so anyone
     connecting as a device's id could read its secret. Bench 2026-11-16: the anonymous connect and the
     `discovery/<id>` subscription work (`MQTT connected … (bootstrap)`). Switching the
     will off needs two steps (set it with QoS 0 / no retain, then off): switched off
     alone, the broker dropped the CONNECT unanswered. Bench 2026-11-17 (ignition off):
     the board announced, took the login, disconnected, connected with it
     (`MQTT connected to mqtt.reactiot.com.au`, no `(bootstrap)`) and after a reset
     connected with the stored login directly. Two faults had to go first:
     - A reconnect with a session still open (the login arriving is one) must send
       `AT+QMTDISC` **before** `bringup()`, which resets the data context
       (`AT+QIDEACT`). After the reset the modem answers DISC with ERROR, never finishes
       `AT+QMTCLOSE`, and refuses the next open with `+QMTOPEN: 0,2` (client identifier
       occupied); the login was then dropped as "new broker unreachable".
     - DISC waits 15 s for `+QMTDISC:`, not 5 s. Once the 5 s wait gave up at sleep time
       and the board woke again 2 s later with `wake=modem`. Confirmations measured
       since: 1.4 to 2.3 s.
   - The PIN is derived from the id the device announces, so it stops mistakes
     (provisioning the wrong unit), not an attacker who can read `discovery/#`.
   - `GX5_PROVISION_AFTER_FAILS` consecutive failures to reach the stored broker
     (network up) send the device to bootstrap once (`reason":"broker-unreachable"`),
     then the stored broker gets another round. The stored broker is never erased.
   - Factory reset: five resets in a row (reset button or power cycle), each within
     about 5 s of the previous boot, erase NVS (broker, CAN configuration) and the
     offline queue; the power LED blinks five times and the device starts
     unprovisioned. The count lives in NVS and only real power-on resets add to it
     (not deep-sleep wakes, crashes, watchdogs or brownouts).
   - Trust: authorisation is enforced by the broker, not the firmware. Broker
     permission controls restrict publishing to a device's command topics to the
     permitted controller; other users on the account cannot send commands. The
     firmware therefore acts on any command message it receives (no message signing),
     and TLS (seclevel >= 1) authenticates the broker.
9. **Peripherals** (`gx5_io`, `gx5_store`, GNSS in `gx5_modem`). Each is optional at build time (menuconfig) and at
   runtime: a device that does not answer is logged once and skipped.
   - **TCA9555**: LEDs, charger enable (only from a healthy supply, and never in
     deep sleep: the charger alone drew ~200 mA at 12 V on the bench), `APS-RST`
     released, `BAT-CHRG` read for telemetry. `GSM-SLP` is the modem's DTR (mPCIe
     pin 31): held low while awake, driven high before deep sleep so the modem can
     sleep (`QSCLK=1`). Left floating it is pulled high, the modem stops answering AT
     and every wake had to reset it.
   - **MPU-6050**: acceleration (`acc`, mg) and board temperature (`temp`, degC) in
     every telemetry message, rotation rate (`gyro`, deg/s) while ignition is on (the
     gyro is in standby otherwise); one sample per message. Motion interrupt (accel on, gyro standby, high-pass HOLD, latched
     active-high INT) wakes SLEEP via ext1; confirmed on the bench 2026-11-15 by
     knocking the board twice (`wake=motion` both times at threshold 40, no wake in
     200 quiet seconds between). The IMU stays powered in both sleep
     states (the regulator only changes mode). Latched INT on the GPIO12 strap is a known risk on
     modules without the flash-voltage eFuse (see `GX5_MOTION_WAKE` help).
   - **PCF8563**: sets the system clock at boot if valid; rewritten from network
     time (`AT+CCLK?`, `AT+CTZU=1`) each time the network comes up (no broker needed). Telemetry `ts` is 0 until then.
     GPS time does the same on every fix (host-tested only: no fix on the bench).
     With `CTZU=1` the modem clock is UTC and the zone suffix is not applied (bench:
     `19:21:05+32` at 19:21:04 UTC in a UTC+8 zone). Bench 2026-11-16: the Pi sets
     the RTC 400 days back with the board in reset; it boots with that time
     (`test_rtc_sets_clock`), then network time corrects the RTC with no broker
     (`test_network_time_sets_rtc`).
   - **CAN**: see §10.
   - **SD NAND**: offline telemetry queue (`/sd/queue.txt` + offset file). Powered
     and mounted per operation. GPIO2 supplies the NAND directly, so it is driven at
     maximum strength; at the default the card mounts but writes time out (bench 2026-11-15). Replayed 10 lines per telemetry tick once on the
     production broker; at-most-once after hand-over to the modem queue.
   - **GNSS** (modem, runs alongside LTE): `AT+QGPSLOC=2` on every bring-up and
     after each telemetry publish; the last fix (`lat`/`lon`/`kmh`/`cog` course/`sat` satellites) goes into all
     telemetry, live and offline, so it can be up to one interval old. Stopped
     (`QGPSEND`) before SLEEP. The log shows operator, cell and signal
     (`AT+COPS?`, `AT+QNWINFO`, `AT+QCSQ`) on every bring-up.
10. **CAN and the vehicle profile** (`gx5_can`, protocol logic in
    `gx5_proto/canproto.h`). Plain C with fixed-size state (no heap).
    - Modes: `off`, `listen` (never drives the bus), `obd2`, `j1939`. The active modes
      acknowledge and transmit on the vehicle bus. The TWAI driver holds a
      no-light-sleep lock while enabled.
    - **Profile** (NVS `gx5/veh`, about 2 kB; revised 2026-11-24 for OBD-II installs,
      which have no ACC wire). Four messages, over MQTT or the USB console:
      `{"vehicle":..}` name, bitrate, ignition rule; `{"pid":..}` a library of 32 raw
      request frames; `{"sig":..}` 48 numbers decoded on the device from the answers,
      with the field names of the OBDb signal sets (`bix`, `len`, `mul`, `div`, `add`,
      `sign`, `blsb`) so a backend can convert those files mechanically;
      `{"can":{"state":..}}` a mode and a list of (library entry, interval) per state.
    - **Three states**: `pre` (awake, ignition not seen since the wake), `on`, `off`
      (awake after ignition off). As shipped `on` listens and the other two keep the bus
      off, which is the behaviour before the profile existed.
    - **Ignition source**: `acc` the wire (default), `vcc` supply voltage with two
      thresholds, `sig` a decoded signal (answered, or at least `min`), `frame` a byte
      of a broadcast frame (GX5sV2's Kia rule: 0x541 byte 0 = 0x03). `sig` and `frame`
      turn off when not seen for `hold_s`. This replaces the earlier decision to leave
      CAN ignition out: it needs the device awake before ignition, so the window is
      bounded (`pre_s`, then the normal connect and linger limits) and decision 6 still
      cuts everything off on a low supply.
    - **Wake on CAN traffic**, as GX5sV2 did it: the SN65HVD230 passes the bus through
      in standby and CAN-RX (GPIO32) low wakes the chip on ext0. The ESP32's ext1 only
      does "any high", so CAN-RX cannot join motion and RI there: a profile has either
      the ACC wire or CAN traffic on ext0, chosen by the ignition source. Not armed when
      the bus is busy at the moment of sleeping, nor after three CAN wakes in a row that
      did not lead to ignition (until another wake cause); motion and the heartbeat remain.
    - **VIN**: the profile names the library request that returns it (`vin_pid`). An
      RTC-memory flag is lost with power, so at the first ignition on after a power
      loss the request is sent every 10 s until answered; the VIN is kept in NVS
      (`gx5/vin`) and reported with the previous one as an `event`.
    - **Debug mode** (`{"debug":true}`, NVS `gx5/dbg`, `GX5_DBG()` in `gx5.h`): a
      runtime switch rather than a build, because the vehicle is where it is needed.
      Covers CAN traffic (one frame per id every 5 s), ignition decisions, supply
      samples, wake sources and the modem command log.
    - OBD-II: ISO-TP single/first/consecutive frames with flow control, 16-bit PIDs
      for service 0x22, gateway addressing on 0x6xx ids, one request at a time
      (next after completion or 300 ms). Negative responses are dropped.
    - J1939: address claim as 0xF8 (at start and on request), TP.BAM and TP RTS/CTS
      assembly with end-of-message ACK, optional "library PGNs only" filter.
    - Latest value per (ECU, service, PID) or (PGN, source); only changes are
      published to `device/<id>/<location>/can`: decoded signals as
      `{"sig":{"rpm":1726}}`, answers without a signal as text
      (`7E8 01 0C 1AF8`, `FEEE 00 8C7D..`) inside a JSON array. Limits: 40 values,
      128 bytes each (longer responses truncated), 4 concurrent multi-frame messages.
    - **Wake on a supply rise** (`"wake":"vcc"`, `main/ulp/vcc.S`), for OBD-II ports that
      carry no traffic unless asked (a 2021 Kia Cerato: nothing in listen mode, and the
      device slept through an engine start). The ULP coprocessor averages 8 ADC readings
      of the VCC divider four times a second, follows the lowest value of the sleep and
      wakes the chip after three readings `GX5_VCC_WAKE_MV` above it (first version;
      see the follower below). On the ESP32 the
      ULP wake and ext0 exclude each other ("Conflicting wake-up trigger: ext0"), so
      this replaces the CAN wake for that profile, as it did in GX5sV2. First engine
      start in the car: asleep at 726 counts, lowest 608 (cranking), woke at 699,
      ignition on 0.25 s after boot. That fired on the recovery from the cranking
      dip, so any load dip in a parked car could wake it, and the reading also climbs
      about 40 mV per degC as the board cools. The base is therefore a slow follower:
      down one count a second, up one count every 30 s, first reading of the sleep as
      the start. Only a sustained rise wakes; in this car the alternator added 0.8 V
      about 13 s after the start. Not yet re-tested in the car in this form.
    - OBD requests (11-bit ids) are sent 8 bytes long, zero padded: the Cerato ignored
      3-byte requests that the bench simulator accepted.
    - **Ignition and trip events**: `ign-on` at once, `trip-start` 6 s later with the
      profile's trip signals (odometer, fuel, run time), `ign-off` and `trip-end` with
      their last good values and the trip length. Events wait in RAM (four) for the
      broker, because a wake's first seconds are offline, and join the stored telemetry
      if the device sleeps first. A signal's `null` value ("no value", OBDb's nullmax)
      is dropped: the Cerato's fuel level reads 127.5 L with ignition off.
    - A state change keeps the CAN node when the mode does not change; restarting it
      cut off a multi-frame answer and delayed the first odometer by 30 s.
    - Not done yet: reading the
      profile back, decoding broadcast frames, signals on gateway-addressed (0x6xx)
      requests, Tesla decoder, ALDL (GM serial), CANopen.
11. **Component layout** (`fw/components/`). One component per piece of hardware or
    concern, each with its own public header, `Kconfig` menu and declared dependencies.

    | Component | Owns | Depends on |
    |---|---|---|
    | `gx5_core` | board description (pins, expander map, pin Kconfig), the `GX5_EVENT` bus | esp_event |
    | `gx5_proto` | header-only parsing and CAN protocol logic; no ESP-IDF, host-tested | — |
    | `gx5_modem` | BG96 AT engine, MQTT, broker provisioning, GNSS | core, proto |
    | `gx5_io` | TCA9555, MPU-6050, PCF8563 | core, proto |
    | `gx5_store` | SD NAND offline queue | core |
    | `gx5_can` | TWAI driver, request scheduler, CAN config | core, proto |
    | `gx5_ext` | external UART on the harness (SAT-TX / SAT-RX), line based | core |
    | `main` | the application: power states, ignition, supply protection, telemetry | all |

    Rules: hardware components never include each other. They talk to the
    application through `GX5_EVENT` (e.g. `gx5_modem` posts `GX5_EV_TIME`, `main`
    sets the RTC) or through callbacks the application passes in
    (`gx5_can_publish(send)`, `gx5_store_drain(max, send)`). Only `main` wires
    them together, and only `main` initialises shared services (NVS, event loop,
    GPIO ISR service, rails). A feature switched off in menuconfig keeps its API as
    no-op stubs, so `main` has no `#ifdef` per feature. `MINIMAL_BUILD` compiles
    only what these components require.

12. **Bench tests** (`fw/test/bench/`). A Raspberry Pi 4 (`can-workbench`) with the
    "rPI CAN Device Tester" hat switches the device's VCC (GPIO4) and ACC (GPIO17),
    measures its supply (INA219 at 0x40, 0.1 ohm shunt) and talks CAN (MCP25625 on
    SPI0, 16 MHz, INT GPIO25, reset GPIO24). ESP32 Workbench on the Pi bridges the
    USB console over RFC2217 (`:4001`) for flashing and for the tests. `setup-pi.sh`
    sets the Pi up once; `test_bench.py` (pytest) checks supply reading, ignition,
    CAN receive, the bounded awake window, sleep current and wake on ignition.
    `ecu_sim.py` plays an engine ECU on the Pi's `can0` (OBD-II service 01 / 09 / 22
    with ISO-TP, J1939 requests, broadcasts, TP RTS/CTS and BAM) so `obd2` and `j1939`
    modes can be exercised without a vehicle; its logic is self-checked
    (`ecu_sim.py check`), but it has not yet been run against a board.
    Bench results 2026-11-15: a plain divider formula read ~10 % high (13.2-13.6 V at
    12.14 V). The ADC node is a 100K/10K divider loaded by the VCC-detect transistor
    Q4; `gx5_vcc_node_to_mv` now models that circuit from the eFuse-calibrated ADC
    voltage, with Q4's Vbe as the per-board calibration (`GX5_VCC_VBE_MV`, 605 mV
    fitted to one board at one voltage). Not verified: other voltages, other boards,
    (temperature: see below);
    Temperature, 2026-11-24: in a car the reading went from 12.1 V (calibrated at about
    48 degC) to 13.2 V parked at 31 degC. Soak data at a constant 12.15 V (118 readings,
    IMU 30 to 40 degC) gave -60 mV/degC, i.e. 2.8 mV/degC of Vbe. Readings are now
    corrected with the IMU temperature (`gx5_vbe_at`, `GX5_VCC_VBE_TC_UV`), the stored
    Vbe is the 25 degC value (NVS `vbe25`, default 631) and the boot-time PROTECT check
    re-reads the supply once the IMU is up. Replayed over the same soak data the error
    spread fell from 190 to 64 mV (worst -220 / +188). Not yet run on hardware, and
    nothing measured below 30 or above 49 degC;
    SLEEP draws 0.15 mA from the harness (USB attached, so
    the LiPo's share is not measured).

13. **Driving events** (`gx5_proto/motion.h`, sampled by `gx5_io`). While ignition is
    on the IMU is read at 50 Hz and gyro + accelerometer are fused:
    - Calibration at every ignition on: one quiet second gives gravity ("up", and the
      accelerometer offset) and the gyro bias, so the board can be mounted any way up.
    - Gravity is rotated by the gyro each sample and pulled slowly back to the
      accelerometer, so hills and pitch under braking do not look like acceleration.
    - Turns: yaw rate (gyro about "up") plus horizontal acceleration; left or right
      from the yaw sign.
    - Accelerating and braking need "forward". It is learned from turns (the car
      accelerates toward the inside of a turn, which gives "left"; forward =
      left x up) and kept in RTC memory. Until learned, a straight-line event is
      reported as `harsh`.
    - Events (`accel`, `brake`, `left`, `right`, `harsh`) must last 0.3 s and exceed
      `GX5_HARSH_ACCEL_MG` / `_BRAKE_MG` / `_TURN_MG` (300 / 400 / 400). They are logged
      and published to `device/<id>/<location>/event` as `{"ts","ev","mg"}`; not queued offline.
    - Every turn (2026-11-24): an 11 minute drive gave one event, because only harsh
      ones were reported. The yaw rate is now summed while it exceeds 12 deg/s; when the
      turn ends (0.5 s straight, or turning the other way) and the change of heading is
      at least `GX5_TURN_DEG` (30), `turn-left` / `turn-right` is published with `deg`,
      peak `mg` and a position the modem is asked for just before sending
      (`gx5_mqtt_publish_fix`), so the track follows corners between the once-a-minute
      telemetry. Bends slower than 12 deg/s are not seen, the position is where the
      turn ended, and turn events are dropped while offline. Not yet driven.
    - **Track (0.2.11).** One fix a minute (telemetry) drew paths that cut every corner, and
      that fix was the one read after the previous telemetry, so up to a minute old. With
      ignition on the modem task now reads a fix every 2 s and keeps it when the heading
      changed 15°, 200 m passed or 30 s went by (`track.h`, host-tested in
      `fw/test/test_track.c`); kept points go out in batches on `track`. Thresholds are
      guesses, not tuned on a drive yet. `GX5_PUB_MAX` 256 -> 320: 0.2.9's `slp_chg` left
      no room for the position in driving telemetry (car 2026-12-12: 3 of 19 fixes).
    - **First drive on 0.2.11 (car 2026-12-15, 13 min, 7.3 km):** 74 positions (53 track
      points, typical gap 9 s, longest 35 s) against 9 and 22 on the same route before.
      While the receiver settled after a cold start it reported 5-24 km/h parked; two such
      points went out. **0.2.12:** a fix with HDOP >= 4 or fewer than 4 satellites is
      refused in `gx5_fix_json` (thresholds from that drive's 342 fixes, see `parse.h`).
    - **Turns from the GPS course (0.2.13).** The gyro event carries the position where the
      turn ended, misses bends under 12 deg/s and reads low. With the 2 s fixes the course
      is summed while it changes at least 4 deg/s one way (`gx5_turn_step`, `track.h`); the
      event goes out 1-3 s after the turn with time, position and speed at its start, and
      `dur_s` in place of `mg`. Below 8 km/h the course is noise, so the gyro event is still
      sent when no moving fix came in the last 6 s (car parks, tunnels, cold start).
      Replayed over the car's 2026-12-15 recording (68 min): 26 GPS turns of 30 degrees or
      more; of the gyro's 22, 19 are among them, 2 went to the fallback and 1 fell at the
      end of the recording. The rate threshold was chosen on the same recording (2 to 6
      deg/s find the same 22 turns).
      **Driven 2026-12-18 (two trips, the second recorded, 59 min):** all 16 gyro turns
      were covered, 15 by a GPS event and 1 by the fallback (no fix, 1 satellite); none was
      reported twice. Typical delay after the turn 4 s. Two faults, fixed in **0.2.14**:
      braking straight to a stop, one fix had its course flipped (96 -> 289 -> 114) and a
      184 degree turn was reported, so a change over 70 deg/s (`GX5_TURN_MAX_DPS`) now
      counts as a bad fix (fastest real one: 61 deg/s, one case each side); and a turn
      followed by refused fixes waited 62 s for ignition off, so a poll without a fix now
      counts as standing. The same recording is the first time the HDOP / satellite filter
      refused fixes on the board (6, all 1 satellite, 14:17:57-14:18:08). 0.2.14 not driven.
    - Host-tested with a simulated drive (`fw/test/test_motion.c`). On the bench only
      calibration and "no false events at rest" are checked: nothing has been driven.

14. **External UART** (`gx5_ext`, harness SAT-TX GPIO19 / SAT-RX GPIO21, 9600 baud by
    default). Line based and device-agnostic: every received line is logged and
    published to `device/<id>/<location>/ext`; the command `{"ext":"text"}` sends a line. The
    line `gx5 ping` is answered with `gx5 pong <id>` so wiring can be checked without a
    broker. Bench 2026-11-15: works both ways against the Pi hat's serial header, but
    only with TX and RX swapped (`GX5_EXT_TX_GPIO=21`, `GX5_EXT_RX_GPIO=19`): the hat's
    TX arrives on the pin named SAT-TX. Whether the hat cable is uncrossed or the pin
    names are from the external device's side is not settled; defaults follow the names.
    Bytes arriving during automatic light sleep are lost.
15. **External I2C.** The harness I2C pins are the on-board bus (GPIO27/14), so there
    is no separate interface. At power-on the firmware scans the bus and logs every
    address that answers. The bench hat's INA219 (0x40) reaches the bus through the
    harness wiring and serves as the external test device. No driver for any
    particular external sensor yet. The Pi is a second master on that bus during
    bench runs and nothing prevents collisions. Soak 2026-11-16 (the Pi reading the
    INA219 11 times a second): 3 of 5 wakes had an `I2C hardware timeout` that dropped
    the IMU or the RTC for that wake; cause not proven (one coincided with an I2C error
    on the Pi). Each transfer is now tried three times before a device is dropped.

16. **OTA** (`gx5_modem`). Flash (16 MB): `nvs` 20 K, `otadata`, two app slots of 4 MB and
    a 7.9 MB `storage` data partition, unused today (`fw/partitions.csv`). The table
    cannot be changed by OTA, so the whole flash is laid out now; the image is ~420 K. `{"cmd":"ota","version":"1.4.2"}` (no version = `latest`) makes the modem
    GET `<GX5_OTA_URL>/fw/<hardware id>-<version>.bin?id=<id>&v=<running>` into its
    own file system (`AT+QHTTPGET`, `AT+QHTTPREADFILE`); the image is then pulled
    across in 1 KB pieces (`AT+QFREAD`), written to the other slot, checked
    (`esp_ota_end`) and booted. Pulling instead of streaming keeps the UART from
    overrunning while flash is written. The result goes to `event`
    (`{"ev":"ota","version","result"}`); the device stays awake until it is done.
    Revised 2026-11-24 so the command can be a **retained message** (delivered on every
    connect, i.e. at the next wake of a sleeping device):
    - The firmware has a version (`fw/version.txt`, 0.2.0; before it was the git hash).
      A request for the running version is ignored, so the retained command stops by
      itself after the update. `latest` can never match: do not retain it.
    - Never with ignition on. The request waits for ignition off; ignition coming on
      cancels an update that has not restarted yet (`gx5_ota_cancel`; the modem's
      download in progress still runs to its end, and nothing else is published
      meanwhile) and that try is not counted. Not with the supply under the cutoff.
    - Three tries per version (NVS `otav` / `otan`), then it is ignored until another
      version is asked for: a missing image or a bad link must not cost a download on
      every hourly wake.
    - Rollback (`BOOTLOADER_APP_ROLLBACK_ENABLE`): a new image is on trial until it has
      connected to a broker, then it publishes `{"ev":"ota","result":"confirmed"}`. A
      crash or power cycle before that boots the previous image (bootloader). Going to
      sleep without it also goes back, done by the application: with
      `BOOTLOADER_SKIP_VALIDATE_IN_DEEP_SLEEP` a deep-sleep wake loads the same image
      again without checking (`bootloader_utility_load_boot_image_from_deep_sleep`).
      The bootloader is not replaced by an update or by `app-flash`; on a board with the
      older bootloader only the application's part of this works.
    Limits: plain http and no signature, so whoever answers for the host can install
    firmware.
    Bench 2026-11-25 (soak board, images on `ota.reactiot.com.au`, command over the USB
    console): 0.2.1 to 0.2.2 downloaded in 69 s, copied to flash in 46 s, restarted and
    was confirmed 7 s after boot; it stayed on 0.2.2 across a deep sleep; the same
    request again started nothing; with ignition on the request waited and started at
    ignition off; ignition on during the download gave `cancelled` and a new start at
    ignition off. Two faults found on the way: this BG96 rejects
    `AT+QHTTPREADFILE="ota.bin"` with `+CME ERROR: 730` and needs `"UFS:ota.bin"`
    (Quectel's manual shows the plain form), and the result line `+QHTTPREADFILE: 0`
    was read as a failure. Rollback, same day, with two
    throwaway images: one that could not reach the broker restarted into 0.2.2 after
    180 s awake (`did not connect, back to the previous firmware`); one that called
    `abort()` at start was replaced by 0.2.2 at the next boot, 1 s later.
    Car 2026-12-08, 0.2.6 to 0.2.8 by a retained command, device hibernating: published
    12:55:48 (+0800), delivered at the next hourly wake (online 13:51:39), `ok` 75 s
    later, restarted, `confirmed` at 13:52:58; the broker side then cleared the message.
    Not tested: three failed tries, a power cut during the trial.
    In debug mode the firmware takes raw modem commands on the USB console only:
    `{"at":"AT+QFLDS='UFS'","reply":"+QFLDS:"}` (`'` stands for `"`).

## Not done (add when needed)

Signed or https OTA and rollback, Tesla / ALDL / CANopen decoders, a protocol for whatever sits on the external UART, SMS parsing.
