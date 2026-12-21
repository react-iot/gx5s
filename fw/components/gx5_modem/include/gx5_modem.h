// gx5_modem — Quectel BG96: AT engine, network bring-up, the modem's own MQTT client,
// broker provisioning (NVS) and GNSS. Posts GX5_EV_MQTT_* and GX5_EV_TIME.
// Needs nvs_flash_init() and the default event loop before gx5_modem_start().
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include "parse.h"

// ri_wake: this boot is a deep-sleep wake by the modem's RI line. The modem's own words for it
// are read before anything is sent and reported as {"ev":"modem-wake","urc":"…"} on `event`.
void gx5_modem_start(const char *device_id, bool ri_wake);
// Queue a publish to device/<device-id>/<location>/<subtopic>. retain => QoS 1 retained.
bool gx5_mqtt_publish(const char *subtopic, const char *payload, bool retain);
// The same on QoS 0, with a position taken just before sending added to the payload
// (which must end in '}'). False when not connected: nothing is queued.
bool gx5_mqtt_publish_fix(const char *subtopic, const char *payload);
// Copy the modem's last GNSS fix as a JSON fragment (,"lat":..,"lon":..,"kmh":..,"cog":..,"sat":..)
// into out; returns its length, 0 if there was no fix at the last look or no room.
size_t gx5_gnss_fix(char *out, size_t size);
// Follow the vehicle (ignition on): GPS fixes worth keeping (track.h) are published in
// batches as {"pts":[[ts,lat,lon,kmh,heading],..]} on `track`. Off: the rest is sent, then nothing.
// Turns found in the same fixes go to `event`, stamped with where and when they began.
void gx5_track(bool on);
// True while the fixes are good enough to see turns (moving, a fix in the last seconds).
bool gx5_track_turns(void);
// True while connected to the bootstrap (provisioning) broker.
bool gx5_mqtt_provisioning(void);
// Try a new broker now; it is stored only if the connection succeeds.
void gx5_broker_set(const gx5_broker_t *b);
// Store a new location id (gx5_id_ok). It applies at the next connect; `reconnect`
// forces one now (leave false when gx5_broker_set follows).
void gx5_location_set(const char *loc, bool reconnect);
// Fetch <GX5_OTA_URL>/fw/<hardware id>-<version>.bin through the modem, write it to the
// other app slot and reboot into it. Needs a broker connection. Result: `event` topic.
void gx5_ota_start(const char *version);
bool gx5_ota_busy(void); // keep the device awake while this is true
// Give up a running update before it is installed (ignition came on). The download in
// progress still runs to its end; the result is "cancelled" and there is no restart.
void gx5_ota_cancel(void);
// Debug mode, USB console only (main.c): run one raw AT command; `reply` = prefix of the
// result line to wait for (up to 120 s), "" for just OK; `data` is sent after CONNECT
// (AT+QHTTPURL), "" for none. The result is logged.
void gx5_modem_at(const char *cmd, const char *reply, const char *data);
// Blocks until the modem is parked for SLEEP (registered, QSCLK=1) or powered off.
void gx5_modem_stop(bool power_off);
