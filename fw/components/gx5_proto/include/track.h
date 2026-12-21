// gx5 track — which GPS fixes are worth sending while driving. Pure logic (no ESP-IDF),
// host-tested in fw/test/test_track.c. The modem is asked for a fix every couple of
// seconds; a fix is kept when the vehicle has turned, gone far enough, or enough time
// has passed, so corners are followed and straights stay cheap. The same fixes give the
// turns: the course summed while it keeps changing one way.
#pragma once
#include <math.h>
#include <stdbool.h>

// Calibration: tune against a real drive (none of these has been yet).
#define GX5_TRK_DEG     15  // keep: heading this far from the last kept point's
#define GX5_TRK_M       200 // keep: this far from it
#define GX5_TRK_S       30  // keep: this long after it (while moving)
#define GX5_TRK_MOVE_M  25  // nearer than this to it and slow = standing (GPS wander): never kept
#define GX5_TRK_MIN_KMH 8   // below this the modem's course is noise: no heading rule

typedef struct {
    long long ts;
    double lat, lon;
    float kmh, cog; // cog as the modem gives it: ddd.mm (degrees.minutes)
} gx5_pt_t;

static inline float gx5_cog_deg(float cog)
{
    float d = floorf(cog);
    return d + (cog - d) * 100 / 60;
}

// ponytail: flat-earth distance, fine for the few hundred metres compared here.
static inline float gx5_trk_dist_m(const gx5_pt_t *a, const gx5_pt_t *b)
{
    double dy = (b->lat - a->lat) * 111320.0, dx = (b->lon - a->lon) * 111320.0 * cos(a->lat * M_PI / 180);
    return (float)sqrt(dx * dx + dy * dy);
}

// Change of heading from a to b, -180..180 degrees, + = right (clockwise).
static inline float gx5_cog_diff(const gx5_pt_t *a, const gx5_pt_t *b)
{
    return remainderf(gx5_cog_deg(b->cog) - gx5_cog_deg(a->cog), 360);
}

// Is fix `p` worth keeping, given the last one kept (ts 0 = none yet)?
static inline bool gx5_trk_keep(const gx5_pt_t *last, const gx5_pt_t *p)
{
    if (!last->ts) return true;
    float d = gx5_trk_dist_m(last, p);
    if (d < GX5_TRK_MOVE_M && p->kmh < GX5_TRK_MIN_KMH) return false;
    if (d >= GX5_TRK_M || p->ts - last->ts >= GX5_TRK_S) return true;
    if (p->kmh < GX5_TRK_MIN_KMH || last->kmh < GX5_TRK_MIN_KMH) return false;
    return fabsf(gx5_cog_diff(last, p)) >= GX5_TRK_DEG;
}

// ── Turns ──
// Calibration: the car's drive of 2026-12-15 gave the same turns from 2 to 6 deg/s.
#define GX5_TURN_DPS   4  // the course changes at least this fast in a turn
#define GX5_TURN_GAP_S 10 // no moving fix for this long (standing, no reception): start over
// Faster than this is a bad fix, not a turn. Car 2026-12-18: braking straight to a stop the
// course read 96 -> 289 -> 114 (84 deg/s, reported as a 184 degree turn); the fastest real
// change in two drives was 61 deg/s (a U-turn the gyro confirmed). One case: a thin margin.
#define GX5_TURN_MAX_DPS 70

typedef struct {
    gx5_pt_t start, end; // last fix before the turn, last one in it
    float deg;           // change of heading, + = right; 0 = no turn
} gx5_turn_t;

typedef struct {
    gx5_pt_t prev;  // last moving fix (ts 0 = none)
    gx5_turn_t cur; // turn in progress
} gx5_turns_t;

// Feed every fix in order, and a point with kmh 0 when a poll gave none; p = NULL when
// there will be no more. True when a turn of
// min_deg or more has ended (min_deg 0 = never): *out is that turn.
static inline bool gx5_turn_step(gx5_turns_t *t, const gx5_pt_t *p, int min_deg, gx5_turn_t *out)
{
    long long dt = p && t->prev.ts ? p->ts - t->prev.ts : -1;
    bool moving = p && p->kmh >= GX5_TRK_MIN_KMH, lost = dt < 0 || dt > GX5_TURN_GAP_S;
    if (!lost && (!moving || !dt)) return false; // slow: its course is noise, wait for the next
    float d = lost ? 0 : gx5_cog_diff(&t->prev, p);
    if (!lost && fabsf(d) > GX5_TURN_MAX_DPS * (float)dt) lost = true, d = 0;
    bool turning = !lost && fabsf(d) >= GX5_TURN_DPS * (float)dt, done = false;
    if (t->cur.deg != 0 && (!turning || (d > 0) != (t->cur.deg > 0))) { // straight, the other way, or lost
        done = min_deg > 0 && fabsf(t->cur.deg) >= min_deg;
        if (done) *out = t->cur;
        t->cur.deg = 0;
    }
    if (turning) {
        if (t->cur.deg == 0) t->cur.start = t->prev;
        t->cur.deg += d;
        t->cur.end = *p;
    }
    t->prev = moving ? *p : (gx5_pt_t){0};
    return done;
}
