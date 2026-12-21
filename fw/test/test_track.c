// Host check for track.h:  cc -Icomponents/gx5_proto/include test/test_track.c -lm -o test/test_track && test/test_track
#include <assert.h>
#include <stdio.h>
#include "track.h"

static gx5_pt_t last, p;
static int kept;
static gx5_turns_t tn;
static gx5_turn_t tlast;
static int turns;

// Drive `secs` at `kmh`, turning `dps` degrees a second (+ = clockwise), one fix every 2 s.
static void drive(int secs, float kmh, float dps)
{
    static float hdg; // degrees, 0 = north
    for (int i = 0; i < secs; i += 2) {
        hdg = fmodf(hdg + dps * 2 + 360, 360);
        double m = kmh / 3.6 * 2;
        p.ts += 2;
        p.lat += m * cos(hdg * M_PI / 180) / 111320.0;
        p.lon += m * sin(hdg * M_PI / 180) / (111320.0 * cos(p.lat * M_PI / 180));
        p.kmh = kmh;
        p.cog = floorf(hdg) + (hdg - floorf(hdg)) * 60 / 100; // back to ddd.mm
        if (gx5_trk_keep(&last, &p)) last = p, kept++;
        if (gx5_turn_step(&tn, &p, 30, &tlast)) turns++;
    }
}

int main(void)
{
    assert(fabsf(gx5_cog_deg(113.30f) - 113.5f) < 0.01f); // 113 deg 30 min

    p = (gx5_pt_t){.ts = 1800000000, .lat = -32.0, .lon = 115.9};
    drive(2, 0, 0);
    assert(kept == 1); // the first fix always

    kept = 0;
    drive(120, 60, 0); // straight, 2 km: one point every 200 m (12 s)
    assert(kept == 10);

    kept = 0;
    drive(10, 20, 9); // a 90 degree corner in 10 s at 20 km/h: followed, not just its ends
    assert(kept >= 3);

    kept = 0;
    last = p;
    for (int i = 0; i < 60; i++) { // 2 min at the lights, the fix wandering by 10 m
        gx5_pt_t w = p;
        w.ts += 2 * i;
        w.lat += (i % 2 ? 10 : -10) / 111320.0;
        w.kmh = 0;
        if (gx5_trk_keep(&last, &w)) kept++;
    }
    assert(kept == 0);

    kept = 0;
    drive(60, 5, 0); // crawling in traffic, 83 m: time rule only (course is noise below 8 km/h)
    assert(kept == 2);

    gx5_pt_t a = {.ts = 1, .lat = -32, .lon = 115.9, .kmh = 40, .cog = 355.0f}, b = a;
    b.ts = 3, b.lat += 30 / 111320.0, b.cog = 12.0f; // 355 -> 12 is 17 degrees, through north
    assert(gx5_trk_keep(&a, &b));
    b.cog = 5.0f; // 10 degrees
    assert(!gx5_trk_keep(&a, &b));

    // Turns
    gx5_turn_t o;
    gx5_turn_step(&tn, NULL, 30, &o); // end of the drive above
    turns = 0;
    drive(10, 40, 0);
    long long t0 = p.ts;
    drive(6, 20, 15); // 90 right in 6 s
    assert(turns == 0);
    drive(2, 40, 0);
    assert(turns == 1 && fabsf(tlast.deg - 90) < 2 && tlast.start.ts == t0 && tlast.end.ts == t0 + 6);

    drive(6, 20, -15); // left, then at once right: two turns
    drive(6, 20, 15);
    assert(turns == 2 && fabsf(tlast.deg + 90) < 2);
    drive(2, 40, 0);
    assert(turns == 3 && fabsf(tlast.deg - 90) < 2);

    drive(20, 60, 1); // a gentle bend, 20 degrees at 1 deg/s
    drive(4, 60, 6);  // a lane change, 24 degrees
    drive(4, 60, 0);
    assert(turns == 3);

    drive(4, 20, -15); // 60 degrees, a short stop inside it, 60 more: one turn
    drive(4, 2, 0);
    drive(4, 20, -15);
    drive(2, 20, 0);
    assert(turns == 4 && fabsf(tlast.deg + 120) < 2);

    drive(4, 20, 15); // parked halfway: reported once the stop is longer than a pause
    drive(60, 0, 0);
    assert(turns == 5 && fabsf(tlast.deg - 60) < 2);
    p.cog = 0; // leaves facing another way: not a turn
    drive(10, 20, 0);
    assert(turns == 5);

    drive(4, 20, 15); // ignition off in the turn
    assert(turns == 5 && gx5_turn_step(&tn, NULL, 30, &o) && fabsf(o.deg - 60) < 2 && !gx5_turn_step(&tn, NULL, 30, &o));

    drive(10, 40, 0); // a bad fix while braking: the course flips for one reading
    p.cog = fmodf(p.cog + 180, 360);
    drive(2, 14, 0);
    p.cog = fmodf(p.cog + 180, 360);
    drive(10, 40, 0);
    assert(turns == 5 && !gx5_turn_step(&tn, NULL, 30, &o));

    drive(4, 20, 0);
    drive(4, 20, 15); // reception lost after the turn: sent once the polls without a fix add up
    gx5_pt_t none = {.ts = p.ts};
    int sent = 0;
    for (int i = 0; i < 6 && !sent; i++) {
        none.ts += 2;
        sent = gx5_turn_step(&tn, &none, 30, &o) ? (int)(none.ts - p.ts) : 0;
    }
    assert(sent == 12 && fabsf(o.deg - 60) < 2);

    puts("ok");
    return 0;
}
