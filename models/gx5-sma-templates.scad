// GX5s lid SMA templates. Both register on the USB-C notch (X = notch
// centre, Y = 0 at notch closed edge, SMAs at +Y).
//
//   part = "gauge": INSIDE fit test. Sits against the inside of the end wall
//     with the PCB fitted; tab drops into the notch. Discs = SMA body hex +
//     washer footprint. If it seats flat without touching PCB, screws or
//     each other, the spacing works. Ø6.5 centre holes: mark/scribe through.
//   part = "drill": OUTSIDE drill guide. Drill 3.2 pilots, remove, step to 6.5.
//
// Build:  openscad -D 'part="gauge"' -D sma_pitch=11 -o gauge-11.stl gx5-sma-templates.scad
// Print flat, tab up, no supports.

$fn = 64;
part      = "drill";

notch_w   = 10;    // measured USB-C notch opening
notch_h   = 6.3;   // measured: lid rim -> notch closed edge
fit       = 0.2;   // tab clearance per side; calibration knob per printer
tab_d     = 1.5;   // tab depth into wall; must be <= wall thickness

sma_pitch = 12;    // gauge-verified fit (old units 15 hit PCB + screws)
sma_ctr   = 12;    // lid rim -> SMA centre (user choice)
sma_h     = sma_ctr - notch_h;

// SMA: LCSC C784403 (BAT WIRELESS BWIPX1-SMA-1.13L100) datasheet p7:
// 1/4-36 UNEF thread, 8 A/F hex, nut 1.8 thk, lock washer Ø9.5, washer Ø8.5
sma_r     = 9.5/2; // biggest inside part: washer (hex corners 4.62)
hole_d    = 6.5;   // finished hole for 1/4" thread
pilot_d   = 3.2;
gauge_t   = 3;     // ESTIMATE washer 0.5 + body hex ~2 (hex thickness not on datasheet)
plate_t   = 5;     // drill guide length
plate_w   = 36;    // keep inside the wall's flat face (clear corner radii)

// Inside stack-up from rim (measured): screw head 1.5, PCB 1.6, posts at 15.8
// PCB screws 26.67 apart (board hole pattern, gx5-din-mount.scad), head Ø3.8 measured
screw_gap = 26.67/2 - sma_pitch/2 - sma_r - 3.8/2;
echo(str("pitch ", sma_pitch, ": screw clearance/side ", screw_gap,
         ", washer gap ", sma_pitch - 2*sma_r,
         ", washer above notch ", sma_ctr - sma_r - notch_h));
assert(sma_pitch > 2*sma_r, "SMA washers overlap each other");
assert(sma_ctr - sma_r > notch_h, "SMA washer runs into USB notch: raise sma_ctr");

notch_r   = 2.5;   // tab corner radius. Notch has filleted inner corners; any r >= real
                   // fillet clears them (bigger is safe: tab still bears on the flat)

module tab() {  // top face (Y=0) bears on notch closed edge
    w = notch_w/2 - fit;
    hull() {
        translate([-w, -notch_h, 0]) cube([2*w, 0.01, tab_d + 0.01]);
        for (x = [-1, 1] * (w - notch_r))
            translate([x, -notch_r, 0]) cylinder(r = notch_r, h = tab_d + 0.01);
    }
}

module drill() {
    difference() {
        union() {
            translate([-plate_w/2, -notch_h, 0]) cube([plate_w, notch_h + sma_h + 8, plate_t]);
            translate([0, 0, plate_t - 0.01]) tab();
        }
        for (x = [-1, 1] * sma_pitch/2)
            translate([x, sma_h, -1]) cylinder(d = pilot_d, h = plate_t + 2);
        translate([-0.4, sma_h + 3, -0.01]) cube([0.8, 5, 0.6]);  // centreline mark
    }
}

module gauge() {
    difference() {
        union() {
            for (x = [-1, 1] * sma_pitch/2) translate([x, sma_h, 0]) cylinder(r = sma_r, h = gauge_t);
            // backing for the tab; stays inside the notch footprint + 2 mm
            translate([-(notch_w/2 + 2), -notch_h, 0]) cube([notch_w + 4, notch_h + 1, gauge_t]);
            translate([-1.5, 0, 0]) cube([3, sma_h, gauge_t]);  // spine to discs
            translate([0, 0, gauge_t - 0.01]) tab();
        }
        for (x = [-1, 1] * sma_pitch/2) translate([x, sma_h, -1]) cylinder(d = hole_d, h = gauge_t + 2);
        // pitch label engraved on the bed face (reads correctly from behind)
        translate([0, -notch_h/2 - 0.5, -0.01]) mirror([1, 0, 0]) linear_extrude(0.6)
            text(str(sma_pitch), size = 3, halign = "center", valign = "center");
    }
}

if (part == "gauge") gauge(); else drill();
