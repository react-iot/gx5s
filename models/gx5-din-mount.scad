// GX5s DIN-rail mount. Same style as pi5mountwholesv2.stl: board stands
// edge-on to the rail. DIN hook + spring latch spine is reused verbatim
// from the Pi mount STL (Y >= 20); only the board plate is new.
//
// GX5s PCB (from 3D_GX5s-210620.obj): 77.8 x 42.24 mm, 4x Ø3.0 holes,
// pattern 69.85 x 26.67. Edge margins: 3.97 (long axis), 8.09 / 7.49 (short).
// Fixed with 2G self-tapping screws (~2.2 mm major).

$fn = 48;

pilot_d   = 1.8;   // 2G self-tapper pilot; calibration knob: tighten/loosen per printer+material
boss_d    = 6;
standoff  = 4;     // board underside clearance above plate (THT pins)
plate_x   = [-14, -11];  // matches Pi plate X so it fuses with the spine

hole_long  = 69.85;  // along Z (parallel to spine)
hole_short = 26.67;  // along Y (away from rail)
hole_y0    = 12;     // hole column nearest spine; board edge lands <= 20.1, clear of spine at Y 21
hole_zc    = 44.5;   // centred on 88 mm spine

hole_ys = [hole_y0, hole_y0 - hole_short];
hole_zs = [hole_zc - hole_long/2, hole_zc + hole_long/2];

plate_y = [hole_ys[1] - 5, 20.5];        // 0.5 overlap into kept Pi sliver
plate_z = [hole_zs[0] - 5, hole_zs[1] + 5];

module spine()
    intersection() {
        import("pi5mountwholesv2.stl");
        translate([-50, 20, -1]) cube([100, 50, 100]);
    }

module plate() {
    t = plate_x[1] - plate_x[0];
    difference() {
        translate([plate_x[0], plate_y[0], plate_z[0]])
            cube([t, plate_y[1] - plate_y[0], plate_z[1] - plate_z[0]]);
        // window under board: saves material, clears bottom-side parts
        translate([plate_x[0] - 1, hole_ys[1] + 5, hole_zs[0] + 5])
            cube([t + 2, hole_short - 10, hole_long - 10]);
    }
    for (y = hole_ys, z = hole_zs)
        translate([plate_x[1] - 0.01, y, z]) rotate([0, 90, 0])
            cylinder(d = boss_d, h = standoff + 0.01);
}

difference() {
    union() { spine(); plate(); }
    for (y = hole_ys, z = hole_zs)
        translate([plate_x[0] - 1, y, z]) rotate([0, 90, 0])
            cylinder(d = pilot_d, h = 20);
}

// Fit check: uncomment to show the PCB outline (1.6 mm) on the bosses
// %translate([plate_x[1] + standoff, hole_y0 + 8.09 - 42.24, hole_zc - 77.8/2]) cube([1.6, 42.24, 77.8]);
