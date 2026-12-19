// R71 recovery prototype parts - parametric envelopes only.
// NON-STANDARD / NON-CERTIFIED 3D-PRINTED PARTS.
// Verify shaft/bearing fits, material, tolerances, loads and clearances before use.
// Timing pulley/belt below are envelope placeholders; no standard tooth profile is claimed.

$fn = 96;
part = "reel_core"; // reel_core, flange, bearing_carrier, guide_pulley, pressure_roller, anti_jam, timing_pulley_blank, belt_envelope, assembly_preview

// Shared reel envelope (mm)
core_d = 85;
core_w = 85;
flange_d = 140;
flange_t = 3;
provisional_shaft_bore_d = 5; // provisional only; shaft interface is BLOCKED pending CAD
hub_d = 24;
hub_len = 12;
mount_hole_d = 3.2;
mount_pcd = 34;

// Film path
guide_d = 20;
guide_face_w = 80.2;
guide_groove_depth = 1.0; // prototype only; film groove radius/profile unmeasured
roller_d = 20;
roller_face_w = 80.2;
anti_jam_clearance = 1.0;
retainer_gap = 0.5;

// Synchronous-drive envelope (not a standard-compatible tooth profile)
timing_pitch = 2;
timing_teeth = 20;
timing_face_w = 6;
timing_blank_d = timing_pitch * timing_teeth / 3.141592653589793;
belt_width = 6;
belt_center_distance = 60; // packaging placeholder only; must be measured in CAD

module reel_core() {
    difference() {
        union() {
            cylinder(d=core_d, h=core_w);
            translate([0,0,(core_w-hub_len)/2]) cylinder(d=hub_d,h=hub_len);
        }
        translate([0,0,-0.5]) cylinder(d=provisional_shaft_bore_d,h=core_w+1);
        for (a=[0:90:270])
            rotate([0,0,a]) translate([mount_pcd/2,0,-0.5])
                cylinder(d=mount_hole_d,h=core_w+1);
    }
}
module flange() {
    difference() {
        cylinder(d=flange_d,h=flange_t);
        translate([0,0,-0.5]) cylinder(d=hub_d+0.4,h=flange_t+1);
        for (a=[0:90:270])
            rotate([0,0,a]) translate([mount_pcd/2,0,-0.5])
                cylinder(d=mount_hole_d,h=flange_t+1);
    }
}
module bearing_carrier() {
    difference() {
        cylinder(d=28,h=8);
        translate([0,0,8-5.2]) cylinder(d=16.2,h=5.7);
        translate([0,0,-0.5]) cylinder(d=5.2,h=9);
        for (a=[0:120:240])
            rotate([0,0,a]) translate([11,0,-0.5]) cylinder(d=3.2,h=9);
    }
}
module guide_pulley() {
    difference() {
        cylinder(d=guide_d,h=guide_face_w);
        // Shallow circumferential relief is only a printable prototype groove.
        translate([0,0,guide_face_w/2]) rotate_extrude()
            translate([guide_d/2-0.6,0,0]) circle(r=guide_groove_depth/2);
        translate([0,0,-0.5]) cylinder(d=provisional_shaft_bore_d,h=guide_face_w+1);
    }
}
module pressure_roller() {
    difference() {
        cylinder(d=roller_d,h=roller_face_w);
        translate([0,0,-0.5]) cylinder(d=provisional_shaft_bore_d,h=roller_face_w+1);
    }
}
module anti_jam() {
    difference() {
        cube([42,24,5],center=true);
        cube([30,anti_jam_clearance,7],center=true);
        translate([0,0,0]) cube([30,retainer_gap,7],center=true);
    }
}
module timing_pulley_blank() {
    difference() {
        cylinder(d=timing_blank_d,h=timing_face_w);
        translate([0,0,-0.5]) cylinder(d=provisional_shaft_bore_d,h=timing_face_w+1);
    }
}
module assembly_preview() {
    // Concept-only arrangement. Coordinates are layout placeholders, not a released assembly.
    translate([0,0,0]) reel_core();
    translate([0,0,-flange_t]) flange();
    translate([0,0,core_w]) flange();
    translate([0,0,-flange_t-8]) bearing_carrier();
    translate([0,0,core_w+flange_t]) bearing_carrier();
    translate([96,0,core_w/2-40.1]) guide_pulley();
    translate([126,0,core_w/2-40.1]) pressure_roller();
    translate([110,48,core_w/2]) anti_jam();
    translate([-45,0,core_w/2-timing_face_w/2]) timing_pulley_blank();
}
module belt_envelope() {
    // Flat belt loop envelope only; not a toothed belt and not torque-rated.
    linear_extrude(height=belt_width)
        hull() {
            translate([0,0]) circle(d=timing_blank_d);
            translate([belt_center_distance,0]) circle(d=timing_blank_d);
        }
}
if (part=="reel_core") reel_core();
else if (part=="flange") flange();
else if (part=="bearing_carrier") bearing_carrier();
else if (part=="guide_pulley") guide_pulley();
else if (part=="pressure_roller") pressure_roller();
else if (part=="anti_jam") anti_jam();
else if (part=="timing_pulley_blank") timing_pulley_blank();
else if (part=="belt_envelope") belt_envelope();
else if (part=="assembly_preview") assembly_preview();
else echo("Unknown part selector");
