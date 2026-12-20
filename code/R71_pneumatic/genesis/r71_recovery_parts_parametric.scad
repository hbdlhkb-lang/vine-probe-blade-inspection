// R71 recovery mechanism: parametric prototype geometry only.
// Non-standard printed parts are NOT certified. Dimensions and fits require measurement.
// 625-2Z is represented only by its standard envelope; do not print a substitute bearing.
// Timing pulley teeth and belt are schematic substitutes, NOT a verified Misumi/GT2 profile.

$fn = 96;

// ---- Parametric design inputs (mm) ----
core_d = 85;
reel_outer_d = 140;
reel_width = 78.2;
flange_t = 3;
shaft_d = 5;
bearing_od = 16;
bearing_w = 5;
bearing_seat_clearance = 0.2;
guide_d = 20;
guide_face_w = 78.2;
pinch_d = 20;
pinch_face_w = 78.2;
guide_edge_r = 1;
anti_jam_l = 24;
anti_jam_w = 12;
anti_jam_t = 3;
pulley_pitch = 2;
pulley_teeth = 20;
pulley_face_w = 6;
pulley_bore = 5;
belt_width = 6;
belt_thickness = 1.2; // prototype assumption; not selected from a verified belt datasheet
belt_center_distance = 55; // layout placeholder; assembly CAD measurement required

// ---- Reel core and end flanges ----
module reel_core(core_diameter=core_d, width=reel_width, shaft=shaft_d, hub_length=12) {
    difference() {
        union() {
            cylinder(d=core_diameter, h=width);
            translate([0,0,-hub_length]) cylinder(d=core_diameter*0.42, h=hub_length);
            translate([0,0,width]) cylinder(d=core_diameter*0.42, h=hub_length);
        }
        translate([0,0,-hub_length-0.1])
            cylinder(d=shaft, h=width+2*hub_length+0.2);
    }
}

module reel_flange(outer_d=reel_outer_d, thickness=flange_t,
                   hub_d=core_d*0.42, shaft=shaft_d) {
    difference() {
        union() {
            cylinder(d=outer_d, h=thickness);
            translate([0,0,thickness]) cylinder(d=hub_d, h=2);
        }
        translate([0,0,-0.1]) cylinder(d=shaft, h=thickness+2.2);
        // Hub register recess is a prototype fit, not a bearing seat.
        translate([0,0,-0.1]) cylinder(d=core_d+0.2, h=1.2);
    }
}

// ---- Guide and pinch rollers ----
module roller(outer_d=guide_d, face_w=guide_face_w, shaft=shaft_d, edge_r=guide_edge_r) {
    difference() {
        union() {
            cylinder(d=outer_d, h=face_w);
            translate([0,0,-1]) cylinder(d=outer_d-2*edge_r, h=1);
            translate([0,0,face_w]) cylinder(d=outer_d-2*edge_r, h=1);
        }
        translate([0,0,-1.1]) cylinder(d=shaft, h=face_w+2.2);
    }
}

module guide_pulley() { roller(guide_d, guide_face_w, shaft_d, guide_edge_r); }
module pinch_roller() { roller(pinch_d, pinch_face_w, shaft_d, guide_edge_r); }

// ---- Anti-snag / anti-loosening guide body ----
// Spring, preload and running clearance are intentionally not encoded as validated values.
module anti_jam_guide(length=anti_jam_l, width=anti_jam_w, thickness=anti_jam_t,
                      shaft=shaft_d) {
    difference() {
        hull() {
            translate([0,0,0]) cylinder(d=width, h=thickness);
            translate([length-width,0,0]) cylinder(d=width, h=thickness);
        }
        translate([length/2,0,-0.1]) cylinder(d=shaft, h=thickness+0.2);
    }
}

// ---- Schematic self-made timing pulley substitute ----
// Tooth blocks are visual placeholders only; profile, pitch accuracy and belt compatibility
// are not certified. Replace after selecting a verified belt/pulley system.
module timing_pulley_schematic(pitch=pulley_pitch, teeth=pulley_teeth,
                               face_w=pulley_face_w, bore=pulley_bore) {
    pitch_d = pitch*teeth/PI;
    root_d = pitch_d - 1.0;
    tooth_h = 0.8;
    difference() {
        union() {
            cylinder(d=root_d, h=face_w);
            for (i=[0:teeth-1]) {
                rotate([0,0,360*i/teeth])
                    translate([root_d/2-0.1,-pitch*0.22,0])
                        cube([tooth_h,pitch*0.44,face_w]);
            }
        }
        translate([0,0,-0.1]) cylinder(d=bore, h=face_w+0.2);
    }
}

// Flat-loop visual envelope only; not a toothed timing belt and not a selected belt length.
module belt_loop(center_distance=belt_center_distance, width=belt_width,
                 thickness=belt_thickness, pitch=pulley_pitch) {
    outer_r = center_distance/2 + 2;
    inner_r = center_distance/2 - 2;
    linear_extrude(height=thickness)
        difference() {
            hull() {
                translate([-center_distance/2,0]) circle(r=outer_r);
                translate([ center_distance/2,0]) circle(r=outer_r);
            }
            hull() {
                translate([-center_distance/2,0]) circle(r=inner_r);
                translate([ center_distance/2,0]) circle(r=inner_r);
            }
        }
}

// ---- Preview layout (exploded, not an assembly interference check) ----
if ($preview) {
    translate([-85,0,0]) reel_core();
    translate([-85,0,-flange_t-2]) reel_flange();
    translate([-85,0,reel_width+2]) reel_flange();
    translate([35,0,0]) guide_pulley();
    translate([65,0,0]) pinch_roller();
    translate([95,0,0]) anti_jam_guide();
    translate([125,0,0]) timing_pulley_schematic();
}
