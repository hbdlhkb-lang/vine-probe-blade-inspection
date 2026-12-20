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

// ---- Printed 625-2Z bearing carrier (bearing itself is a catalog part) ----
module bearing_carrier(block_l=24, block_w=24, block_h=8,
                       bearing_d=bearing_od, bearing_depth=bearing_w,
                       pocket_clearance=bearing_seat_clearance,
                       mount_hole_d=3.2) {
    difference() {
        translate([-block_l/2,-block_w/2,0]) cube([block_l,block_w,block_h]);
        translate([0,0,block_h-bearing_depth])
            cylinder(d=bearing_d+pocket_clearance, h=bearing_depth+0.1);
        for (x=[-block_l/2+4,block_l/2-4])
            for (y=[-block_w/2+4,block_w/2-4])
                translate([x,y,-0.1]) cylinder(d=mount_hole_d,h=block_h+0.2);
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

module pinch_roller_bracket(plate_t=3, plate_h=30, slot_l=8,
                            slot_w=5.2, roller_span=guide_face_w) {
    for (side=[-1,1]) {
        translate([side*(roller_span/2+plate_t/2),0,0])
            difference() {
                translate([-plate_t/2,-plate_h/2,0]) cube([plate_t,plate_h,plate_h]);
                translate([-plate_t,0,plate_h/2])
                    rotate([0,90,0]) hull() {
                        translate([0,-slot_l/2,0]) cylinder(d=slot_w,h=2*plate_t+0.2);
                        translate([0, slot_l/2,0]) cylinder(d=slot_w,h=2*plate_t+0.2);
                    }
            }
    }
}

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

// Pivoting slack-retention finger; spring is not modeled or dimensioned.
module anti_jam_finger(length=24, width=8, thickness=2,
                       pivot_bore=3, spring_pin_bore=2.5) {
    difference() {
        hull() {
            cylinder(d=width,h=thickness);
            translate([length-width/2,0,0]) cylinder(d=width/2,h=thickness);
        }
        translate([0,0,-0.1]) cylinder(d=pivot_bore,h=thickness+0.2);
        translate([length-width/2,0,-0.1])
            cylinder(d=spring_pin_bore,h=thickness+0.2);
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
                 thickness=belt_thickness, path_radius=10) {
    outer_r = path_radius + thickness/2;
    inner_r = path_radius - thickness/2;
    linear_extrude(height=width)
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
    translate([155,0,0]) timing_pulley_schematic(teeth=20);
    translate([185,0,0]) bearing_carrier();
    translate([215,0,0]) pinch_roller_bracket();
    translate([245,0,0]) anti_jam_finger();
}
