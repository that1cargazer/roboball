// Orbis Rover — Parametric Drive Wheel Hub Coupler (OpenSCAD)
// Specifications:
// - 25.0 x 25.0 mm square base contoured to R = 100 mm cylindrical radius
// - 1.0 mm conical fillet transition at the hub collar base
// - 8.0 mm hub collar with captive M3 hex nut pocket and 3.2 mm set-screw bore (Z = 4.7 mm)
// - 4.0 mm D-shaft bore (3.5 mm across flat, 0.5 mm flat cut) tuned for FDM clearance

$fn = 120;

// Dimensions (mm)
shaft_dia = 4.0;
min_dia = 3.5;
flat_cut = 0.5;

collar_dia = 10.0;
collar_height = 8.0;

base_side = 25.0;
base_thick = 4.0;
cyl_curve_r = 100.0;

screw_dia = 3.2;
screw_z = 4.7;

m3_nut_flat = 5.6;
m3_nut_depth = 2.6;

base_fillet_h = 1.0;
base_fillet_extra = 1.2;

module d_bore_profile(d=4.0, min_d=3.5, h=8.1) {
    r = d / 2;
    d_flat = min_d - r;

    linear_extrude(height=h) {
        intersection() {
            circle(r=r);
            translate([-r, -r])
                square([r + d_flat, 2 * r]);
        }
    }
}

module hex_nut_pocket(s=5.6, depth=6.0) {
    r_hex = s / sqrt(3);
    rotate([0, 90, 0])
        rotate([0, 0, 30])
            cylinder(h=depth, r=r_hex, $fn=6);
}

module curved_square_base(side=25.0, thick=4.0, r_cyl=100.0) {
    intersection() {
        translate([-side/2, -side/2, -thick - 3])
            cube([side, side, thick + 3]);

        translate([-(side + 10)/2, 0, r_cyl - thick])
            rotate([0, 90, 0])
                cylinder(h=side + 10, r=r_cyl, $fn=256);
    }
}

module drive_wheel_coupler() {
    difference() {
        union() {
            curved_square_base(side=base_side, thick=base_thick, r_cyl=cyl_curve_r);

            translate([0, 0, -0.5])
                cylinder(h=collar_height + 0.5, d=collar_dia);

            if (base_fillet_h > 0) {
                cylinder(h=base_fillet_h, r1=collar_dia/2 + base_fillet_extra, r2=collar_dia/2);
            }
        }

        translate([0, 0, 0])
            d_bore_profile(d=shaft_dia, min_d=min_dia, h=collar_height + 0.1);

        translate([collar_dia/2 - m3_nut_depth, 0, screw_z])
            hex_nut_pocket(s=m3_nut_flat, depth=m3_nut_depth + 4.0);

        translate([0, 0, screw_z])
            rotate([0, 90, 0])
                cylinder(h=collar_dia/2 + 2.0, d=screw_dia);
    }
}

drive_wheel_coupler();
