slot_height = 58;
roof_underside_height = 48;
roof_thickness = 3;
washer_diameter = 2 * (slot_height - roof_underside_height - roof_thickness);
washer_thickness = 3;
bolt_clearance = 3.4;
$fn = 96;

difference() {
    cylinder(d = washer_diameter, h = washer_thickness);
    translate([0, 0, -0.5])
        cylinder(d = bolt_clearance, h = washer_thickness + 1);
}