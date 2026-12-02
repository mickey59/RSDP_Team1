part = "top";

clamp_length = 30;
clamp_width = 24;
corner_radius = 2;
bottom_height = 8.5;
top_height = 6;
split_gap = 0.8;
channel_diameter = 8.2;
bolt_spacing = 16;
bolt_clearance = 4.4;
insert_diameter = 5.6;
insert_depth = 5;
mount_thickness = 6;
mount_diameter = 35;
mount_hole_diameter = 4.7;
mount_diagonal = 5.625;
mount_cardinal = 11.25;
pin_exit_diameter = 6.5;
pin_exit_clearance = 4;
top_end_clearance = 0.3;
$fn = 96;

module rounded_block(height) {
    hull() {
        for (x = [-clamp_length/2 + corner_radius, clamp_length/2 - corner_radius])
            for (y = [-clamp_width/2 + corner_radius, clamp_width/2 - corner_radius])
                translate([x, y, 0]) cylinder(r = corner_radius, h = height);
    }
}

module channel() {
    translate([-clamp_length/2, 0, split_gap/2])
        rotate([0, 90, 0]) cylinder(d = channel_diameter, h = clamp_length + 1);
}

mount_positions = concat([[0, 0]],
        [for (y = [-mount_diagonal, mount_diagonal], z = [-mount_diagonal, mount_diagonal]) [y, z]],
        [[-mount_cardinal, 0], [mount_cardinal, 0], [0, -mount_cardinal], [0, mount_cardinal]]);

module bottom() {
    difference() {
        union() {
            translate([0, 0, -bottom_height]) rounded_block(bottom_height);
            translate([-clamp_length/2 - mount_thickness, 0, split_gap/2])
                rotate([0, 90, 0]) cylinder(d = mount_diameter, h = mount_thickness);
        }
        channel();
        for (position = mount_positions)
            translate([-clamp_length/2 - mount_thickness - 1, position[0], position[1] + split_gap/2])
                rotate([0, 90, 0]) cylinder(d = mount_hole_diameter, h = mount_thickness + 2);
        for (position = mount_positions)
            translate([-clamp_length/2, position[0], position[1] + split_gap/2])
                rotate([0, 90, 0]) cylinder(d = pin_exit_diameter, h = pin_exit_clearance);
        for (y = [-bolt_spacing/2, bolt_spacing/2]) {
            translate([0, y, -bottom_height - 1])
                cylinder(d = bolt_clearance, h = bottom_height + 2);
            translate([0, y, -insert_depth])
                cylinder(d = insert_diameter, h = insert_depth + 1);
        }
    }
}

module top() {
    difference() {
        translate([top_end_clearance, 0, split_gap]) rounded_block(top_height);
        channel();
        for (y = [-bolt_spacing/2, bolt_spacing/2])
            translate([0, y, split_gap - 1])
                cylinder(d = bolt_clearance, h = top_height + 2);
    }
}

if (part == "bottom")
    translate([0, 0, clamp_length/2 + mount_thickness]) rotate([0, -90, 0]) bottom();
else if (part == "top")
    translate([0, 0, split_gap + top_height]) rotate([180, 0, 0]) top();
else if (part == "assembly") {
    color("seagreen") bottom();
    color("lightgray") top();
}