// MRider-Real — LiDAR cap: RPLIDAR A2 on top of the 2020 mast post
// ===================================================================
// A round plate the LiDAR bolts to, with a square socket underneath that slides over the post's
// top end. One M5 x 10 through the socket wall into a square nut in the post's slot holds it — the
// post end is free, so the nut slides in from the top. No tapping of the post's Ø4.2 centre bore.
//
// The scan plane ends up above the post, so the mast blocks none of the 360° (sim: 가림 0°).
// Measured 2026-11-15 (hardware/chassis/measure.pdf step 3, 5).
//
//   Build:  hardware/cad/build.sh   (or openscad -o lidar_cap.stl lidar_cap.scad)

/* [Measured] */
LIDAR_HOLE_R  = 29.5;   // A2 base: 4 x M3 on a circle of RADIUS 29.5 (neighbours 41.72 apart) — measured
PROFILE       = 20.0;   // 2020 post, outside — measured
SLOT_OPEN     = 5.3;    // slot opening at the face — measured (nut sits behind it)

/* [Plate] */
PLATE_D       = 72;     // under the A2's ~Ø76 base; covers the holes with 6 mm to spare
PLATE_T       = 5;
M3_CLEAR      = 3.4;    // M3 bolts come up from below into the LiDAR's threaded holes
M3_HEAD_D     = 6.0;    // counterbore under the plate for the M3 head (socket head Ø5.5)
M3_HEAD_H     = 2.0;

/* [Socket] */
FIT           = 0.25;   // per side; PETG prints a square hole ~0.1 small, so this slides on by hand
SOCKET_DEPTH  = 22;
SOCKET_WALL   = 3.5;
M5_CLEAR      = 5.5;
M5_Z          = 12;     // bolt height below the plate — mid-socket

/* [Hidden] */
$fn = 96;
EPS = 0.01;
SOCK_IN  = PROFILE + 2 * FIT;
SOCK_OUT = SOCK_IN + 2 * SOCKET_WALL;

assert(LIDAR_HOLE_R - M3_HEAD_D / 2 > SOCK_OUT / 2 * sqrt(2), "M3 heads would land on the socket — no screwdriver room");
assert(PLATE_D / 2 - LIDAR_HOLE_R >= M3_HEAD_D / 2 + 2, "plate too small around the M3 holes");
assert(M5_CLEAR < SLOT_OPEN + 0.5, "M5 hole wider than the slot it bolts into");

// Printed plate-down: z = 0 is the LiDAR face, the socket grows upward. No supports.
difference() {
    union() {
        cylinder(d = PLATE_D, h = PLATE_T);
        translate([-SOCK_OUT / 2, -SOCK_OUT / 2, 0]) cube([SOCK_OUT, SOCK_OUT, PLATE_T + SOCKET_DEPTH]);
    }
    // the post goes in from the open end
    translate([-SOCK_IN / 2, -SOCK_IN / 2, PLATE_T]) cube([SOCK_IN, SOCK_IN, SOCKET_DEPTH + EPS]);
    // 4 x M3 on the diagonals — any of the 4 rotations fits, so turn the A2's 0° to the vehicle front
    for (a = [45, 135, 225, 315]) rotate(a) translate([LIDAR_HOLE_R, 0, -EPS]) {
        cylinder(d = M3_CLEAR, h = PLATE_T + 2 * EPS);
        translate([0, 0, PLATE_T - M3_HEAD_H]) cylinder(d = M3_HEAD_D, h = M3_HEAD_H + 2 * EPS);
    }
    // M5 through one socket wall, in line with the slot centre
    translate([SOCK_IN / 2 - EPS, 0, PLATE_T + M5_Z]) rotate([0, 90, 0]) cylinder(d = M5_CLEAR, h = SOCKET_WALL + 2 * EPS);
}
