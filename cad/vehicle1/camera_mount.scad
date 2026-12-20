// MRider-Real — camera mount at the front end of the 2020 camera boom
// =====================================================================
// A tab lies on the boom's top face and bolts down into a square nut in the top slot (slid in from
// the boom's free end; M5 x 10). A key under the tab rides in the slot opening, so the mount cannot
// twist. A platform hangs off the front, below the boom's top, tilted PITCH nose-down; the camera's
// 1/4"-20 tripod thread takes one bolt from underneath, in a slot so it can slide fore-aft.
//
// The tab's M5 hole is a slot too, so the whole mount slides along the boom without new holes —
// that is the reason the build chose T-slot extrusion (02-mechanical 2.7.2).
// Measured 2026-11-15 (hardware/chassis/measure.pdf step 4, 5).
//
//   Build:  hardware/cad/build.sh   (or openscad -o camera_mount.stl camera_mount.scad)

/* [Measured] */
PROFILE    = 20.0;    // boom outside — measured
SLOT_OPEN  = 5.3;     // slot opening — measured
TRIPOD_D   = 6.6;     // 1/4"-20 clearance (6.35 nominal); the camera's own thread was read ~5.5 inside

/* [Design] */
PITCH      = 12;      // camera tilt down, degrees (sim and upstream say 10–15)
TAB_L      = 30;      // how far the tab reaches back along the boom
TAB_T      = 5;
KEY_W      = 4.8;     // into the 5.3 slot opening
KEY_H      = 1.5;     // stays in the lip, clear of the nut behind it
M5_CLEAR   = 5.5;
M5_SLOT    = 8;       // fore-aft travel of the M5 in the tab
DROP_T     = 5;       // front wall between tab and platform
PLAT_W     = 32;      // under a ~90 x 28 webcam: wide enough to sit, narrow enough to clear the boom
PLAT_L     = 34;
PLAT_T     = 5;
CAM_SLOT   = 8;       // fore-aft travel of the tripod bolt

/* [Hidden] */
$fn = 64;
EPS = 0.01;

assert(KEY_W < SLOT_OPEN, "key wider than the slot");
assert(PITCH >= 0 && PITCH <= 30, "pitch outside what the platform geometry assumes");

module slot2d(d, len) { hull() for (x = [0, len]) translate([x, 0]) circle(d = d); }

// Boom frame: boom along -X ending at x = 0, its top face at z = 0, centred on y = 0.
module mount() {
    difference() {
        union() {
            // tab on the boom top — as wide as the platform, so the part has one width and prints
            // on its side with no overhang; it simply overhangs the 20 mm boom by 6 mm a side
            translate([-TAB_L, -PLAT_W / 2, 0]) cube([TAB_L, PLAT_W, TAB_T]);
            // key in the slot opening, extruded along x; the polygon is (y, z). Its -y side is a 45°
            // chamfer: printed on the side, that face would otherwise be a flat overhang
            translate([-TAB_L + 3, 0, 0]) rotate([90, 0, 90]) linear_extrude(TAB_L - 6)
                polygon([[-KEY_W / 2, EPS], [KEY_W / 2, EPS], [KEY_W / 2, -KEY_H], [-KEY_W / 2 + KEY_H, -KEY_H]]);
            // front wall: from the tab top down to the boom bottom, where the platform starts
            translate([0, -PLAT_W / 2, -PROFILE]) cube([DROP_T, PLAT_W, PROFILE + TAB_T]);
            // platform, hinged at the wall's bottom-front edge and tipped nose-down
            translate([DROP_T, 0, -PROFILE]) rotate([0, PITCH, 0])
                translate([-DROP_T, -PLAT_W / 2, 0]) cube([PLAT_L + DROP_T, PLAT_W, PLAT_T]);
        }
        // M5 slot through the tab and key, centred on the slot line
        translate([-TAB_L / 2 - M5_SLOT / 2, 0, -KEY_H - EPS]) linear_extrude(TAB_T + KEY_H + 2 * EPS) slot2d(M5_CLEAR, M5_SLOT);
        // tripod-bolt slot through the platform
        translate([DROP_T, 0, -PROFILE]) rotate([0, PITCH, 0])
            translate([PLAT_L / 2 - CAM_SLOT / 2 + 2, 0, -EPS]) linear_extrude(PLAT_T + 2 * EPS) slot2d(TRIPOD_D, CAM_SLOT);
    }
}

// Lay it on its side (+y face down) for printing: every face then rises from the bed.
rotate([90, 0, 0]) translate([0, PLAT_W / 2, 0]) mount();
