// MRider-Real — Hall latch bracket for the drive encoder (left rear wheel)
// =========================================================================
// Holds two DRV5013 latches (TO-92) 6.80 mm apart, flat faces toward the magnet ring, GAP off its
// outer surface. It clamps the gearbox's fixed NOSE — the collar the hub comes out of, which does
// not turn — so the gap is a printed dimension rather than an assembly skill (01-bom-sourcing,
// "clamp the gearbox housing nose").
//
// Measured 2026-11-15 (hardware/chassis/measure.pdf): nose Ø75, nose length 2.8, hub out 11.6 past
// the nose face, wheel inner face 8.0 past it (AXIAL_GAP), room ≥ 46 around the axle.
//
// THE RISK THIS FILE CANNOT DESIGN AWAY: the nose is only 2.8 mm long. Screw ears do not fit on a
// 2.8 mm band (an M3 hole is wider than the band), so this is a split C-ring that springs onto the
// nose with NOSE_GRIP of interference. If it turns or walks off under vibration, add a drop of CA or
// epoxy at the split once the sensors read cleanly — or clamp the gearbox body behind it, which needs
// a photo of that body first.
//
// Nose Ø75 is INSIDE the magnet track (Ø78.02), so the pad reaches OUTWARD from the band and rides
// over the ring (upstream's case A). Fit order: bracket onto the nose FIRST (Ø75 bore passes the
// Ø62.8 hub but not the Ø78 ring), then the magnet ring, then the wheel.
//
//   Build:  hardware/cad/build.sh   (or openscad -o hall_bracket.stl hall_bracket.scad)

/* [Measured on the vehicle] */
NOSE_D      = 75.0;    // fixed nose, outside diameter
NOSE_L      = 2.8;     // its length — the whole clamp has to live in this
AXIAL_GAP   = 8.0;     // nose face -> wheel inner face
RADIAL_ROOM = 46.0;    // nothing nearer the axle than this inside the 8 mm slice (measured "> 46")

/* [Magnet ring — from drive_encoder_carrier.scad] */
RING_OD     = 78.02;
RING_W      = 6.5;     // 12/01: ring thickened 6.0 -> 6.5. Sensors stay at the gap centre, so the bracket is unchanged
RING_Z      = (AXIAL_GAP - RING_W) / 2;   // ring pushed on to leave equal room both sides: 0.75

/* [Sensors] */
GAP         = 2.0;     // air gap, ring surface -> sensor face (upstream: 1–3)
PITCH       = 6.80;    // centre to centre, along the chord
TO92_W      = 4.2;     // DRV5013 LPG body width + clearance (datasheet 4.0)
TO92_T      = 1.7;     // body thickness + clearance (datasheet ~1.5) — flat face toward the ring
TO92_H      = 3.2;     // body height + clearance (datasheet 3.0), along the axle
LEAD_Z      = 0.4;     // the leads turn outward here, in a LEAD_H tall slot through the pad
LEAD_H      = 1.4;

/* [Bracket] */
BAND_W      = NOSE_L - 0.2;   // leaves 0.2 so it cannot ride onto the gearbox body's corner
BAND_T      = 3.4;
NOSE_GRIP   = 0.3;     // bore this much under NOSE_D, so the split ring springs on and grips
SPLIT       = 6;       // gap in the C-ring, opposite the pad
PAD_W       = 16;      // pad width across the chord
TOP_CLEAR   = 1.0;     // pad stops this far short of the wheel

/* [Hidden] */
$fn = 180;
EPS = 0.01;
R_FACE  = RING_OD / 2 + GAP;              // sensor face radius
PAD_OUT = RADIAL_ROOM - 0.5;              // pad stays inside the measured room
Z_TOP   = AXIAL_GAP - TOP_CLEAR;
Z_SENS  = RING_Z + RING_W / 2;            // sensors centred on the magnet track
BAND_IN = NOSE_D / 2 - NOSE_GRIP / 2;

assert(R_FACE > RING_OD / 2, "sensor face inside the ring");
assert(PAD_OUT - R_FACE >= TO92_T + 1.5, "no wall behind the sensors — raise RADIAL_ROOM or shrink GAP");
assert(Z_SENS + TO92_H / 2 < Z_TOP, "sensor body sticks out past the pad toward the wheel");
assert(LEAD_Z + LEAD_H < Z_SENS - TO92_H / 2, "no lead length left between the body and the bend");
assert(PITCH > TO92_W + 1.0, "pockets would merge — 6.80 apart needs a wall between them");
assert(BAND_IN + BAND_T < R_FACE + 0.5, "band reaches into the pad's sensor face");

// z = 0 is the nose face, +z outboard; the pad points along +x. Printed as is: band on the bed.
difference() {
    union() {
        // C-ring band on the nose (z from -BAND_W to 0)
        translate([0, 0, -BAND_W]) difference() {
            cylinder(r = BAND_IN + BAND_T, h = BAND_W);
            translate([0, 0, -EPS]) cylinder(r = BAND_IN, h = BAND_W + 2 * EPS);
            translate([-(BAND_IN + BAND_T) - 1, -SPLIT / 2, -EPS]) cube([BAND_T + 2, SPLIT, BAND_W + 2 * EPS]);
        }
        // pad: sits on the band's outside and rises over the ring, clear of it by GAP
        translate([R_FACE, -PAD_W / 2, -BAND_W]) cube([PAD_OUT - R_FACE, PAD_W, Z_TOP + BAND_W]);
        // fillet the pad to the band so the joint is not one 2.6 mm layer stack
        translate([0, 0, -BAND_W]) intersection() {
            difference() { cylinder(r = R_FACE + EPS, h = BAND_W); cylinder(r = BAND_IN + BAND_T - EPS, h = BAND_W); }
            translate([0, -PAD_W / 2, 0]) cube([R_FACE + 1, PAD_W, BAND_W]);
        }
    }
    // Two pockets open on the pad's inner face: each latch goes in from the ring side (before the ring
    // is fitted), flat face flush with that face, and is held with a drop of CA. Its leads run down
    // to LEAD_Z, bend 90° and leave through the pad's outer face — not toward -z, where the gearbox
    // body sits right behind the 2.8 mm nose.
    for (s = [-1, 1]) translate([0, s * PITCH / 2 - TO92_W / 2, 0]) {
        translate([R_FACE - EPS, 0, LEAD_Z]) cube([TO92_T + EPS, TO92_W, Z_SENS + TO92_H / 2 - LEAD_Z]);
        translate([R_FACE - EPS, 0, LEAD_Z]) cube([PAD_OUT - R_FACE + 2 * EPS, TO92_W, LEAD_H]);
    }
}
