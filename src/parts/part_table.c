/* part_table.c -- the parts catalogue.
 *
 * Adding a part means adding a row here. Nothing else in the program needs
 * to change: the library panel, the inspector, the renderer, the snapping
 * and the save format all read this table.
 *
 * Frame convention, shared by every part:
 *     +X  along the crankshaft
 *     +Y  up the cylinder (the direction the piston travels)
 *     +Z  towards the front of the engine
 * A part's local origin sits on its primary mounting datum, so dropping it
 * on a mount point puts it where it belongs.
 */
#include "parts/part_defs.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

/* ------------------------------------------------------------ materials */

static const MaterialInfo MATERIALS[MAT_COUNT] = {
    /* name             density  yield  maxT  cond   c      colour  */
    { "Steel",          7850.0f, 350.0f, 500.0f, 45.0f,  480.0f, 0x9AA3AD },
    { "Forged steel",   7830.0f, 700.0f, 550.0f, 42.0f,  470.0f, 0x8E979F },
    { "Cast iron",      7200.0f, 250.0f, 600.0f, 52.0f,  460.0f, 0x6E6E73 },
    { "Aluminium",      2700.0f, 270.0f, 250.0f, 205.0f, 900.0f, 0xC2C8CE },
    { "Copper",         8960.0f, 210.0f, 400.0f, 400.0f, 385.0f, 0xB87333 },
    { "Rubber",         1200.0f,  15.0f, 120.0f,  0.2f, 1800.0f, 0x2E2E32 },
    { "Plastic",        1150.0f,  60.0f, 130.0f,  0.3f, 1500.0f, 0x39414B },
    { "Ceramic",        3900.0f, 300.0f,1400.0f, 25.0f,  880.0f, 0xE6E2D7 },
    { "Bearing alloy",  8800.0f, 120.0f, 180.0f, 60.0f,  400.0f, 0xC9A227 },
};

const MaterialInfo *material_info(PartMaterial m)
{
    if (m < 0 || m >= MAT_COUNT) m = MAT_STEEL;
    return &MATERIALS[m];
}

/* ----------------------------------------------------------- categories */

static const char *CATEGORY_NAMES[CAT_COUNT] = {
    "Rotating assembly", "Block & head", "Valvetrain", "Intake & exhaust",
    "Fuel", "Ignition", "Cooling & lubrication", "Output"
};

const char *part_category_name(PartCategory c)
{
    return (c >= 0 && c < CAT_COUNT) ? CATEGORY_NAMES[c] : "Other";
}

/* ------------------------------------------------------ crank phasing --
 * Throw i of a crank with N throws sits at some angle. Which angle decides
 * how the engine fires and how badly it shakes: a 180 twin has its pistons
 * moving opposite one another (smooth-ish rocking, uneven firing), a 360
 * twin has them moving together (even firing, but the whole engine bounces
 * up and down). */

const char *const PHASE_PRESET_LABELS[PHASE_PRESET_COUNT] = {
    "180 deg twin", "360 deg twin", "Inline 3", "Inline 4", "Inline 5",
    "Inline 6", "Flat-plane V8", "Cross-plane V8", "Even (720/N)"
};

static const float PHASE_180_TWIN[2]  = {   0.0f, 180.0f };
static const float PHASE_360_TWIN[2]  = {   0.0f,   0.0f };
static const float PHASE_I3[3]        = {   0.0f, 240.0f, 120.0f };
static const float PHASE_I4[4]        = {   0.0f, 180.0f, 180.0f,   0.0f };
static const float PHASE_I5[5]        = {   0.0f, 144.0f, 216.0f,  72.0f, 288.0f };
static const float PHASE_I6[6]        = {   0.0f, 120.0f, 240.0f, 240.0f, 120.0f, 0.0f };
static const float PHASE_V8_FLAT[4]   = {   0.0f, 180.0f, 180.0f,   0.0f };
static const float PHASE_V8_CROSS[4]  = {   0.0f,  90.0f, 270.0f, 180.0f };

float phase_preset_angle(int preset, int index, int count)
{
    if (count < 1) count = 1;
    if (index < 0) index = 0;

    const float *tbl = NULL;
    int n = 0;
    switch (preset) {
        case PHASE_PRESET_180_TWIN:      tbl = PHASE_180_TWIN; n = 2; break;
        case PHASE_PRESET_360_TWIN:      tbl = PHASE_360_TWIN; n = 2; break;
        case PHASE_PRESET_INLINE3:       tbl = PHASE_I3;       n = 3; break;
        case PHASE_PRESET_INLINE4:       tbl = PHASE_I4;       n = 4; break;
        case PHASE_PRESET_INLINE5:       tbl = PHASE_I5;       n = 5; break;
        case PHASE_PRESET_INLINE6:       tbl = PHASE_I6;       n = 6; break;
        case PHASE_PRESET_FLATPLANE_V8:  tbl = PHASE_V8_FLAT;  n = 4; break;
        case PHASE_PRESET_CROSSPLANE_V8: tbl = PHASE_V8_CROSS; n = 4; break;
        default: break;
    }
    /* Even firing: one power stroke every 720/N degrees. Also the fallback
     * when the preset is for a different number of throws, so the sliders
     * never produce a nonsense crank. */
    if (!tbl || count != n) return fmodf(720.0f * (float)index / (float)count, 360.0f);
    return tbl[index];
}

/* ------------------------------------------------------- shared strings */

static const char *const CROWN_LABELS[]  = { "Flat", "Dished", "Domed" };
static const char *const BELT_LABELS[]   = { "Toothed belt", "Roller chain" };
static const char *const HEAT_LABELS[]   = { "Cold", "Medium", "Hot" };
static const char *const FILTER_LABELS[] = { "Paper", "Foam", "Cotton gauze" };
static const char *const CAM_LABELS[]    = { "Overhead cam", "In block" };

/* Convenience: PHASE_PRESET_LABELS as the enum list for crank phasing. */
static const char *const PHASING_LABELS[PHASE_PRESET_COUNT] = {
    "180 deg twin", "360 deg twin", "Inline 3", "Inline 4", "Inline 5",
    "Inline 6", "Flat-plane V8", "Cross-plane V8", "Even (720/N)"
};

/* ======================================================================
 *                             THE CATALOGUE
 * ==================================================================== */

static PartDef PART_TABLE[] = {

/* ------------------------------------------------ rotating assembly --- */
{
    .id = "crankshaft", .name = "Crankshaft", .category = CAT_ROTATING,
    .desc = "Turns the push of the pistons into rotation. Stroke is twice the "
            "throw radius, so doubling the stroke doubles how far each piston travels.",
    .material = MAT_FORGED_STEEL, .color = 0x9AA3AD,
    .params = {
        P_F("Stroke",         "stroke",   20, 160,  70, "mm", "Total piston travel: twice the crank throw radius."),
        P_I("Throws",         "throws",    1,   8,   2,       "One throw per cylinder in an inline engine."),
        P_F("Throw spacing",  "spacing",  40, 220,  92, "mm", "Distance between neighbouring rod journals."),
        P_E("Phasing",        "phasing",  PHASING_LABELS, 0,  "Where each throw sits around the crank."),
        P_F("Main journal",   "main_dia", 20,  90,  46, "mm", "Diameter of the journals the block holds."),
        P_F("Rod journal",    "pin_dia",  15,  80,  38, "mm", "Diameter of the pins the connecting rods ride on."),
        P_F("Counterweight",  "cw",        0,   1, 0.6, "",   "Fraction of full counterweighting. More mass cancels "
                                                              "more shaking but slows the engine down."),
        P_END
    },
    .mounts = {
        { .name = "Main journal", .type = MOUNT_CRANK_MAIN, .socket = false,
          .pos = { EKPP(-40, 2, 1, -0.5), EC(0), EC(0) }, .dir = { -1, 0, 0 }, .repeat = R_ONCE },
        { .name = "Output flange", .type = MOUNT_SHAFT, .socket = false,
          .pos = { EKPP(40, 2, 1, 0.5), EC(0), EC(0) }, .dir = { 1, 0, 0 }, .repeat = R_ONCE },
        { .name = "Rod journal %d", .type = MOUNT_CRANK_PIN, .socket = true,
          .pos = { EC(0), EP(0, 0.5), EC(0) }, .dir = { 0, 0, 1 },
          .repeat = { 1, { EP(2, 1), EC(0), EC(0) }, PHASE_PRESET, 3, { 1, 0, 0 }, true } },
        M_END
    },
    .prims = {
        { .kind = PRIM_CYL, .pos = { EC(0), EC(0), EC(0) },
          .size = { EP(4, 0.5), EKPP(80, 2, 1, 1.0), EC(0) }, .rot = { 0, 0, 90 },
          .color = 0x8E979F, .repeat = R_ONCE },
        { .kind = PRIM_BOX, .pos = { EP(2, -0.26), EP(0, 0.25), EC(0) },
          .size = { EC(15), EKP(30, 0, 0.5), EP(4, 1.55) }, .rot = { 0, 0, 0 }, .color = 0x9AA3AD,
          .repeat = { 1, { EP(2, 1), EC(0), EC(0) }, PHASE_PRESET, 3, { 1, 0, 0 }, true } },
        { .kind = PRIM_BOX, .pos = { EP(2, 0.26), EP(0, 0.25), EC(0) },
          .size = { EC(15), EKP(30, 0, 0.5), EP(4, 1.55) }, .rot = { 0, 0, 0 }, .color = 0x9AA3AD,
          .repeat = { 1, { EP(2, 1), EC(0), EC(0) }, PHASE_PRESET, 3, { 1, 0, 0 }, true } },
        { .kind = PRIM_CYL, .pos = { EC(0), EP(0, 0.5), EC(0) },
          .size = { EP(5, 0.5), EP(2, 0.42), EC(0) }, .rot = { 0, 0, 90 }, .color = 0xB6BDC4,
          .repeat = { 1, { EP(2, 1), EC(0), EC(0) }, PHASE_PRESET, 3, { 1, 0, 0 }, true } },
        { .kind = PRIM_BOX, .pos = { EC(0), EP(0, -0.42), EC(0) },
          .size = { EP(2, 0.48), EPP(0, 6, 0.62), EP(4, 1.55) }, .rot = { 0, 0, 0 }, .color = 0x7E868D,
          .repeat = { 1, { EP(2, 1), EC(0), EC(0) }, PHASE_PRESET, 3, { 1, 0, 0 }, true } },
        { .kind = PRIM_END }
    },
},
{
    .id = "piston", .name = "Piston", .category = CAT_ROTATING,
    .desc = "Slides in the bore and takes the hit from combustion. Its local "
            "origin is the wrist pin centre, which is what the rod actually grabs.",
    .material = MAT_ALUMINIUM, .color = 0xC8CED4,
    .params = {
        P_F("Bore",              "bore",       30, 160,  86, "mm", "Cylinder diameter. Area goes up with the square of this."),
        P_F("Compression height","comp_h",     15,  90,  32, "mm", "Wrist pin centre to the top of the crown."),
        P_F("Skirt length",      "skirt",      20,  90,  40, "mm", "How far the piston skirt hangs below the pin."),
        P_F("Pin diameter",      "pin_dia",    10,  40,  22, "mm", "Wrist pin bore."),
        P_F("Crown volume",      "crown_cc",  -25,  25,   0, "cc", "Positive domes the crown (raises compression), "
                                                                   "negative dishes it (lowers compression)."),
        P_E("Crown shape",       "crown",     CROWN_LABELS, 0,     "Cosmetic; the compression effect comes from crown volume."),
        P_END
    },
    .mounts = {
        { .name = "Wrist pin", .type = MOUNT_WRIST_PIN, .socket = true,
          .pos = { EC(0), EC(0), EC(0) }, .dir = { 0, 0, 1 }, .repeat = R_ONCE },
        { .name = "Bore", .type = MOUNT_BORE, .socket = false,
          .pos = { EC(0), EC(0), EC(0) }, .dir = { 0, 1, 0 }, .repeat = R_ONCE },
        M_END
    },
    .prims = {
        { .kind = PRIM_CYL, .pos = { EC(0), EKP(-7, 1, 1), EC(0) },
          .size = { EKP(-0.5, 0, 0.5), EC(14), EC(0) }, .rot = { 0, 0, 0 }, .color = 0xCBD1D7, .repeat = R_ONCE },
        { .kind = PRIM_TUBE, .pos = { EC(0), EKP(-14, 1, 1), EC(0) },
          .size = { EKP(-0.6, 0, 0.5), EC(10), EKP(-4.5, 0, 0.5) }, .rot = { 0, 0, 0 }, .color = 0x8B9199, .repeat = R_ONCE },
        { .kind = PRIM_TUBE, .pos = { EC(0), EKP(-26, 1, 1), EC(0) },
          .size = { EKP(-0.6, 0, 0.5), EC(10), EKP(-4.5, 0, 0.5) }, .rot = { 0, 0, 0 }, .color = 0x8B9199, .repeat = R_ONCE },
        { .kind = PRIM_TUBE, .pos = { EC(0), EP(2, -0.5), EC(0) },
          .size = { EKP(-1.0, 0, 0.5), EP(2, 1), EKP(-7, 0, 0.5) }, .rot = { 0, 0, 0 }, .color = 0xB4BAC1, .repeat = R_ONCE },
        { .kind = PRIM_CYL, .pos = { EC(0), EC(0), EC(0) },
          .size = { EKP(8, 3, 0.5), EP(0, 0.62), EC(0) }, .rot = { 0, 0, 90 }, .color = 0xA8AEB5, .repeat = R_ONCE },
        { .kind = PRIM_END }
    },
},
{
    .id = "conrod", .name = "Connecting rod", .category = CAT_ROTATING,
    .desc = "Links the crank pin to the wrist pin. A short rod relative to the "
            "stroke makes the piston snap around top dead centre and loads everything harder.",
    .material = MAT_FORGED_STEEL, .color = 0x99A1A9,
    .params = {
        P_F("Centre distance", "length",    60, 320, 130, "mm", "Big end centre to small end centre."),
        P_F("Big end bore",    "big_dia",   20,  90,  45, "mm", "Rides the crank pin."),
        P_F("Small end bore",  "small_dia", 10,  45,  24, "mm", "Rides the wrist pin."),
        P_F("Beam width",      "beam_w",    10,  45,  22, "mm", "Wider beam, stronger rod, more reciprocating mass."),
        P_F("Beam thickness",  "beam_t",     5,  30,  13, "mm", "Thickness through the beam."),
        P_END
    },
    .mounts = {
        { .name = "Big end", .type = MOUNT_CRANK_PIN, .socket = false,
          .pos = { EC(0), EC(0), EC(0) }, .dir = { 0, 0, -1 }, .repeat = R_ONCE },
        { .name = "Small end", .type = MOUNT_WRIST_PIN, .socket = false,
          .pos = { EC(0), EP(0, 1), EC(0) }, .dir = { 0, 0, -1 }, .repeat = R_ONCE },
        M_END
    },
    .prims = {
        { .kind = PRIM_TUBE, .pos = { EC(0), EC(0), EC(0) },
          .size = { EKP(9, 1, 0.5), EKP(6, 4, 1), EP(1, 0.5) }, .rot = { 90, 0, 0 }, .color = 0x99A1A9, .repeat = R_ONCE },
        { .kind = PRIM_TUBE, .pos = { EC(0), EP(0, 1), EC(0) },
          .size = { EKP(7, 2, 0.5), EP(4, 1), EP(2, 0.5) }, .rot = { 90, 0, 0 }, .color = 0x99A1A9, .repeat = R_ONCE },
        { .kind = PRIM_BOX, .pos = { EC(0), EP(0, 0.5), EC(0) },
          .size = { EP(3, 1), EP(0, 0.88), EP(4, 1) }, .rot = { 0, 0, 0 }, .color = 0x8B939B, .repeat = R_ONCE },
        { .kind = PRIM_END }
    },
},
{
    .id = "wrist_pin", .name = "Wrist pin", .category = CAT_ROTATING,
    .desc = "The hardened pin that joins the small end of the rod to the piston.",
    .material = MAT_STEEL, .color = 0xAEB5BC,
    .params = {
        P_F("Diameter", "dia",    10, 45,  22, "mm", "Outside diameter."),
        P_F("Length",   "length", 30,140,  62, "mm", "Across the piston."),
        P_F("Bore",     "bore",    0, 30,  12, "mm", "Hollow centre; lighter, but weaker."),
        P_END
    },
    .mounts = {
        { .name = "Pin", .type = MOUNT_WRIST_PIN, .socket = true,
          .pos = { EC(0), EC(0), EC(0) }, .dir = { 0, 0, 1 }, .repeat = R_ONCE },
        M_END
    },
    .prims = {
        { .kind = PRIM_TUBE, .pos = { EC(0), EC(0), EC(0) },
          .size = { EP(0, 0.5), EP(1, 1), EP(2, 0.5) }, .rot = { 0, 0, 90 }, .color = 0xAEB5BC, .repeat = R_ONCE },
        { .kind = PRIM_END }
    },
},
{
    .id = "main_bearing", .name = "Main bearing", .category = CAT_ROTATING,
    .desc = "Soft-faced shell that carries a crankshaft main journal on a film of oil.",
    .material = MAT_BEARING_ALLOY, .color = 0xC9A227,
    .params = {
        P_F("Journal diameter", "journal", 20, 95, 46, "mm", "Must match the crankshaft main journal."),
        P_F("Width",            "width",   10, 60, 26, "mm", "Wider bearing, lower unit load."),
        P_F("Clearance",        "clr",   0.02, 0.15, 0.05, "mm", "Oil film gap. Too tight and it seizes, too loose and pressure drops."),
        P_END
    },
    .mounts = {
        { .name = "Journal", .type = MOUNT_CRANK_MAIN, .socket = true,
          .pos = { EC(0), EC(0), EC(0) }, .dir = { 0, -1, 0 }, .repeat = R_ONCE },
        M_END
    },
    .prims = {
        { .kind = PRIM_TUBE, .pos = { EC(0), EC(0), EC(0) },
          .size = { EKP(5, 0, 0.5), EP(1, 1), EP(0, 0.5) }, .rot = { 0, 0, 90 }, .color = 0xC9A227, .repeat = R_ONCE },
        { .kind = PRIM_END }
    },
},
{
    .id = "rod_bearing", .name = "Rod bearing", .category = CAT_ROTATING,
    .desc = "Shell between the rod big end and the crank pin. The most heavily "
            "loaded plain bearing in the engine.",
    .material = MAT_BEARING_ALLOY, .color = 0xC9A227,
    .params = {
        P_F("Pin diameter", "pin",   15, 80, 38, "mm", "Must match the crankshaft rod journal."),
        P_F("Width",        "width",  8, 45, 22, "mm", "Bearing width."),
        P_F("Clearance",    "clr", 0.02, 0.12, 0.045, "mm", "Oil film gap."),
        P_END
    },
    .mounts = {
        { .name = "Crank pin", .type = MOUNT_CRANK_PIN, .socket = false,
          .pos = { EC(0), EC(0), EC(0) }, .dir = { 0, 0, -1 }, .repeat = R_ONCE },
        M_END
    },
    .prims = {
        { .kind = PRIM_TUBE, .pos = { EC(0), EC(0), EC(0) },
          .size = { EKP(4, 0, 0.5), EP(1, 1), EP(0, 0.5) }, .rot = { 0, 0, 90 }, .color = 0xC9A227, .repeat = R_ONCE },
        { .kind = PRIM_END }
    },
},
{
    .id = "flywheel", .name = "Flywheel", .category = CAT_ROTATING,
    .desc = "Stores rotational energy between power strokes. A heavy one idles "
            "smoothly and revs slowly; a light one does the opposite.",
    .material = MAT_CAST_IRON, .color = 0x6E7278,
    .params = {
        P_F("Diameter",  "dia",      150, 520, 280, "mm", "Bigger diameter puts mass further out, which counts double for inertia."),
        P_F("Thickness", "thick",     12,  90,  32, "mm", "Rim thickness."),
        P_I("Ring gear teeth", "teeth", 60, 180, 110,     "Starter ring gear tooth count."),
        P_END
    },
    .mounts = {
        { .name = "Crank flange", .type = MOUNT_SHAFT, .socket = true,
          .pos = { EC(0), EC(0), EC(0) }, .dir = { -1, 0, 0 }, .repeat = R_ONCE },
        { .name = "Clutch face", .type = MOUNT_CLUTCH_FACE, .socket = true,
          .pos = { EP(1, 1), EC(0), EC(0) }, .dir = { 1, 0, 0 }, .repeat = R_ONCE },
        M_END
    },
    .prims = {
        { .kind = PRIM_CYL, .pos = { EP(1, 0.5), EC(0), EC(0) },
          .size = { EP(0, 0.46), EP(1, 1), EC(0) }, .rot = { 0, 0, 90 }, .color = 0x6E7278, .repeat = R_ONCE },
        { .kind = PRIM_TUBE, .pos = { EP(1, 0.5), EC(0), EC(0) },
          .size = { EP(0, 0.5), EP(1, 0.55), EP(0, 0.45) }, .rot = { 0, 0, 90 }, .color = 0x8A8F96, .repeat = R_ONCE },
        { .kind = PRIM_END }
    },
},
{
    .id = "counterweight", .name = "Bolt-on counterweight", .category = CAT_ROTATING,
    .desc = "Extra mass opposite a crank throw, to cancel the shaking force of "
            "the piston and rod on that cylinder.",
    .material = MAT_STEEL, .color = 0x7E868D,
    .params = {
        P_F("Radius",    "radius", 30, 220,  90, "mm", "How far the mass sits from the crank centreline."),
        P_F("Thickness", "thick",  10,  70,  25, "mm", "Along the crankshaft."),
        P_F("Width",     "width",  20, 200,  70, "mm", "Across the weight."),
        P_END
    },
    .mounts = {
        { .name = "Bolt face", .type = MOUNT_BOLT_FACE, .socket = false,
          .pos = { EC(0), EC(0), EC(0) }, .dir = { 0, 1, 0 }, .repeat = R_ONCE },
        M_END
    },
    .prims = {
        { .kind = PRIM_BOX, .pos = { EC(0), EP(0, -0.5), EC(0) },
          .size = { EP(1, 1), EP(0, 1), EP(2, 1) }, .rot = { 0, 0, 0 }, .color = 0x7E868D, .repeat = R_ONCE },
        { .kind = PRIM_END }
    },
},
{
    .id = "crank_pulley", .name = "Crank pulley", .category = CAT_ROTATING,
    .desc = "Drives the accessory belt off the nose of the crankshaft.",
    .material = MAT_STEEL, .color = 0x8A9199,
    .params = {
        P_F("Diameter", "dia",    70, 280, 140, "mm", "Pulley outside diameter."),
        P_F("Width",    "width",  12,  70,  28, "mm", "Belt face width."),
        P_I("Grooves",  "grooves", 1,   8,   4,       "Number of V-grooves."),
        P_END
    },
    .mounts = {
        { .name = "Crank nose", .type = MOUNT_SHAFT, .socket = true,
          .pos = { EC(0), EC(0), EC(0) }, .dir = { 1, 0, 0 }, .repeat = R_ONCE },
        { .name = "Belt", .type = MOUNT_BELT, .socket = true,
          .pos = { EP(1, 0.5), EP(0, 0.5), EC(0) }, .dir = { 0, 1, 0 }, .repeat = R_ONCE },
        M_END
    },
    .prims = {
        { .kind = PRIM_CYL, .pos = { EP(1, 0.5), EC(0), EC(0) },
          .size = { EP(0, 0.5), EP(1, 1), EC(0) }, .rot = { 0, 0, 90 }, .color = 0x8A9199, .repeat = R_ONCE },
        { .kind = PRIM_END }
    },
},
{
    .id = "harmonic_balancer", .name = "Harmonic balancer", .category = CAT_ROTATING,
    .desc = "A mass on a rubber ring that damps the crankshaft's own twisting "
            "resonance. Long cranks need one; single cylinders mostly do not.",
    .material = MAT_STEEL, .color = 0x81888F,
    .params = {
        P_F("Diameter",   "dia",     90, 300, 160, "mm", "Outside diameter."),
        P_F("Width",      "width",   18,  80,  38, "mm", "Along the crankshaft."),
        P_F("Ring mass",  "ring",     0,   1, 0.5, "",   "Fraction of the assembly in the outer inertia ring."),
        P_END
    },
    .mounts = {
        { .name = "Crank nose", .type = MOUNT_SHAFT, .socket = true,
          .pos = { EC(0), EC(0), EC(0) }, .dir = { 1, 0, 0 }, .repeat = R_ONCE },
        M_END
    },
    .prims = {
        { .kind = PRIM_CYL, .pos = { EP(1, 0.5), EC(0), EC(0) },
          .size = { EP(0, 0.36), EP(1, 1), EC(0) }, .rot = { 0, 0, 90 }, .color = 0x81888F, .repeat = R_ONCE },
        { .kind = PRIM_TUBE, .pos = { EP(1, 0.5), EC(0), EC(0) },
          .size = { EP(0, 0.42), EP(1, 0.92), EP(0, 0.36) }, .rot = { 0, 0, 90 }, .color = 0x2E2E32, .repeat = R_ONCE },
        { .kind = PRIM_TUBE, .pos = { EP(1, 0.5), EC(0), EC(0) },
          .size = { EP(0, 0.5), EP(1, 0.86), EP(0, 0.42) }, .rot = { 0, 0, 90 }, .color = 0x6E7278, .repeat = R_ONCE },
        { .kind = PRIM_END }
    },
},

/* ---------------------------------------------------- block and head --- */
{
    .id = "cylinder_block", .name = "Cylinder block", .category = CAT_BLOCK,
    .desc = "Holds the crankshaft at the bottom and the bores above it. Deck "
            "height sets how far the deck sits above the crank centreline, which "
            "together with stroke and rod length decides whether the assembly fits.",
    .material = MAT_ALUMINIUM, .color = 0xA8AEB6,
    .params = {
        P_F("Bore",         "bore",     30, 160,  86, "mm", "Cylinder diameter."),
        P_I("Cylinders",    "cyl",       1,   8,   2,       "Number of bores."),
        P_F("Bore spacing", "spacing",  40, 220,  92, "mm", "Centre to centre along the crankshaft."),
        P_F("Deck height",  "deck",    100, 420, 220, "mm", "Crank centreline to deck face."),
        P_F("Wall thickness","wall",     5,  30,  12, "mm", "Metal around each bore."),
        P_END
    },
    .mounts = {
        /* The end main, not the middle of the block: the crank plugs in by
         * the end of its shaft, so this has to be the same expression as the
         * crankshaft's "Main journal" for the throws to land under the bores. */
        { .name = "Main bearing", .type = MOUNT_CRANK_MAIN, .socket = true,
          .pos = { EKPP(-40, 2, 1, -0.5), EC(0), EC(0) }, .dir = { 0, -1, 0 }, .repeat = R_ONCE },
        { .name = "Bore %d", .type = MOUNT_BORE, .socket = true,
          .pos = { EC(0), EP(3, 1), EC(0) }, .dir = { 0, 1, 0 },
          .repeat = { 1, { EP(2, 1), EC(0), EC(0) }, PHASE_NONE, -1, { 1, 0, 0 }, true } },
        { .name = "Deck face", .type = MOUNT_DECK, .socket = true,
          .pos = { EC(0), EP(3, 1), EC(0) }, .dir = { 0, 1, 0 }, .repeat = R_ONCE },
        { .name = "Oil pan rail", .type = MOUNT_PAN_RAIL, .socket = true,
          .pos = { EC(0), EC(-95), EC(0) }, .dir = { 0, -1, 0 }, .repeat = R_ONCE },
        { .name = "Bellhousing face", .type = MOUNT_BELL_FACE, .socket = true,
          .pos = { EKPP(23, 2, 1, 0.5), EC(0), EC(0) }, .dir = { 1, 0, 0 }, .repeat = R_ONCE },
        { .name = "Coolant out", .type = MOUNT_FLUID_PORT, .socket = true,
          .pos = { EKPP(-30, 2, 1, 0.5), EP(3, 0.7), EC(0) }, .dir = { 1, 0, 0 }, .repeat = R_ONCE },
        M_END
    },
    .prims = {
        { .kind = PRIM_BOX, .pos = { EC(0), EP(3, 0.22), EC(0) },
          .size = { EKPP(46, 2, 1, 1.0), EP(3, 0.44), E2(34, 0, 1.0, 4, 2.0) },
          .rot = { 0, 0, 0 }, .color = 0xA8AEB6, .repeat = R_ONCE },
        { .kind = PRIM_TUBE, .pos = { EC(0), EP(3, 0.72), EC(0) },
          .size = { E2(0, 0, 0.5, 4, 1.0), EP(3, 0.56), EP(0, 0.5) }, .rot = { 0, 0, 0 }, .color = 0x9BA1A9,
          .repeat = { 1, { EP(2, 1), EC(0), EC(0) }, PHASE_NONE, -1, { 1, 0, 0 }, true } },
        { .kind = PRIM_BOX, .pos = { EC(0), EKP(-7, 3, 1), EC(0) },
          .size = { EKPP(46, 2, 1, 1.0), EC(14), E2(24, 0, 1.0, 4, 2.0) },
          .rot = { 0, 0, 0 }, .color = 0xB4BAC2, .repeat = R_ONCE },
        { .kind = PRIM_BOX, .pos = { EC(0), EC(-60), EC(0) },
          .size = { EKPP(46, 2, 1, 1.0), EC(70), E2(10, 0, 1.0, 4, 2.0) },
          .rot = { 0, 0, 0 }, .color = 0x969CA4, .repeat = R_ONCE },
        { .kind = PRIM_END }
    },
},
{
    .id = "cylinder_liner", .name = "Cylinder liner", .category = CAT_BLOCK,
    .desc = "Hard sleeve pressed into the block so the piston runs on iron "
            "rather than on aluminium.",
    .material = MAT_CAST_IRON, .color = 0x63666B,
    .params = {
        P_F("Bore",   "bore",   30, 160,  86, "mm", "Finished bore diameter."),
        P_F("Length", "length", 80, 320, 170, "mm", "Sleeve length."),
        P_F("Wall",   "wall",    2,  14,   5, "mm", "Sleeve wall thickness."),
        P_END
    },
    .mounts = {
        { .name = "Block bore", .type = MOUNT_BORE, .socket = false,
          .pos = { EC(0), EC(0), EC(0) }, .dir = { 0, 1, 0 }, .repeat = R_ONCE },
        M_END
    },
    .prims = {
        { .kind = PRIM_TUBE, .pos = { EC(0), EP(1, 0.5), EC(0) },
          .size = { E2(0, 0, 0.5, 2, 1.0), EP(1, 1), EP(0, 0.5) }, .rot = { 0, 0, 0 }, .color = 0x63666B, .repeat = R_ONCE },
        { .kind = PRIM_END }
    },
},
{
    .id = "cylinder_head", .name = "Cylinder head", .category = CAT_BLOCK,
    .desc = "Caps the bores and carries the valves, ports and spark plugs. "
            "Chamber volume is the single biggest lever on compression ratio.",
    .material = MAT_ALUMINIUM, .color = 0xB2B8C0,
    .params = {
        P_F("Bore",            "bore",     30, 160,  86, "mm", "Matches the block."),
        P_I("Cylinders",       "cyl",       1,   8,   2,       "Matches the block."),
        P_F("Bore spacing",    "spacing",  40, 220,  92, "mm", "Matches the block."),
        P_F("Chamber volume",  "chamber",   8, 120,  42, "cc", "Combustion chamber volume at top dead centre. "
                                                               "Smaller chamber, higher compression."),
        P_F("Height",          "height",   50, 240, 110, "mm", "Deck face to cam cover."),
        P_I("Valves/cylinder", "valves",    2,   5,   2,       "Two is the classic; four breathes better, with smaller ones. "
                                                               "One valve part stands for all of its kind in a cylinder."),
        P_E("Cam location",    "cam_loc",  CAM_LABELS, 0,      "Overhead cam, or a cam in the block with pushrods."),
        P_END
    },
    .mounts = {
        { .name = "Deck face", .type = MOUNT_DECK, .socket = false,
          .pos = { EC(0), EC(0), EC(0) }, .dir = { 0, -1, 0 }, .repeat = R_ONCE },
        { .name = "Intake port %d", .type = MOUNT_INTAKE_PORT, .socket = true,
          .pos = { EC(0), EP(4, 0.45), E2(-22, 0, -0.5, 4, 0.0) }, .dir = { 0, 0, -1 },
          .repeat = { 1, { EP(2, 1), EC(0), EC(0) }, PHASE_NONE, -1, { 1, 0, 0 }, true } },
        { .name = "Exhaust port %d", .type = MOUNT_EXHAUST_PORT, .socket = true,
          .pos = { EC(0), EP(4, 0.45), E2(22, 0, 0.5, 4, 0.0) }, .dir = { 0, 0, 1 },
          .repeat = { 1, { EP(2, 1), EC(0), EC(0) }, PHASE_NONE, -1, { 1, 0, 0 }, true } },
        { .name = "Spark plug %d", .type = MOUNT_SPARK_HOLE, .socket = true,
          .pos = { EC(0), EP(4, 0.34), EC(0) }, .dir = { 0, 1, 0 },
          .repeat = { 1, { EP(2, 1), EC(0), EC(0) }, PHASE_NONE, -1, { 1, 0, 0 }, true } },
        { .name = "Intake seat %d", .type = MOUNT_VALVE_SEAT, .socket = true,
          .pos = { EC(0), EC(4), EP(0, -0.22) }, .dir = { 0, -1, 0 },
          .repeat = { 1, { EP(2, 1), EC(0), EC(0) }, PHASE_NONE, -1, { 1, 0, 0 }, true } },
        { .name = "Cam journal", .type = MOUNT_CAM_JOURNAL, .socket = true,
          .pos = { EKPP(-30, 2, 1, -0.5), EP(4, 0.82), EC(0) }, .dir = { -1, 0, 0 }, .repeat = R_ONCE },
        { .name = "Coolant in", .type = MOUNT_FLUID_PORT, .socket = true,
          .pos = { EKPP(30, 2, 1, 0.5), EP(4, 0.55), EC(0) }, .dir = { 1, 0, 0 }, .repeat = R_ONCE },
        /* Saved projects store joints by row, so new rows go on the end. */
        { .name = "Exhaust seat %d", .type = MOUNT_VALVE_SEAT, .socket = true,
          .pos = { EC(0), EC(4), EP(0, 0.22) }, .dir = { 0, -1, 0 },
          .repeat = { 1, { EP(2, 1), EC(0), EC(0) }, PHASE_NONE, -1, { 1, 0, 0 }, true } },
        M_END
    },
    .prims = {
        { .kind = PRIM_BOX, .pos = { EC(0), EP(4, 0.5), EC(0) },
          .size = { EKPP(46, 2, 1, 1.0), EP(4, 1), E2(52, 0, 1.0, 4, 0.0) },
          .rot = { 0, 0, 0 }, .color = 0xB2B8C0, .repeat = R_ONCE },
        { .kind = PRIM_CYL, .pos = { EC(0), EP(4, 0.45), E2(-34, 0, -0.5, 4, 0.0) },
          .size = { EP(0, 0.22), EC(40), EC(0) }, .rot = { 90, 0, 0 }, .color = 0x9AA0A8,
          .repeat = { 1, { EP(2, 1), EC(0), EC(0) }, PHASE_NONE, -1, { 1, 0, 0 }, true } },
        { .kind = PRIM_CYL, .pos = { EC(0), EP(4, 0.45), E2(34, 0, 0.5, 4, 0.0) },
          .size = { EP(0, 0.20), EC(40), EC(0) }, .rot = { 90, 0, 0 }, .color = 0x9AA0A8,
          .repeat = { 1, { EP(2, 1), EC(0), EC(0) }, PHASE_NONE, -1, { 1, 0, 0 }, true } },
        { .kind = PRIM_END }
    },
},
{
    .id = "head_gasket", .name = "Head gasket", .category = CAT_BLOCK,
    .desc = "Seals combustion, oil and coolant between block and head. Its "
            "thickness lands directly in the compression ratio calculation.",
    .material = MAT_STEEL, .color = 0x6F5A4A,
    .params = {
        P_F("Bore",         "bore",     30, 165,  87, "mm", "Slightly larger than the cylinder bore."),
        P_I("Cylinders",    "cyl",       1,   8,   2,       "Matches the block."),
        P_F("Bore spacing", "spacing",  40, 220,  92, "mm", "Matches the block."),
        P_F("Thickness",    "thick",   0.5,   4, 1.2, "mm", "Compressed thickness. Adds directly to clearance volume."),
        P_END
    },
    .mounts = {
        { .name = "Block side", .type = MOUNT_DECK, .socket = false,
          .pos = { EC(0), EC(0), EC(0) }, .dir = { 0, -1, 0 }, .repeat = R_ONCE },
        { .name = "Head side", .type = MOUNT_DECK, .socket = true,
          .pos = { EC(0), EP(3, 1), EC(0) }, .dir = { 0, 1, 0 }, .repeat = R_ONCE },
        M_END
    },
    .prims = {
        { .kind = PRIM_BOX, .pos = { EC(0), EP(3, 0.5), EC(0) },
          .size = { EKPP(46, 2, 1, 1.0), EP(3, 1), EKP(46, 0, 1.0) },
          .rot = { 0, 0, 0 }, .color = 0x6F5A4A, .repeat = R_ONCE },
        { .kind = PRIM_END }
    },
},
{
    .id = "deck_plate", .name = "Deck plate", .category = CAT_BLOCK,
    .desc = "Torque plate bolted to the deck so the bores are honed round "
            "under the same stress the head will apply.",
    .material = MAT_STEEL, .color = 0x88909A,
    .params = {
        P_F("Length",    "length", 100, 900, 260, "mm", "Along the crankshaft."),
        P_F("Width",     "width",   60, 320, 140, "mm", "Across the block."),
        P_F("Thickness", "thick",    8,  50,  18, "mm", "Plate thickness."),
        P_END
    },
    .mounts = {
        { .name = "Deck face", .type = MOUNT_DECK, .socket = false,
          .pos = { EC(0), EC(0), EC(0) }, .dir = { 0, -1, 0 }, .repeat = R_ONCE },
        M_END
    },
    .prims = {
        { .kind = PRIM_BOX, .pos = { EC(0), EP(2, 0.5), EC(0) },
          .size = { EP(0, 1), EP(2, 1), EP(1, 1) }, .rot = { 0, 0, 0 }, .color = 0x88909A, .repeat = R_ONCE },
        { .kind = PRIM_END }
    },
},
{
    .id = "engine_case", .name = "Engine case", .category = CAT_BLOCK,
    .desc = "The outer casting that encloses the rotating assembly. Its size is "
            "not really a free choice -- File > Export > Generate Engine Case "
            "measures how far the pistons and rods actually swing through a "
            "full cycle and sizes this to fit around them with clearance to "
            "spare, the same way you would size a real case around a built "
            "short-block rather than the other way round. Dragging one in by "
            "hand instead just gives a plain box shell at these defaults.",
    .material = MAT_ALUMINIUM, .color = 0x8A9099,
    .params = {
        P_F("Length",       "length",        80, 1200, 320, "mm", "Along the crankshaft, clearance included."),
        P_F("Width",        "width",         60,  600, 220, "mm", "Across the engine, clearance included."),
        P_F("Height",       "height",       100,  900, 380, "mm", "Crank centreline span, clearance included."),
        P_F("Wall",         "wall",           3,   25,   6, "mm", "Casting wall thickness."),
        P_I("Feet",         "feet",           2,    8,   4,       "Mounting bosses along the bottom rail."),
        P_F("Foot spacing", "foot_spacing",  20,  300,  80, "mm", "Centre to centre between adjacent feet."),
        P_END
    },
    .mounts = {
        M_END
    },
    .prims = {
        /* Front and back walls (the "width" faces). */
        { .kind = PRIM_BOX, .pos = { EC(0), EC(0), E2(0, 1, 0.5, 3, -0.5) },
          .size = { EP(0, 1), EP(2, 1), EP(3, 1) }, .rot = { 0, 0, 0 }, .color = 0x8A9099, .repeat = R_ONCE },
        { .kind = PRIM_BOX, .pos = { EC(0), EC(0), E2(0, 1, -0.5, 3, 0.5) },
          .size = { EP(0, 1), EP(2, 1), EP(3, 1) }, .rot = { 0, 0, 0 }, .color = 0x8A9099, .repeat = R_ONCE },
        /* Left and right walls (the "length" faces). */
        { .kind = PRIM_BOX, .pos = { E2(0, 0, 0.5, 3, -0.5), EC(0), EC(0) },
          .size = { EP(3, 1), EP(2, 1), EP(1, 1) }, .rot = { 0, 0, 0 }, .color = 0x848A93, .repeat = R_ONCE },
        { .kind = PRIM_BOX, .pos = { E2(0, 0, -0.5, 3, 0.5), EC(0), EC(0) },
          .size = { EP(3, 1), EP(2, 1), EP(1, 1) }, .rot = { 0, 0, 0 }, .color = 0x848A93, .repeat = R_ONCE },
        /* Top and bottom, sealing the shell into a real enclosure. */
        { .kind = PRIM_BOX, .pos = { EC(0), E2(0, 2, 0.5, 3, -0.5), EC(0) },
          .size = { EP(0, 1), EP(3, 1), EP(1, 1) }, .rot = { 0, 0, 0 }, .color = 0x9096A0, .repeat = R_ONCE },
        { .kind = PRIM_BOX, .pos = { EC(0), E2(0, 2, -0.5, 3, 0.5), EC(0) },
          .size = { EP(0, 1), EP(3, 1), EP(1, 1) }, .rot = { 0, 0, 0 }, .color = 0x9096A0, .repeat = R_ONCE },
        /* Mounting feet hanging below the bottom rail, spread along the
         * crankshaft axis and centred the same way a bore array is. */
        { .kind = PRIM_BOX, .pos = { EC(0), EKP(-7, 2, -0.5), EC(0) },
          .size = { EC(26), EC(14), EC(26) }, .rot = { 0, 0, 0 }, .color = 0x6E747C,
          .repeat = { 4, { EP(5, 1), EC(0), EC(0) }, PHASE_NONE, -1, { 1, 0, 0 }, true } },
        { .kind = PRIM_END }
    },
},
{
    .id = "main_cap", .name = "Main cap", .category = CAT_BLOCK,
    .desc = "Clamps a crankshaft main journal into the block. The bolts through "
            "it carry every bit of combustion load that reaches the crank.",
    .material = MAT_STEEL, .color = 0x7B8289,
    .params = {
        P_F("Journal diameter", "journal", 20, 95, 46, "mm", "Matches the crank main journal."),
        P_F("Width",            "width",   12, 60, 28, "mm", "Along the crankshaft."),
        P_F("Bolt diameter",    "bolt",     6, 20, 11, "mm", "Two bolts per cap."),
        P_END
    },
    .mounts = {
        { .name = "Journal", .type = MOUNT_CRANK_MAIN, .socket = true,
          .pos = { EC(0), EC(0), EC(0) }, .dir = { 0, -1, 0 }, .repeat = R_ONCE },
        M_END
    },
    .prims = {
        { .kind = PRIM_BOX, .pos = { EC(0), EP(0, -0.45), EC(0) },
          .size = { EP(1, 1), EKP(16, 0, 0.9), EKP(34, 0, 1.6) }, .rot = { 0, 0, 0 }, .color = 0x7B8289, .repeat = R_ONCE },
        { .kind = PRIM_TUBE, .pos = { EC(0), EC(0), EC(0) },
          .size = { EKP(7, 0, 0.5), EP(1, 1), EP(0, 0.5) }, .rot = { 0, 0, 90 }, .color = 0x8E959C, .repeat = R_ONCE },
        { .kind = PRIM_END }
    },
},

/* ---------------------------------------------------------- valvetrain --- */
{
    .id = "camshaft", .name = "Camshaft", .category = CAT_VALVETRAIN,
    .desc = "Opens the valves. Lift says how far, duration says for how many "
            "crank degrees; more of either helps at high rpm and hurts at low.",
    .material = MAT_CAST_IRON, .color = 0x70747A,
    .params = {
        P_I("Lobes",        "lobes",     1,  16,   4,        "One per valve."),
        P_F("Lobe spacing", "spacing",  25, 160,  46, "mm",  "Distance between lobes."),
        P_F("Base circle",  "base",     16,  60,  30, "mm",  "Diameter of the round part of the lobe."),
        P_F("Lift",         "lift",      2,  20,   9, "mm",  "How far the lobe pushes past the base circle."),
        P_F("Duration",     "duration",170, 340, 240, "deg", "Crank degrees the valve stays off its seat."),
        P_F("Journal",      "journal",  14,  60,  28, "mm",  "Bearing journal diameter."),
        P_END
    },
    .mounts = {
        { .name = "Journal", .type = MOUNT_CAM_JOURNAL, .socket = false,
          .pos = { EKPP(-35, 1, 0, -0.5), EC(0), EC(0) }, .dir = { -1, 0, 0 }, .repeat = R_ONCE },
        { .name = "Drive end", .type = MOUNT_SHAFT, .socket = false,
          .pos = { EKPP(35, 1, 0, 0.5), EC(0), EC(0) }, .dir = { 1, 0, 0 }, .repeat = R_ONCE },
        { .name = "Lobe %d", .type = MOUNT_CAM_LOBE, .socket = true,
          .pos = { EC(0), E2(0, 2, 0.5, 3, 1.0), EC(0) }, .dir = { 0, 1, 0 },
          .repeat = { 0, { EP(1, 1), EC(0), EC(0) }, PHASE_EVEN, -1, { 1, 0, 0 }, true } },
        M_END
    },
    .prims = {
        { .kind = PRIM_CYL, .pos = { EC(0), EC(0), EC(0) },
          .size = { EP(5, 0.5), EKPP(70, 1, 0, 1.0), EC(0) }, .rot = { 0, 0, 90 }, .color = 0x70747A, .repeat = R_ONCE },
        { .kind = PRIM_CYL, .pos = { EC(0), EP(3, 0.35), EC(0) },
          .size = { E2(0, 2, 0.5, 3, 0.5), EC(15), EC(0) }, .rot = { 0, 0, 90 }, .color = 0x878B92,
          .repeat = { 0, { EP(1, 1), EC(0), EC(0) }, PHASE_EVEN, -1, { 1, 0, 0 }, true } },
        { .kind = PRIM_END }
    },
},
{
    .id = "intake_valve", .name = "Intake valve", .category = CAT_VALVETRAIN,
    .desc = "Lets the fresh charge in. It is bigger than the exhaust valve "
            "because the incoming mixture is pushed only by atmospheric pressure.",
    .material = MAT_STEEL, .color = 0xA4ABB3,
    .params = {
        P_F("Head diameter", "head",   12,  70,  36, "mm",  "Bigger head flows more air."),
        P_F("Stem diameter", "stem",    3,  14,   7, "mm",  "Thinner stem flows better but bends easier."),
        P_F("Length",        "length", 60, 220, 110, "mm",  "Seat face to stem tip."),
        P_F("Seat angle",    "seat",   30,  60,  45, "deg", "Angle of the sealing face."),
        P_END
    },
    .mounts = {
        { .name = "Seat", .type = MOUNT_VALVE_SEAT, .socket = false,
          .pos = { EC(0), EC(0), EC(0) }, .dir = { 0, -1, 0 }, .repeat = R_ONCE },
        { .name = "Stem tip", .type = MOUNT_VALVE_STEM, .socket = false,
          .pos = { EC(0), EP(2, 1), EC(0) }, .dir = { 0, 1, 0 }, .repeat = R_ONCE },
        M_END
    },
    .prims = {
        { .kind = PRIM_CONE, .pos = { EC(0), EC(5), EC(0) },
          .size = { EP(0, 0.5), EC(11), EC(0) }, .rot = { 0, 0, 0 }, .color = 0xA4ABB3, .repeat = R_ONCE },
        { .kind = PRIM_CYL, .pos = { EC(0), EP(2, 0.5), EC(0) },
          .size = { EP(1, 0.5), EP(2, 1), EC(0) }, .rot = { 0, 0, 0 }, .color = 0xB8BFC6, .repeat = R_ONCE },
        { .kind = PRIM_END }
    },
},
{
    .id = "exhaust_valve", .name = "Exhaust valve", .category = CAT_VALVETRAIN,
    .desc = "Dumps the burnt charge. It runs red hot, so it is smaller and "
            "often sodium filled to move heat down the stem.",
    .material = MAT_STEEL, .color = 0x9AA0A6,
    .params = {
        P_F("Head diameter", "head",   10,  60,  30, "mm",  "Smaller than the intake valve."),
        P_F("Stem diameter", "stem",    3,  14,   7, "mm",  "Stem diameter."),
        P_F("Length",        "length", 60, 220, 110, "mm",  "Seat face to stem tip."),
        P_F("Seat angle",    "seat",   30,  60,  45, "deg", "Angle of the sealing face."),
        P_END
    },
    .mounts = {
        { .name = "Seat", .type = MOUNT_VALVE_SEAT, .socket = false,
          .pos = { EC(0), EC(0), EC(0) }, .dir = { 0, -1, 0 }, .repeat = R_ONCE },
        { .name = "Stem tip", .type = MOUNT_VALVE_STEM, .socket = false,
          .pos = { EC(0), EP(2, 1), EC(0) }, .dir = { 0, 1, 0 }, .repeat = R_ONCE },
        M_END
    },
    .prims = {
        { .kind = PRIM_CONE, .pos = { EC(0), EC(5), EC(0) },
          .size = { EP(0, 0.5), EC(11), EC(0) }, .rot = { 0, 0, 0 }, .color = 0x8E9298, .repeat = R_ONCE },
        { .kind = PRIM_CYL, .pos = { EC(0), EP(2, 0.5), EC(0) },
          .size = { EP(1, 0.5), EP(2, 1), EC(0) }, .rot = { 0, 0, 0 }, .color = 0xA6ACB2, .repeat = R_ONCE },
        { .kind = PRIM_END }
    },
},
{
    .id = "valve_spring", .name = "Valve spring", .category = CAT_VALVETRAIN,
    .desc = "Slams the valve shut behind the cam lobe. Too soft and the valve "
            "floats at high rpm; too stiff and it eats the cam.",
    .material = MAT_STEEL, .color = 0xB0B6BD,
    .params = {
        P_F("Free length",  "free",   20, 130,  55, "mm",   "Length with nothing pushing on it."),
        P_F("Outer diameter","od",    16,  60,  32, "mm",   "Coil outside diameter."),
        P_F("Rate",         "rate",    8, 140,  40, "N/mm", "Force needed per millimetre of compression."),
        P_F("Wire diameter","wire",    2,   8, 3.8, "mm",   "Spring wire thickness."),
        P_I("Coils",        "coils",   4,  16,   7,         "Number of active coils."),
        P_END
    },
    .mounts = {
        { .name = "Stem", .type = MOUNT_VALVE_STEM, .socket = true,
          .pos = { EC(0), EC(0), EC(0) }, .dir = { 0, 1, 0 }, .repeat = R_ONCE },
        /* The valve's tip shows through the top, for a rocker to push on. */
        { .name = "Stem tip", .type = MOUNT_VALVE_STEM, .socket = false,
          .pos = { EC(0), EC(0), EC(0) }, .dir = { 0, 1, 0 }, .repeat = R_ONCE },
        M_END
    },
    .prims = {
        /* Hangs down round the stem from its tip. */
        { .kind = PRIM_HELIX, .pos = { EC(0), EP(0, -0.5), EC(0) },
          .size = { E2(0, 1, 0.5, 3, -0.5), EP(0, 1), EP(3, 0.5) }, .aux = EP(4, 1),
          .rot = { 0, 0, 0 }, .color = 0xB0B6BD, .repeat = R_ONCE },
        { .kind = PRIM_END }
    },
},
{
    .id = "retainer", .name = "Valve spring retainer", .category = CAT_VALVETRAIN,
    .desc = "Cap that locks onto the valve stem and gives the spring something to push against.",
    .material = MAT_STEEL, .color = 0x9CA3AA,
    .params = {
        P_F("Diameter",  "dia",   14, 60, 30, "mm", "Outer diameter."),
        P_F("Thickness", "thick",  3, 16,  7, "mm", "Cap thickness."),
        P_F("Stem bore", "bore",   3, 14,  7, "mm", "Fits the valve stem."),
        P_END
    },
    .mounts = {
        { .name = "Stem", .type = MOUNT_VALVE_STEM, .socket = true,
          .pos = { EC(0), EC(0), EC(0) }, .dir = { 0, 1, 0 }, .repeat = R_ONCE },
        M_END
    },
    .prims = {
        { .kind = PRIM_TUBE, .pos = { EC(0), EP(1, 0.5), EC(0) },
          .size = { EP(0, 0.5), EP(1, 1), EP(2, 0.5) }, .rot = { 0, 0, 0 }, .color = 0x9CA3AA, .repeat = R_ONCE },
        { .kind = PRIM_END }
    },
},
{
    .id = "rocker_arm", .name = "Rocker arm", .category = CAT_VALVETRAIN,
    .desc = "Lever that multiplies cam lift. A 1.5 ratio rocker turns 9 mm of "
            "cam lift into 13.5 mm at the valve.",
    .material = MAT_STEEL, .color = 0x8D949B,
    .params = {
        P_F("Ratio",  "ratio",  1.0, 2.4, 1.5, "",   "Valve lift divided by cam lift."),
        P_F("Length", "length",  40, 180,  85, "mm", "Overall length."),
        P_F("Width",  "width",    8,  40,  18, "mm", "Arm width."),
        P_F("Pivot bore","pivot", 6,  30,  14, "mm", "Shaft or stud bore."),
        P_END
    },
    .mounts = {
        { .name = "Valve tip", .type = MOUNT_VALVE_STEM, .socket = true,
          .pos = { EC(0), EC(0), EP(1, 0.42) }, .dir = { 0, -1, 0 }, .repeat = R_ONCE },
        { .name = "Pushrod cup", .type = MOUNT_PUSHROD_END, .socket = true,
          .pos = { EC(0), EC(0), EP(1, -0.28) }, .dir = { 0, -1, 0 }, .repeat = R_ONCE },
        M_END
    },
    .prims = {
        { .kind = PRIM_BOX, .pos = { EC(0), EC(0), EP(1, 0.07) },
          .size = { EP(2, 1), EKP(6, 2, 0.55), EP(1, 0.7) }, .rot = { 0, 0, 0 }, .color = 0x8D949B, .repeat = R_ONCE },
        { .kind = PRIM_TUBE, .pos = { EC(0), EC(0), EC(0) },
          .size = { EKP(6, 3, 0.5), EKP(4, 2, 1), EP(3, 0.5) }, .rot = { 0, 0, 90 }, .color = 0xA0A7AE, .repeat = R_ONCE },
        { .kind = PRIM_END }
    },
},
{
    .id = "pushrod", .name = "Pushrod", .category = CAT_VALVETRAIN,
    .desc = "Carries lifter motion up to the rocker in a cam-in-block engine. "
            "Long and thin, so it flexes and limits rpm.",
    .material = MAT_STEEL, .color = 0xA2A9B0,
    .params = {
        P_F("Length",   "length", 70, 450, 220, "mm", "End to end."),
        P_F("Diameter", "dia",     4,  18,   9, "mm", "Tube diameter."),
        P_F("Wall",     "wall",  0.5,   4, 1.2, "mm", "Tube wall thickness."),
        P_END
    },
    .mounts = {
        { .name = "Lifter end", .type = MOUNT_PUSHROD_END, .socket = false,
          .pos = { EC(0), EC(0), EC(0) }, .dir = { 0, -1, 0 }, .repeat = R_ONCE },
        { .name = "Rocker end", .type = MOUNT_PUSHROD_END, .socket = false,
          .pos = { EC(0), EP(0, 1), EC(0) }, .dir = { 0, 1, 0 }, .repeat = R_ONCE },
        M_END
    },
    .prims = {
        { .kind = PRIM_TUBE, .pos = { EC(0), EP(0, 0.5), EC(0) },
          .size = { EP(1, 0.5), EP(0, 1), E2(0, 1, 0.5, 2, -1.0) }, .rot = { 0, 0, 0 }, .color = 0xA2A9B0, .repeat = R_ONCE },
        { .kind = PRIM_END }
    },
},
{
    .id = "lifter", .name = "Lifter / tappet", .category = CAT_VALVETRAIN,
    .desc = "Rides the cam lobe and passes the motion on. A hydraulic one "
            "self-adjusts; a solid one is noisier but survives more rpm.",
    .material = MAT_STEEL, .color = 0x969DA4,
    .params = {
        P_F("Diameter", "dia",    8, 40, 21, "mm", "Bigger foot can follow a more aggressive lobe."),
        P_F("Length",   "length",20,110, 52, "mm", "Body length."),
        P_B("Hydraulic","hyd",     1,             "Self-adjusting, at the cost of some high-rpm stability."),
        P_END
    },
    .mounts = {
        { .name = "Cam lobe", .type = MOUNT_CAM_LOBE, .socket = false,
          .pos = { EC(0), EC(0), EC(0) }, .dir = { 0, -1, 0 }, .repeat = R_ONCE },
        { .name = "Pushrod cup", .type = MOUNT_PUSHROD_END, .socket = true,
          .pos = { EC(0), EP(1, 1), EC(0) }, .dir = { 0, 1, 0 }, .repeat = R_ONCE },
        M_END
    },
    .prims = {
        { .kind = PRIM_CYL, .pos = { EC(0), EP(1, 0.5), EC(0) },
          .size = { EP(0, 0.5), EP(1, 1), EC(0) }, .rot = { 0, 0, 0 }, .color = 0x969DA4, .repeat = R_ONCE },
        { .kind = PRIM_END }
    },
},
{
    .id = "timing_gear", .name = "Timing gear", .category = CAT_VALVETRAIN,
    .desc = "Sprocket on the crank or cam. The cam gear has twice the teeth of "
            "the crank gear, because the cam turns at half crank speed.",
    .material = MAT_STEEL, .color = 0x8A9198,
    .params = {
        P_I("Teeth", "teeth", 10, 96, 36,        "Tooth count sets the ratio."),
        P_F("Pitch", "pitch",  4, 18, 9.525, "mm","Distance between teeth along the belt."),
        P_F("Width", "width",  5, 40, 14, "mm",  "Face width."),
        P_END
    },
    .mounts = {
        { .name = "Shaft", .type = MOUNT_SHAFT, .socket = true,
          .pos = { EC(0), EC(0), EC(0) }, .dir = { 1, 0, 0 }, .repeat = R_ONCE },
        { .name = "Belt", .type = MOUNT_BELT, .socket = true,
          .pos = { EP(2, 0.5), EPP(0, 1, 0.15915), EC(0) }, .dir = { 0, 1, 0 }, .repeat = R_ONCE },
        M_END
    },
    .prims = {
        { .kind = PRIM_CYL, .pos = { EP(2, 0.5), EC(0), EC(0) },
          .size = { EPP(0, 1, 0.15915), EP(2, 1), EC(0) }, .rot = { 0, 0, 90 }, .color = 0x8A9198, .repeat = R_ONCE },
        { .kind = PRIM_END }
    },
},
{
    .id = "timing_belt", .name = "Timing belt / chain", .category = CAT_VALVETRAIN,
    .desc = "Keeps the cam in step with the crank. Get this wrong by a tooth "
            "and the valves meet the pistons.",
    .material = MAT_RUBBER, .color = 0x2E2E32,
    .params = {
        P_F("Span",  "span",  60, 800, 260, "mm", "Centre distance between the two gears."),
        P_F("Width", "width",  6,  50,  22, "mm", "Belt width."),
        P_E("Type",  "type",  BELT_LABELS, 1,     "A chain lasts longer; a belt is quieter."),
        P_END
    },
    .mounts = {
        { .name = "Drive gear", .type = MOUNT_BELT, .socket = false,
          .pos = { EC(0), EC(0), EC(0) }, .dir = { 0, -1, 0 }, .repeat = R_ONCE },
        { .name = "Driven gear", .type = MOUNT_BELT, .socket = false,
          .pos = { EC(0), EP(0, 1), EC(0) }, .dir = { 0, 1, 0 }, .repeat = R_ONCE },
        M_END
    },
    .prims = {
        { .kind = PRIM_BOX, .pos = { EC(0), EP(0, 0.5), EC(0) },
          .size = { EP(1, 1), EP(0, 1), EC(6) }, .rot = { 0, 0, 0 }, .color = 0x2E2E32, .repeat = R_ONCE },
        { .kind = PRIM_END }
    },
},

/* --------------------------------------------------- intake and exhaust --- */
{
    .id = "intake_manifold", .name = "Intake manifold", .category = CAT_INDUCTION,
    .desc = "Feeds air to each cylinder. Long thin runners help low-rpm torque, "
            "short fat ones help top-end power.",
    .material = MAT_ALUMINIUM, .color = 0xAEB4BC,
    .params = {
        P_I("Runners",      "runners",   1,   8,   2,        "One per cylinder."),
        P_F("Runner length","run_len",  60, 700, 160, "mm",  "Plenum to port. Long thin runners fill the cylinder better at low rpm."),
        P_F("Runner bore",  "run_dia",  16,  80,  38, "mm",  "Runner inside diameter."),
        P_F("Plenum volume","plenum",  0.2,  12,   2, "L",   "Air reservoir the runners draw from."),
        P_F("Spacing",      "spacing",  40, 220,  92, "mm",  "Matches the head port spacing."),
        P_END
    },
    .mounts = {
        { .name = "Port %d", .type = MOUNT_INTAKE_PORT, .socket = false,
          .pos = { EC(0), EC(0), EC(0) }, .dir = { 0, 0, -1 },
          .repeat = { 0, { EP(4, 1), EC(0), EC(0) }, PHASE_NONE, -1, { 1, 0, 0 }, true } },
        { .name = "Throttle flange", .type = MOUNT_INTAKE_PORT, .socket = true,
          .pos = { EC(0), EP(1, 0.55), EP(1, -0.85) }, .dir = { 0, 0, -1 }, .repeat = R_ONCE },
        M_END
    },
    .prims = {
        { .kind = PRIM_CYL, .pos = { EC(0), EP(1, 0.28), EP(1, -0.5) },
          .size = { EP(2, 0.5), EP(1, 1), EC(0) }, .rot = { -55, 0, 0 }, .color = 0xAEB4BC,
          .repeat = { 0, { EP(4, 1), EC(0), EC(0) }, PHASE_NONE, -1, { 1, 0, 0 }, true } },
        { .kind = PRIM_BOX, .pos = { EC(0), EP(1, 0.55), EP(1, -0.72) },
          .size = { EKPP(60, 4, 0, 1.0), EP(2, 1.4), EP(2, 1.6) }, .rot = { 0, 0, 0 }, .color = 0x9EA4AC, .repeat = R_ONCE },
        { .kind = PRIM_END }
    },
},
{
    .id = "throttle_body", .name = "Throttle body", .category = CAT_INDUCTION,
    .desc = "The butterfly you control with your right foot. Closed, the engine "
            "pulls hard against a blocked pipe and makes no power.",
    .material = MAT_ALUMINIUM, .color = 0xBAC0C8,
    .params = {
        P_F("Bore",    "bore",    16, 120,  48, "mm",  "Throttle bore diameter."),
        P_F("Opening", "opening",  0,  90,  90, "deg", "Butterfly angle. 90 is wide open."),
        P_F("Length",  "length",  20, 140,  60, "mm",  "Body length."),
        P_END
    },
    .mounts = {
        { .name = "Manifold", .type = MOUNT_INTAKE_PORT, .socket = false,
          .pos = { EC(0), EC(0), EC(0) }, .dir = { 0, 0, 1 }, .repeat = R_ONCE },
        { .name = "Inlet", .type = MOUNT_INTAKE_PORT, .socket = true,
          .pos = { EC(0), EC(0), EP(2, -1) }, .dir = { 0, 0, -1 }, .repeat = R_ONCE },
        M_END
    },
    .prims = {
        { .kind = PRIM_TUBE, .pos = { EC(0), EC(0), EP(2, -0.5) },
          .size = { EKP(9, 0, 0.5), EP(2, 1), EP(0, 0.5) }, .rot = { 90, 0, 0 }, .color = 0xBAC0C8, .repeat = R_ONCE },
        { .kind = PRIM_END }
    },
},
{
    .id = "air_filter", .name = "Air filter", .category = CAT_INDUCTION,
    .desc = "Keeps grit out of the engine. Every filter costs some pressure, "
            "and that pressure drop comes straight off the power.",
    .material = MAT_PLASTIC, .color = 0x4A5058,
    .params = {
        P_F("Diameter",    "dia",     50, 320, 150, "mm", "Element outside diameter."),
        P_F("Length",      "length",  40, 400, 140, "mm", "Element length."),
        P_E("Media",       "media",   FILTER_LABELS, 0,   "Paper filters best, gauze flows best."),
        P_F("Restriction", "restr",    0,   1, 0.15, "",  "Fraction of inlet pressure lost at full flow."),
        P_END
    },
    .mounts = {
        { .name = "Outlet", .type = MOUNT_INTAKE_PORT, .socket = false,
          .pos = { EC(0), EC(0), EC(0) }, .dir = { 0, 0, 1 }, .repeat = R_ONCE },
        M_END
    },
    .prims = {
        { .kind = PRIM_TUBE, .pos = { EC(0), EC(0), EP(1, -0.5) },
          .size = { EP(0, 0.5), EP(1, 1), EP(0, 0.28) }, .rot = { 90, 0, 0 }, .color = 0xD8D2C0, .repeat = R_ONCE },
        { .kind = PRIM_CYL, .pos = { EC(0), EC(0), EP(1, -1) },
          .size = { EP(0, 0.5), EC(8), EC(0) }, .rot = { 90, 0, 0 }, .color = 0x4A5058, .repeat = R_ONCE },
        { .kind = PRIM_END }
    },
},
{
    .id = "exhaust_header", .name = "Exhaust header", .category = CAT_INDUCTION,
    .desc = "Individual primary pipes into a collector. Tuned lengths use the "
            "pressure wave from one cylinder to help scavenge the next.",
    .material = MAT_STEEL, .color = 0x7C8189,
    .params = {
        P_I("Cylinders",     "cyl",       1,   8,   2,       "One primary per cylinder."),
        P_F("Primary bore",  "prim_dia", 20,  90,  38, "mm", "Primary pipe diameter."),
        P_F("Primary length","prim_len",150,1000, 280, "mm", "Port to collector."),
        P_F("Collector bore","coll_dia", 30, 130,  55, "mm", "Where the primaries meet."),
        P_F("Spacing",       "spacing",  40, 220,  92, "mm", "Matches the head port spacing."),
        P_END
    },
    .mounts = {
        { .name = "Port %d", .type = MOUNT_EXHAUST_PORT, .socket = false,
          .pos = { EC(0), EC(0), EC(0) }, .dir = { 0, 0, 1 },
          .repeat = { 0, { EP(4, 1), EC(0), EC(0) }, PHASE_NONE, -1, { 1, 0, 0 }, true } },
        { .name = "Collector", .type = MOUNT_EXHAUST_PORT, .socket = true,
          .pos = { EC(0), EP(2, -0.55), EP(2, 0.55) }, .dir = { 0, 0, 1 }, .repeat = R_ONCE },
        M_END
    },
    .prims = {
        { .kind = PRIM_CYL, .pos = { EC(0), EP(2, -0.26), EP(2, 0.26) },
          .size = { EP(1, 0.5), EP(2, 1), EC(0) }, .rot = { -45, 0, 0 }, .color = 0x7C8189,
          .repeat = { 0, { EP(4, 1), EC(0), EC(0) }, PHASE_NONE, -1, { 1, 0, 0 }, true } },
        { .kind = PRIM_CYL, .pos = { EC(0), EP(2, -0.58), EP(2, 0.58) },
          .size = { EP(3, 0.5), EC(70), EC(0) }, .rot = { -45, 0, 0 }, .color = 0x6E737B, .repeat = R_ONCE },
        { .kind = PRIM_END }
    },
},
{
    .id = "exhaust_pipe", .name = "Exhaust pipe", .category = CAT_INDUCTION,
    .desc = "Plain pipe. Too narrow and it chokes the engine, too wide and the "
            "gas slows down and low-rpm scavenging suffers.",
    .material = MAT_STEEL, .color = 0x757A82,
    .params = {
        P_F("Diameter", "dia",    20, 140,  50, "mm", "Inside diameter."),
        P_F("Length",   "length", 80,2500, 600, "mm", "Pipe length."),
        P_F("Wall",     "wall",  0.6,   5, 1.5, "mm", "Tube wall thickness."),
        P_END
    },
    .mounts = {
        { .name = "Inlet", .type = MOUNT_EXHAUST_PORT, .socket = false,
          .pos = { EC(0), EC(0), EC(0) }, .dir = { 0, 0, -1 }, .repeat = R_ONCE },
        { .name = "Outlet", .type = MOUNT_EXHAUST_PORT, .socket = true,
          .pos = { EC(0), EC(0), EP(1, 1) }, .dir = { 0, 0, 1 }, .repeat = R_ONCE },
        M_END
    },
    .prims = {
        { .kind = PRIM_TUBE, .pos = { EC(0), EC(0), EP(1, 0.5) },
          .size = { E2(0, 0, 0.5, 2, 1.0), EP(1, 1), EP(0, 0.5) }, .rot = { 90, 0, 0 }, .color = 0x757A82, .repeat = R_ONCE },
        { .kind = PRIM_END }
    },
},
{
    .id = "muffler", .name = "Muffler", .category = CAT_INDUCTION,
    .desc = "Trades noise for backpressure. The quieter you make it, the more "
            "the engine has to push against on every exhaust stroke.",
    .material = MAT_STEEL, .color = 0x6F747C,
    .params = {
        P_F("Diameter",     "dia",     60, 300, 140, "mm", "Case diameter."),
        P_F("Length",       "length", 120, 900, 400, "mm", "Case length."),
        P_F("Backpressure", "backp",    0,   1, 0.3, "",   "Fraction of exhaust pressure it holds back."),
        P_END
    },
    .mounts = {
        { .name = "Inlet", .type = MOUNT_EXHAUST_PORT, .socket = false,
          .pos = { EC(0), EC(0), EC(0) }, .dir = { 0, 0, -1 }, .repeat = R_ONCE },
        { .name = "Tailpipe", .type = MOUNT_EXHAUST_PORT, .socket = true,
          .pos = { EC(0), EC(0), EP(1, 1) }, .dir = { 0, 0, 1 }, .repeat = R_ONCE },
        M_END
    },
    .prims = {
        { .kind = PRIM_CYL, .pos = { EC(0), EC(0), EP(1, 0.5) },
          .size = { EP(0, 0.5), EP(1, 1), EC(0) }, .rot = { 90, 0, 0 }, .color = 0x6F747C, .repeat = R_ONCE },
        { .kind = PRIM_END }
    },
},

/* ---------------------------------------------------------------- fuel --- */
{
    .id = "fuel_tank", .name = "Fuel tank", .category = CAT_FUEL,
    .desc = "Holds the fuel. Which fuel it holds is chosen in the simulation "
            "settings, and it matters a lot.",
    .material = MAT_PLASTIC, .color = 0x3D444D,
    .params = {
        P_F("Capacity", "cap",     1,  120,  12, "L",  "Volume of fuel."),
        P_F("Width",    "width",  80,  900, 320, "mm", "Across the tank."),
        P_F("Height",   "height", 60,  600, 220, "mm", "Tank height."),
        P_F("Depth",    "depth",  60,  700, 200, "mm", "Front to back."),
        P_END
    },
    .mounts = {
        { .name = "Outlet", .type = MOUNT_FLUID_PORT, .socket = true,
          .pos = { EC(0), EC(0), EP(3, 0.5) }, .dir = { 0, 0, 1 }, .repeat = R_ONCE },
        M_END
    },
    .prims = {
        { .kind = PRIM_BOX, .pos = { EC(0), EP(2, 0.5), EC(0) },
          .size = { EP(1, 1), EP(2, 1), EP(3, 1) }, .rot = { 0, 0, 0 }, .color = 0x3D444D, .repeat = R_ONCE },
        { .kind = PRIM_END }
    },
},
{
    .id = "fuel_pump", .name = "Fuel pump", .category = CAT_FUEL,
    .desc = "Moves fuel from the tank to the injectors or carburettor at a "
            "pressure the metering device expects.",
    .material = MAT_ALUMINIUM, .color = 0x9EA5AD,
    .params = {
        P_F("Flow",     "flow",  10, 600, 120, "L/h",  "Delivery at rated pressure. Must beat what the engine burns."),
        P_F("Pressure", "press",0.1,  10,   3, "bar",  "Injection needs around 3 bar; a carburettor wants well under 1."),
        P_END
    },
    .mounts = {
        { .name = "Inlet", .type = MOUNT_FLUID_PORT, .socket = false,
          .pos = { EC(0), EC(0), EC(-30) }, .dir = { 0, 0, -1 }, .repeat = R_ONCE },
        { .name = "Outlet", .type = MOUNT_FLUID_PORT, .socket = true,
          .pos = { EC(0), EC(0), EC(30) }, .dir = { 0, 0, 1 }, .repeat = R_ONCE },
        M_END
    },
    .prims = {
        { .kind = PRIM_CYL, .pos = { EC(0), EC(0), EC(0) },
          .size = { EC(24), EC(60), EC(0) }, .rot = { 90, 0, 0 }, .color = 0x9EA5AD, .repeat = R_ONCE },
        { .kind = PRIM_END }
    },
},
{
    .id = "fuel_line", .name = "Fuel line", .category = CAT_FUEL,
    .desc = "Hose between tank, pump and metering device.",
    .material = MAT_RUBBER, .color = 0x33383E,
    .params = {
        P_F("Diameter", "dia",     3,  20,   8, "mm", "Inside diameter."),
        P_F("Length",   "length", 50,3000, 600, "mm", "Hose length."),
        P_END
    },
    .mounts = {
        { .name = "End A", .type = MOUNT_FLUID_PORT, .socket = false,
          .pos = { EC(0), EC(0), EC(0) }, .dir = { 0, 0, -1 }, .repeat = R_ONCE },
        { .name = "End B", .type = MOUNT_FLUID_PORT, .socket = false,
          .pos = { EC(0), EC(0), EP(1, 1) }, .dir = { 0, 0, 1 }, .repeat = R_ONCE },
        M_END
    },
    .prims = {
        { .kind = PRIM_CYL, .pos = { EC(0), EC(0), EP(1, 0.5) },
          .size = { EKP(2, 0, 0.5), EP(1, 1), EC(0) }, .rot = { 90, 0, 0 }, .color = 0x33383E, .repeat = R_ONCE },
        { .kind = PRIM_END }
    },
},
{
    .id = "injector", .name = "Fuel injector", .category = CAT_FUEL,
    .desc = "Sprays a metered shot of fuel into the port. Its flow rate caps "
            "how much fuel the engine can burn, and therefore its power.",
    .material = MAT_PLASTIC, .color = 0x454B54,
    .params = {
        P_F("Flow rate",   "flow",  40, 2000, 320, "cc/min", "Static flow at rated pressure."),
        P_F("Spray angle", "spray",  5,   90,  30, "deg",    "Cone angle of the spray."),
        P_F("Length",      "length",40,  140,  70, "mm",     "Body length."),
        P_END
    },
    .mounts = {
        { .name = "Fuel rail", .type = MOUNT_FLUID_PORT, .socket = false,
          .pos = { EC(0), EP(2, 1), EC(0) }, .dir = { 0, 1, 0 }, .repeat = R_ONCE },
        { .name = "Port", .type = MOUNT_INTAKE_PORT, .socket = false,
          .pos = { EC(0), EC(0), EC(0) }, .dir = { 0, -1, 0 }, .repeat = R_ONCE },
        M_END
    },
    .prims = {
        { .kind = PRIM_CYL, .pos = { EC(0), EP(2, 0.5), EC(0) },
          .size = { EC(9), EP(2, 1), EC(0) }, .rot = { 0, 0, 0 }, .color = 0x454B54, .repeat = R_ONCE },
        { .kind = PRIM_CONE, .pos = { EC(0), EC(-6), EC(0) },
          .size = { EC(6), EC(12), EC(0) }, .rot = { 180, 0, 0 }, .color = 0x8E959C, .repeat = R_ONCE },
        { .kind = PRIM_END }
    },
},
{
    .id = "carburettor", .name = "Carburettor", .category = CAT_FUEL,
    .desc = "Meters fuel with nothing but airflow and a calibrated hole. "
            "Simple, and completely at the mercy of air density.",
    .material = MAT_ALUMINIUM, .color = 0xA6ACB4,
    .params = {
        P_F("Venturi bore", "venturi", 10,  80,  30, "mm", "The narrow throat that creates the suction."),
        P_F("Main jet",     "jet",    0.4,   4, 1.4, "mm", "Fuel metering hole. Bigger jet, richer mixture."),
        P_F("Float level",  "float",    2,  30,  14, "mm", "Fuel height in the bowl."),
        P_END
    },
    .mounts = {
        { .name = "Manifold", .type = MOUNT_INTAKE_PORT, .socket = false,
          .pos = { EC(0), EC(0), EC(0) }, .dir = { 0, -1, 0 }, .repeat = R_ONCE },
        { .name = "Inlet", .type = MOUNT_INTAKE_PORT, .socket = true,
          .pos = { EC(0), EC(80), EC(0) }, .dir = { 0, 1, 0 }, .repeat = R_ONCE },
        { .name = "Fuel inlet", .type = MOUNT_FLUID_PORT, .socket = true,
          .pos = { EKP(30, 0, 0.5), EC(30), EC(0) }, .dir = { 1, 0, 0 }, .repeat = R_ONCE },
        M_END
    },
    .prims = {
        { .kind = PRIM_TUBE, .pos = { EC(0), EC(40), EC(0) },
          .size = { EKP(12, 0, 0.5), EC(80), EP(0, 0.5) }, .rot = { 0, 0, 0 }, .color = 0xA6ACB4, .repeat = R_ONCE },
        { .kind = PRIM_BOX, .pos = { EKP(28, 0, 0.5), EC(24), EC(0) },
          .size = { EC(46), EC(44), EC(50) }, .rot = { 0, 0, 0 }, .color = 0x969DA5, .repeat = R_ONCE },
        { .kind = PRIM_END }
    },
},
{
    .id = "fuel_rail", .name = "Fuel rail", .category = CAT_FUEL,
    .desc = "Pressurised pipe that feeds every injector from one supply.",
    .material = MAT_ALUMINIUM, .color = 0xB0B6BE,
    .params = {
        P_F("Length",   "length",  60, 900, 240, "mm", "Rail length."),
        P_F("Diameter", "dia",      8,  50,  22, "mm", "Outside diameter."),
        P_I("Injectors","inj",      1,   8,   2,       "Injector ports."),
        P_F("Spacing",  "spacing", 40, 220,  92, "mm", "Matches the port spacing."),
        P_END
    },
    .mounts = {
        { .name = "Supply", .type = MOUNT_FLUID_PORT, .socket = false,
          .pos = { EP(0, -0.5), EC(0), EC(0) }, .dir = { -1, 0, 0 }, .repeat = R_ONCE },
        { .name = "Injector %d", .type = MOUNT_FLUID_PORT, .socket = true,
          .pos = { EC(0), EP(1, -0.5), EC(0) }, .dir = { 0, -1, 0 },
          .repeat = { 2, { EP(3, 1), EC(0), EC(0) }, PHASE_NONE, -1, { 1, 0, 0 }, true } },
        M_END
    },
    .prims = {
        { .kind = PRIM_CYL, .pos = { EC(0), EC(0), EC(0) },
          .size = { EP(1, 0.5), EP(0, 1), EC(0) }, .rot = { 0, 0, 90 }, .color = 0xB0B6BE, .repeat = R_ONCE },
        { .kind = PRIM_END }
    },
},

/* ------------------------------------------------------------ ignition --- */
{
    .id = "spark_plug", .name = "Spark plug", .category = CAT_IGNITION,
    .desc = "Lights the mixture. Useless on a fuel that will not ignite from a "
            "spark, which is exactly the problem with kerosene.",
    .material = MAT_CERAMIC, .color = 0xE4E0D4,
    .params = {
        P_F("Thread size", "thread", 8, 20, 14, "mm",  "Thread diameter into the head."),
        P_F("Reach",       "reach",  6, 32, 19, "mm",  "How far the threads go in."),
        P_E("Heat range",  "heat",   HEAT_LABELS, 1,   "A hot plug self-cleans; a cold plug survives boost."),
        P_F("Gap",         "gap",  0.3,  2, 0.8, "mm", "Electrode gap. Wider gap, fatter spark, harder to fire."),
        P_END
    },
    .mounts = {
        { .name = "Head", .type = MOUNT_SPARK_HOLE, .socket = false,
          .pos = { EC(0), EC(0), EC(0) }, .dir = { 0, -1, 0 }, .repeat = R_ONCE },
        { .name = "Terminal", .type = MOUNT_ELECTRICAL, .socket = false,
          .pos = { EC(0), EC(72), EC(0) }, .dir = { 0, 1, 0 }, .repeat = R_ONCE },
        M_END
    },
    .prims = {
        { .kind = PRIM_CYL, .pos = { EC(0), EP(1, 0.5), EC(0) },
          .size = { EP(0, 0.5), EP(1, 1), EC(0) }, .rot = { 0, 0, 0 }, .color = 0x9AA1A8, .repeat = R_ONCE },
        { .kind = PRIM_CYL, .pos = { EC(0), EKP(30, 1, 1), EC(0) },
          .size = { EP(0, 0.62), EC(58), EC(0) }, .rot = { 0, 0, 0 }, .color = 0xE4E0D4, .repeat = R_ONCE },
        { .kind = PRIM_END }
    },
},
{
    .id = "ignition_coil", .name = "Ignition coil", .category = CAT_IGNITION,
    .desc = "Steps twelve volts up to tens of thousands, long enough to jump "
            "the plug gap under compression.",
    .material = MAT_PLASTIC, .color = 0x3A3F47,
    .params = {
        P_F("Output",  "kv",     5,  60,  28, "kV", "Peak secondary voltage."),
        P_F("Dwell",   "dwell",0.5,  12, 3.2, "ms", "Charge time. Too little and the spark is weak."),
        P_END
    },
    .mounts = {
        { .name = "High tension", .type = MOUNT_ELECTRICAL, .socket = true,
          .pos = { EC(0), EC(-30), EC(0) }, .dir = { 0, -1, 0 }, .repeat = R_ONCE },
        M_END
    },
    .prims = {
        { .kind = PRIM_CYL, .pos = { EC(0), EC(0), EC(0) },
          .size = { EC(24), EC(60), EC(0) }, .rot = { 0, 0, 0 }, .color = 0x3A3F47, .repeat = R_ONCE },
        { .kind = PRIM_END }
    },
},
{
    .id = "distributor", .name = "Distributor", .category = CAT_IGNITION,
    .desc = "Sends the spark to the right cylinder at the right moment, and "
            "advances the timing as revs rise.",
    .material = MAT_ALUMINIUM, .color = 0x9BA2AA,
    .params = {
        P_I("Cylinders", "cyl",      1,  8,   2,       "Number of outputs."),
        P_F("Advance",   "advance",  0, 50,  12, "deg","Degrees of spark advance at full rpm."),
        P_END
    },
    .mounts = {
        { .name = "Drive", .type = MOUNT_SHAFT, .socket = true,
          .pos = { EC(0), EC(-40), EC(0) }, .dir = { 0, -1, 0 }, .repeat = R_ONCE },
        { .name = "Output %d", .type = MOUNT_ELECTRICAL, .socket = true,
          .pos = { EC(34), EC(30), EC(0) }, .dir = { 1, 0, 0 },
          .repeat = { 0, { EC(0), EC(0), EC(0) }, PHASE_EVEN, -1, { 0, 1, 0 }, false } },
        M_END
    },
    .prims = {
        { .kind = PRIM_CYL, .pos = { EC(0), EC(0), EC(0) },
          .size = { EC(34), EC(80), EC(0) }, .rot = { 0, 0, 0 }, .color = 0x9BA2AA, .repeat = R_ONCE },
        { .kind = PRIM_END }
    },
},

/* ------------------------------------------- cooling and lubrication --- */
{
    .id = "water_pump", .name = "Water pump", .category = CAT_COOLING,
    .desc = "Pushes coolant around the block and through the radiator. Belt "
            "driven, so its flow rises with engine speed.",
    .material = MAT_ALUMINIUM, .color = 0xA4AAB2,
    .params = {
        P_F("Flow",     "flow",   10, 500, 110, "L/min", "Coolant flow at rated speed."),
        P_F("Impeller", "imp",    30, 200,  80, "mm",    "Impeller diameter."),
        P_END
    },
    .mounts = {
        { .name = "Inlet", .type = MOUNT_FLUID_PORT, .socket = true,
          .pos = { EC(0), EC(0), EP(1, -0.5) }, .dir = { 0, 0, -1 }, .repeat = R_ONCE },
        { .name = "Outlet", .type = MOUNT_FLUID_PORT, .socket = false,
          .pos = { EP(1, 0.5), EC(0), EC(0) }, .dir = { 1, 0, 0 }, .repeat = R_ONCE },
        { .name = "Belt", .type = MOUNT_BELT, .socket = true,
          .pos = { EC(0), EP(1, 0.5), EC(0) }, .dir = { 0, 1, 0 }, .repeat = R_ONCE },
        M_END
    },
    .prims = {
        { .kind = PRIM_CYL, .pos = { EC(0), EC(0), EC(0) },
          .size = { EP(1, 0.55), EP(1, 0.5), EC(0) }, .rot = { 90, 0, 0 }, .color = 0xA4AAB2, .repeat = R_ONCE },
        { .kind = PRIM_END }
    },
},
{
    .id = "radiator", .name = "Radiator", .category = CAT_COOLING,
    .desc = "Dumps engine heat into the air. Its size sets how much power the "
            "engine can make before it cooks itself.",
    .material = MAT_ALUMINIUM, .color = 0x8C939B,
    .params = {
        P_F("Width",     "width",  100,1100, 420, "mm", "Core width."),
        P_F("Height",    "height", 100, 900, 340, "mm", "Core height."),
        P_F("Thickness", "thick",   15, 150,  45, "mm", "Core depth."),
        P_I("Rows",      "rows",     1,   6,   2,       "Tube rows. More rows, more heat, more restriction."),
        P_END
    },
    .mounts = {
        { .name = "Inlet", .type = MOUNT_FLUID_PORT, .socket = true,
          .pos = { EP(0, 0.42), EP(1, 0.42), EC(0) }, .dir = { 1, 0, 0 }, .repeat = R_ONCE },
        { .name = "Outlet", .type = MOUNT_FLUID_PORT, .socket = true,
          .pos = { EP(0, -0.42), EP(1, -0.42), EC(0) }, .dir = { -1, 0, 0 }, .repeat = R_ONCE },
        M_END
    },
    .prims = {
        { .kind = PRIM_BOX, .pos = { EC(0), EC(0), EC(0) },
          .size = { EP(0, 1), EP(1, 1), EP(2, 1) }, .rot = { 0, 0, 0 }, .color = 0x8C939B, .repeat = R_ONCE },
        { .kind = PRIM_END }
    },
},
{
    .id = "coolant_hose", .name = "Coolant hose", .category = CAT_COOLING,
    .desc = "Flexible pipe between engine and radiator.",
    .material = MAT_RUBBER, .color = 0x2C3036,
    .params = {
        P_F("Diameter", "dia",     10, 100,  32, "mm", "Inside diameter."),
        P_F("Length",   "length",  60,1500, 350, "mm", "Hose length."),
        P_END
    },
    .mounts = {
        { .name = "End A", .type = MOUNT_FLUID_PORT, .socket = false,
          .pos = { EC(0), EC(0), EC(0) }, .dir = { 0, 0, -1 }, .repeat = R_ONCE },
        { .name = "End B", .type = MOUNT_FLUID_PORT, .socket = false,
          .pos = { EC(0), EC(0), EP(1, 1) }, .dir = { 0, 0, 1 }, .repeat = R_ONCE },
        M_END
    },
    .prims = {
        { .kind = PRIM_TUBE, .pos = { EC(0), EC(0), EP(1, 0.5) },
          .size = { EKP(4, 0, 0.5), EP(1, 1), EP(0, 0.5) }, .rot = { 90, 0, 0 }, .color = 0x2C3036, .repeat = R_ONCE },
        { .kind = PRIM_END }
    },
},
{
    .id = "thermostat", .name = "Thermostat", .category = CAT_COOLING,
    .desc = "Blocks coolant flow until the engine is warm, then opens. A cold "
            "engine wears fast and burns fuel badly.",
    .material = MAT_COPPER, .color = 0xB87333,
    .params = {
        P_F("Opening temperature", "open", 60, 120, 88, "C",  "Where it starts to open."),
        P_F("Diameter",            "dia",  20,  90, 45, "mm", "Valve diameter."),
        P_END
    },
    .mounts = {
        { .name = "Engine side", .type = MOUNT_FLUID_PORT, .socket = false,
          .pos = { EC(0), EC(0), EC(0) }, .dir = { 0, 0, -1 }, .repeat = R_ONCE },
        { .name = "Radiator side", .type = MOUNT_FLUID_PORT, .socket = true,
          .pos = { EC(0), EC(0), EC(34) }, .dir = { 0, 0, 1 }, .repeat = R_ONCE },
        M_END
    },
    .prims = {
        { .kind = PRIM_CYL, .pos = { EC(0), EC(0), EC(17) },
          .size = { EP(1, 0.5), EC(34), EC(0) }, .rot = { 90, 0, 0 }, .color = 0xB87333, .repeat = R_ONCE },
        { .kind = PRIM_END }
    },
},
{
    .id = "oil_pan", .name = "Oil pan", .category = CAT_COOLING,
    .desc = "Reservoir under the crankcase. Deep enough that the pickup stays "
            "submerged, shallow enough that the crank does not whip the oil.",
    .material = MAT_ALUMINIUM, .color = 0x9AA1A9,
    .params = {
        P_F("Capacity", "cap",     0.5,  16,   4, "L",  "Oil volume."),
        P_F("Length",   "length",  120, 900, 350, "mm", "Along the crankshaft."),
        P_F("Width",    "width",    80, 500, 200, "mm", "Across the engine."),
        P_F("Depth",    "depth",    30, 300, 110, "mm", "Sump depth."),
        P_END
    },
    .mounts = {
        { .name = "Block rail", .type = MOUNT_PAN_RAIL, .socket = false,
          .pos = { EC(0), EC(0), EC(0) }, .dir = { 0, 1, 0 }, .repeat = R_ONCE },
        { .name = "Pickup", .type = MOUNT_FLUID_PORT, .socket = true,
          .pos = { EC(0), EP(3, -0.8), EC(0) }, .dir = { 0, -1, 0 }, .repeat = R_ONCE },
        M_END
    },
    .prims = {
        { .kind = PRIM_BOX, .pos = { EC(0), EP(3, -0.5), EC(0) },
          .size = { EP(1, 1), EP(3, 1), EP(2, 1) }, .rot = { 0, 0, 0 }, .color = 0x9AA1A9, .repeat = R_ONCE },
        { .kind = PRIM_END }
    },
},
{
    .id = "oil_pump", .name = "Oil pump", .category = CAT_COOLING,
    .desc = "Keeps a film of oil between every bearing and its journal. Lose "
            "this and the engine is scrap in seconds.",
    .material = MAT_ALUMINIUM, .color = 0xA0A7AF,
    .params = {
        P_F("Flow",     "flow",   2, 120,  30, "L/min", "Delivery at rated speed."),
        P_F("Pressure", "press",0.5,  12,   4, "bar",   "Regulated pressure."),
        P_END
    },
    .mounts = {
        { .name = "Pickup", .type = MOUNT_FLUID_PORT, .socket = false,
          .pos = { EC(0), EC(-25), EC(0) }, .dir = { 0, -1, 0 }, .repeat = R_ONCE },
        { .name = "Outlet", .type = MOUNT_FLUID_PORT, .socket = true,
          .pos = { EC(30), EC(0), EC(0) }, .dir = { 1, 0, 0 }, .repeat = R_ONCE },
        { .name = "Drive", .type = MOUNT_SHAFT, .socket = true,
          .pos = { EC(0), EC(25), EC(0) }, .dir = { 0, 1, 0 }, .repeat = R_ONCE },
        M_END
    },
    .prims = {
        { .kind = PRIM_BOX, .pos = { EC(0), EC(0), EC(0) },
          .size = { EC(60), EC(50), EC(48) }, .rot = { 0, 0, 0 }, .color = 0xA0A7AF, .repeat = R_ONCE },
        { .kind = PRIM_END }
    },
},
{
    .id = "oil_filter", .name = "Oil filter", .category = CAT_COOLING,
    .desc = "Catches the metal and carbon the oil picks up on its way round.",
    .material = MAT_STEEL, .color = 0x7B8189,
    .params = {
        P_F("Diameter", "dia",    40, 160,  76, "mm", "Canister diameter."),
        P_F("Length",   "length", 40, 260, 110, "mm", "Canister length."),
        P_END
    },
    .mounts = {
        { .name = "Block", .type = MOUNT_FLUID_PORT, .socket = false,
          .pos = { EC(0), EC(0), EC(0) }, .dir = { 0, -1, 0 }, .repeat = R_ONCE },
        M_END
    },
    .prims = {
        { .kind = PRIM_CYL, .pos = { EC(0), EP(1, 0.5), EC(0) },
          .size = { EP(0, 0.5), EP(1, 1), EC(0) }, .rot = { 0, 0, 0 }, .color = 0x7B8189, .repeat = R_ONCE },
        { .kind = PRIM_END }
    },
},
{
    .id = "oil_line", .name = "Oil line", .category = CAT_COOLING,
    .desc = "Feed or return line for an oil cooler or a remote filter.",
    .material = MAT_RUBBER, .color = 0x30343A,
    .params = {
        P_F("Diameter", "dia",     4,  30,  10, "mm", "Inside diameter."),
        P_F("Length",   "length", 60,1800, 400, "mm", "Line length."),
        P_END
    },
    .mounts = {
        { .name = "End A", .type = MOUNT_FLUID_PORT, .socket = false,
          .pos = { EC(0), EC(0), EC(0) }, .dir = { 0, 0, -1 }, .repeat = R_ONCE },
        { .name = "End B", .type = MOUNT_FLUID_PORT, .socket = false,
          .pos = { EC(0), EC(0), EP(1, 1) }, .dir = { 0, 0, 1 }, .repeat = R_ONCE },
        M_END
    },
    .prims = {
        { .kind = PRIM_TUBE, .pos = { EC(0), EC(0), EP(1, 0.5) },
          .size = { EKP(3, 0, 0.5), EP(1, 1), EP(0, 0.5) }, .rot = { 90, 0, 0 }, .color = 0x30343A, .repeat = R_ONCE },
        { .kind = PRIM_END }
    },
},

/* -------------------------------------------------------------- output --- */
{
    .id = "output_shaft", .name = "Output shaft", .category = CAT_OUTPUT,
    .desc = "Takes the torque out of the engine and into whatever it is driving.",
    .material = MAT_STEEL, .color = 0x99A0A8,
    .params = {
        P_F("Diameter", "dia",    10, 100,  32, "mm", "Shaft diameter."),
        P_F("Length",   "length", 40, 700, 160, "mm", "Shaft length."),
        P_END
    },
    .mounts = {
        { .name = "Input", .type = MOUNT_SHAFT, .socket = true,
          .pos = { EC(0), EC(0), EC(0) }, .dir = { -1, 0, 0 }, .repeat = R_ONCE },
        { .name = "Output", .type = MOUNT_SHAFT, .socket = false,
          .pos = { EP(1, 1), EC(0), EC(0) }, .dir = { 1, 0, 0 }, .repeat = R_ONCE },
        M_END
    },
    .prims = {
        { .kind = PRIM_CYL, .pos = { EP(1, 0.5), EC(0), EC(0) },
          .size = { EP(0, 0.5), EP(1, 1), EC(0) }, .rot = { 0, 0, 90 }, .color = 0x99A0A8, .repeat = R_ONCE },
        { .kind = PRIM_END }
    },
},
{
    .id = "clutch", .name = "Clutch", .category = CAT_OUTPUT,
    .desc = "Friction coupling between the flywheel and the gearbox. Its clamp "
            "load sets the torque it can hold before it slips.",
    .material = MAT_STEEL, .color = 0x878E96,
    .params = {
        P_F("Diameter",  "dia",    90, 400, 200, "mm", "Friction disc diameter."),
        P_I("Plates",    "plates",  1,  10,   1,       "More plates hold more torque in less space."),
        P_F("Clamp load","clamp", 500,20000,4000,"N",  "Pressure plate force."),
        P_END
    },
    .mounts = {
        { .name = "Flywheel", .type = MOUNT_CLUTCH_FACE, .socket = false,
          .pos = { EC(0), EC(0), EC(0) }, .dir = { -1, 0, 0 }, .repeat = R_ONCE },
        { .name = "Gearbox", .type = MOUNT_SHAFT, .socket = true,
          .pos = { EC(45), EC(0), EC(0) }, .dir = { 1, 0, 0 }, .repeat = R_ONCE },
        M_END
    },
    .prims = {
        { .kind = PRIM_CYL, .pos = { EC(20), EC(0), EC(0) },
          .size = { EP(0, 0.5), EC(40), EC(0) }, .rot = { 0, 0, 90 }, .color = 0x878E96, .repeat = R_ONCE },
        { .kind = PRIM_END }
    },
},
{
    .id = "bellhousing", .name = "Bellhousing", .category = CAT_OUTPUT,
    .desc = "Bolts the gearbox to the engine and contains the flywheel, which "
            "matters when a flywheel decides to leave.",
    .material = MAT_ALUMINIUM, .color = 0xA2A9B1,
    .params = {
        P_F("Diameter", "dia",   150, 600, 320, "mm", "Housing diameter."),
        P_F("Depth",    "depth",  40, 300, 140, "mm", "Housing depth."),
        P_END
    },
    .mounts = {
        { .name = "Block face", .type = MOUNT_BELL_FACE, .socket = false,
          .pos = { EC(0), EC(0), EC(0) }, .dir = { -1, 0, 0 }, .repeat = R_ONCE },
        M_END
    },
    .prims = {
        { .kind = PRIM_TUBE, .pos = { EP(1, 0.5), EC(0), EC(0) },
          .size = { EP(0, 0.5), EP(1, 1), EP(0, 0.44) }, .rot = { 0, 0, 90 }, .color = 0xA2A9B1, .repeat = R_ONCE },
        { .kind = PRIM_END }
    },
},
{
    .id = "mount_bracket", .name = "Mounting bracket", .category = CAT_OUTPUT,
    .desc = "Steel bracket between the engine and its rubber mount.",
    .material = MAT_STEEL, .color = 0x848B93,
    .params = {
        P_F("Length",    "length", 40, 400, 120, "mm", "Bracket length."),
        P_F("Width",     "width",  20, 200,  60, "mm", "Bracket width."),
        P_F("Thickness", "thick",   3,  40,  10, "mm", "Plate thickness."),
        P_END
    },
    .mounts = {
        { .name = "Block face", .type = MOUNT_BOLT_FACE, .socket = false,
          .pos = { EC(0), EC(0), EC(0) }, .dir = { 0, 0, -1 }, .repeat = R_ONCE },
        { .name = "Mount face", .type = MOUNT_BOLT_FACE, .socket = true,
          .pos = { EC(0), EP(0, -1), EC(0) }, .dir = { 0, -1, 0 }, .repeat = R_ONCE },
        M_END
    },
    .prims = {
        { .kind = PRIM_BOX, .pos = { EC(0), EP(0, -0.5), EC(0) },
          .size = { EP(1, 1), EP(0, 1), EP(2, 1) }, .rot = { 0, 0, 0 }, .color = 0x848B93, .repeat = R_ONCE },
        { .kind = PRIM_END }
    },
},
{
    .id = "engine_mount", .name = "Engine mount", .category = CAT_OUTPUT,
    .desc = "Rubber isolator between engine and chassis. Soft mounts hide "
            "vibration; stiff ones let you feel every bit of imbalance.",
    .material = MAT_RUBBER, .color = 0x2E3238,
    .params = {
        P_F("Diameter",  "dia",     25, 200,  75, "mm",   "Isolator diameter."),
        P_F("Height",    "height",  20, 180,  60, "mm",   "Isolator height."),
        P_F("Stiffness", "stiff",   10, 600, 120, "N/mm", "Higher is harsher but locates the engine better."),
        P_END
    },
    .mounts = {
        { .name = "Bracket", .type = MOUNT_BOLT_FACE, .socket = false,
          .pos = { EC(0), EP(1, 1), EC(0) }, .dir = { 0, 1, 0 }, .repeat = R_ONCE },
        M_END
    },
    .prims = {
        { .kind = PRIM_CYL, .pos = { EC(0), EP(1, 0.5), EC(0) },
          .size = { EP(0, 0.5), EP(1, 1), EC(0) }, .rot = { 0, 0, 0 }, .color = 0x2E3238, .repeat = R_ONCE },
        { .kind = PRIM_END }
    },
},

};   /* end PART_TABLE */

/* ====================================================================== */

static int g_part_count = 0;
static bool g_inited = false;

void part_defs_init(void)
{
    if (g_inited) return;
    g_inited = true;

    g_part_count = (int)(sizeof(PART_TABLE) / sizeof(PART_TABLE[0]));

    for (int i = 0; i < g_part_count; i++) {
        PartDef *d = &PART_TABLE[i];

        d->param_count = 0;
        while (d->param_count < PART_MAX_PARAMS && d->params[d->param_count].name)
            d->param_count++;

        d->mount_count = 0;
        while (d->mount_count < PART_MAX_MOUNTS && d->mounts[d->mount_count].name)
            d->mount_count++;

        d->prim_count = 0;
        while (d->prim_count < PART_MAX_PRIMS && d->prims[d->prim_count].kind != PRIM_END)
            d->prim_count++;

        if (d->color == 0) d->color = material_info(d->material)->color;
    }
}

int part_def_count(void)
{
    part_defs_init();
    return g_part_count;
}

const PartDef *part_def_at(int index)
{
    part_defs_init();
    if (index < 0 || index >= g_part_count) return NULL;
    return &PART_TABLE[index];
}

int part_def_index(const char *id)
{
    part_defs_init();
    if (!id) return -1;
    for (int i = 0; i < g_part_count; i++)
        if (strcmp(PART_TABLE[i].id, id) == 0) return i;
    return -1;
}

const PartDef *part_def_find(const char *id)
{
    int i = part_def_index(id);
    return (i >= 0) ? &PART_TABLE[i] : NULL;
}
