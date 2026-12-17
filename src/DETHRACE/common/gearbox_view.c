// Draws the gearbox working: shafts, gears, sliding sleeves, brass synchro rings and dog teeth.
// Everything is seen from the side, one pixel row at a time, so teeth wrap around their shafts.

#include "gearbox.h"

#include "brender.h"
#include "constants.h"
#include "displays.h"
#include "globvars.h"
#include "globvrkm.h"
#include "globvrpb.h"
#include "graphics.h"
#include "harness/config.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#define VIEW_MAX_WIDTH 430
#define VIEW_MAX_HEIGHT 160
#define PI_F 3.14159265f

// Layout, in units that are scaled to the panel
#define MAIN_Y 35.0f    // output shaft
#define COUNTER_Y 69.0f // countershaft
#define SHAFT_GAP (COUNTER_Y - MAIN_Y)
#define GROUP_FIRST 66.0f // centre of the first sleeve
#define GROUP_PITCH 80.0f
#define SYNC_RADIUS 13.0f
#define TEETH 10
#define TOOTH_PITCH (2.0f * PI_F / TEETH)
#define TURN_RATE 0.00125f // radians per rpm per second. About 80 times slower than real life, so it can be seen
#define COUNTER_RATIO 1.4f

typedef enum tPaint { STEEL, CORAL, BRASS, HOT, HUB, SHAFT, WHITE, GREEN, YELLOW, RED, PAINT_COUNT } tPaint;
#define SHADES 8

static const tU8 gPaint_rgb[PAINT_COUNT][3] = {
    { 226, 234, 236 }, // turns with the engine
    { 250, 130, 92 },  // turns with the wheels
    { 238, 190, 60 },
    { 255, 120, 40 }, // a ring working hard
    { 160, 74, 52 },
    { 176, 188, 192 },
    { 255, 255, 255 },
    { 70, 230, 80 },
    { 255, 235, 60 },
    { 235, 50, 35 },
};

static br_pixelmap* gView;
static int gView_width;
static int gView_height;
static float gView_scale;
static float gView_left; // unit shown at the panel's left edge
static tU8 gPaints[PAINT_COUNT][SHADES];
static double gShaft_angle;
static double gOutput_angle;
static float gRing_turn;

static float Limit(float v, float lo, float hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

// The race palette differs from track to track, so look the colours up again whenever it changes
static void MixPaints(void) {
    static tU8 known[1024];
    static int mixed;
    const tU8* p;
    int i, s, j, k;

    p = gCurrent_palette->pixels;
    if (mixed && memcmp(known, p, sizeof(known)) == 0) {
        return;
    }
    mixed = 1;
    memcpy(known, p, sizeof(known));
    for (i = 0; i < PAINT_COUNT; i++) {
        for (s = 0; s < SHADES; s++) {
            int best = 1;
            int best_distance = 1 << 30;
            float light = 0.18f + 0.82f * s / (SHADES - 1);

            for (j = 1; j < 256; j++) { // 0 is transparent
                int distance = 0;

                for (k = 0; k < 3; k++) {
                    int d = (int)(gPaint_rgb[i][k] * light) - p[4 * j + 2 - k];
                    distance += d * d;
                }
                if (distance < best_distance) {
                    best_distance = distance;
                    best = j;
                }
            }
            gPaints[i][s] = best;
        }
    }
}

static int ToX(float u) {
    return (int)floorf((u - gView_left) * gView_scale + 0.5f);
}

static int ToY(float u) {
    return (int)floorf(u * gView_scale + 0.5f);
}

static void Row(int y, int x0, int x1, tU8 colour) {
    if (x0 > x1) {
        int t = x0;
        x0 = x1;
        x1 = t;
    }
    x0 = x0 < 0 ? 0 : x0;
    x1 = x1 > gView_width ? gView_width : x1;
    if (y >= 0 && y < gView_height && x1 > x0) {
        memset((tU8*)gView->pixels + y * gView->row_bytes + x0, colour, x1 - x0);
    }
}

static void Fill(int x, int y, int w, int h, tU8 colour) {
    for (; h > 0; h--, y++) {
        Row(y, x, x + w, colour);
    }
}

// Light from above: brightest a third of the way down the near side
static int Shade(float n) {
    float facing = cosf(asinf(Limit(n, -1.0f, 1.0f)) + 0.45f);

    return (int)Limit(1.5f + facing * 6.0f, 0.0f, SHADES - 1);
}

static float Wrap(double a, double pitch) {
    return (float)(a - pitch * floor(a / pitch + 0.5));
}

// A wheel or shaft from x0 to x1. Grooves roll past as it turns; one groove is painted red
static void Cylinder(float x0, float x1, float cy, float r, tPaint paint, double angle, int grooves, int mark) {
    int y, top, bottom;
    int left = ToX(x0);
    int right = ToX(x1);

    top = ToY(cy - r);
    bottom = ToY(cy + r);
    if (right <= left) {
        right = left + 1;
    }
    for (y = top; y < bottom; y++) {
        float n = ((y + 0.5f) / gView_scale - cy) / r;
        int shade = Shade(n);
        tPaint p = paint;

        if (grooves) {
            float a = asinf(Limit(n, -1.0f, 1.0f));

            if (mark && fabsf(Wrap(a - angle, 2.0 * PI_F)) < 0.16f) {
                p = RED;
            } else if (fabsf(Wrap(a - angle, 2.0 * PI_F / grooves)) < 0.42f / grooves * PI_F) {
                shade = shade > 3 ? shade - 3 : 0;
            }
        }
        Row(y, left, right, gPaints[p][shade]);
    }
}

// Pointed teeth around a ring, from base to tip
static void Crown(float base, float tip, double angle, tPaint paint) {
    int y;
    float dir = tip > base ? 1.0f : -1.0f;
    float point = fabsf(tip - base) * 0.55f;

    for (y = ToY(MAIN_Y - SYNC_RADIUS); y < ToY(MAIN_Y + SYNC_RADIUS); y++) {
        float n = ((y + 0.5f) / gView_scale - MAIN_Y) / SYNC_RADIUS;
        float f = fabsf(Wrap(asinf(Limit(n, -1.0f, 1.0f)) - angle, TOOTH_PITCH)) / (TOOTH_PITCH * 0.23f);
        int shade;

        if (f > 1.0f) {
            continue;
        }
        shade = Shade(n);
        if (f > 0.72f && shade > 2) {
            shade -= 2;
        }
        Row(y, ToX(base), ToX(tip - dir * point * f), gPaints[paint][shade]);
    }
}

// Text centred on x, in pixels
static void LabelAt(int gear, int centre, int top, int dot, tPaint paint) {
    // 3x5 characters, one octal digit per row: R, then 1 to 9
    static const int glyphs[] = { 065655, 026227, 071747, 071717, 055711, 074717, 074757, 071111, 075757, 075717 };
    int bits = glyphs[gear < 0 ? 0 : (gear > 9 ? 9 : gear)];
    int x = centre - (3 * dot) / 2;
    int row, col;

    for (row = 0; row < 5; row++) {
        for (col = 0; col < 3; col++) {
            if ((bits >> (3 * (4 - row))) & (4 >> col)) {
                Fill(x + col * dot, top + row * dot, dot, dot, gPaints[paint][SHADES - 1]);
            }
        }
    }
}

static void Label(int gear, float centre, tPaint paint) {
    LabelAt(gear, ToX(centre), 1, (int)Limit(gView_scale * 1.1f, 1.0f, 3.0f), paint);
}

// Output shaft turns per input shaft turn. 4th is 1 to 1, as in the revs: gear n needs 4 / n
static float Ratio(int gear) {
    return 4.0f / (gear < 0 ? -1.0f : (float)gear);
}

static float GroupCentre(int group) {
    return GROUP_FIRST + group * GROUP_PITCH;
}

static int GroupOf(tCar_spec* c, int gear) {
    return gear < 0 ? (c->max_gear + 1) / 2 : (gear - 1) / 2;
}

// side: -1 for the gear left of the sleeve, 1 for the one on the right
static void Gear(int gear, float centre, int side) {
    tGearbox* g = &gGearbox;
    float ratio = fabsf(Ratio(gear)) / COUNTER_RATIO;
    float r_main = SHAFT_GAP * ratio / (ratio + 1.0f);
    float r_counter = SHAFT_GAP - r_main;
    double angle = gShaft_angle / Ratio(gear);
    int busy = g->act == gear;
    float in = centre + side * 28.0f;
    float out = centre + side * 38.0f;

    if (gear < 0) {
        r_counter -= 3.0f; // reverse runs through an idler behind, so these two do not touch
    }
    Cylinder(in < out ? in : out, in < out ? out : in, COUNTER_Y, r_counter, STEEL, -gShaft_angle / COUNTER_RATIO, (int)(r_counter * 0.9f), 1);
    Cylinder(in < out ? in : out, in < out ? out : in, MAIN_Y, r_main - 1.0f, STEEL, angle, (int)(r_main * 0.9f), 1);
    // the cone the ring rubs on
    Cylinder(side > 0 ? centre + 20.0f : in, side > 0 ? in : centre - 20.0f, MAIN_Y, 9.5f, busy && g->phase == eGearbox_matching ? HOT : SHAFT, angle, 0, 0);
    Crown(in, centre + side * 22.0f, angle, STEEL);
    if (harness_game_config.gearbox_synchros) {
        tPaint paint = busy && g->phase == eGearbox_matching ? HOT : BRASS;
        double ring = gOutput_angle + TOOTH_PITCH * (0.5f + (busy ? gRing_turn : 0.0f));

        Cylinder(side > 0 ? centre + 18.0f : centre - 21.0f, side > 0 ? centre + 21.0f : centre - 18.0f, MAIN_Y, SYNC_RADIUS, paint, ring, 0, 0);
        Crown(centre + side * 18.0f, centre + side * 15.0f, ring, paint);
    }
    Label(gear, centre + side * 33.0f, gear == gCar_to_view->gear ? GREEN : (gear == g->want ? YELLOW : WHITE));
}

// How far the sleeve has moved, so that its teeth meet the ring or the dog teeth exactly where the mechanism stops
static float SleeveMove(void) {
    float t = gGearbox.travel;

    if (harness_game_config.gearbox_synchros) {
        return t <= 0.4f ? 3.6f * t / 0.4f : 3.6f + 11.4f * (t - 0.4f) / 0.6f;
    }
    return t <= 0.56f ? 10.4f * t / 0.56f : 10.4f + 4.6f * (t - 0.56f) / 0.44f;
}

static void Sleeve(float centre, int left_gear, int right_gear) {
    tGearbox* g = &gGearbox;
    int side = g->act == 0 ? 0 : (g->act == left_gear ? -1 : (g->act == right_gear ? 1 : 0));
    float x = centre;
    int i;

    if (side) {
        x += side * SleeveMove();
        if (g->phase == eGearbox_grinding) {
            x -= side * (rand() % 100) * 0.02f;
        }
    }
    Cylinder(centre - 8.0f, centre + 8.0f, MAIN_Y, 9.0f, HUB, gOutput_angle, 0, 0);
    Crown(x - 6.0f, x - 12.0f, gOutput_angle, CORAL);
    Crown(x + 6.0f, x + 12.0f, gOutput_angle, CORAL);
    Cylinder(x - 7.0f, x + 7.0f, MAIN_Y, SYNC_RADIUS + 2.0f, CORAL, gOutput_angle, TEETH, 1);
    Cylinder(x - 1.5f, x + 1.5f, MAIN_Y, SYNC_RADIUS + 2.0f, HUB, gOutput_angle, 0, 0);
    // the fork that pushes it
    Fill(ToX(x - 1.0f), ToY(8.0f), ToX(x + 1.0f) - ToX(x - 1.0f), ToY(MAIN_Y - SYNC_RADIUS - 2.0f) - ToY(8.0f),
        gPaints[side && g->act != gCar_to_view->gear ? YELLOW : SHAFT][5]);
    if (side && g->phase == eGearbox_grinding) {
        for (i = 0; i < 26; i++) {
            int length = 1 + rand() % (int)(2.0f + 2.5f * gView_scale);
            int px = ToX(centre + side * 22.0f) + rand() % (int)(8 * gView_scale) - (int)(4 * gView_scale);
            int py = ToY(MAIN_Y) + rand() % (int)(2 * SYNC_RADIUS * gView_scale) - (int)(SYNC_RADIUS * gView_scale);

            Row(py, px, px + length, gPaints[rand() & 1 ? YELLOW : RED][SHADES - 1]);
        }
    }
}

static void Turn(tCar_spec* c) {
    float dt = gFrame_period / 1000.0f;
    float output = GearboxRevsForGear(c, 4);
    tGearbox* g = &gGearbox;

    dt = dt > 0.1f ? 0.1f : dt;
    gShaft_angle += Limit(g->shaft, -8000.0f, 12000.0f) * TURN_RATE * dt;
    gOutput_angle += Limit(output, -8000.0f, 12000.0f) * TURN_RATE * dt;
    // the ring is dragged round until its teeth block the sleeve, and lets go once the speeds match
    {
        float target = 0.0f;

        if (g->phase == eGearbox_matching) {
            target = g->shaft > GearboxRevsForGear(c, g->want) ? 0.3f : -0.3f;
        }
        gRing_turn += (target - gRing_turn) * Limit(dt * 40.0f, 0.0f, 1.0f);
    }
    // the last nudge: pointed teeth turn the gear until teeth sit in gaps
    if (g->act && (g->phase == eGearbox_sliding || c->gear == g->act)) {
        float ratio = Ratio(g->act);
        float error = Wrap(gOutput_angle + TOOTH_PITCH * 0.5f - gShaft_angle / ratio, TOOTH_PITCH);

        gShaft_angle += error * ratio * Limit(dt * 30.0f, 0.0f, 1.0f);
    }
}

// ---------------------------------------------------------------- the H-pattern

static void Disc(float cx, float cy, float r, tPaint paint) {
    int y;

    for (y = (int)floorf(cy - r); y <= (int)ceilf(cy + r); y++) {
        float n = (y + 0.5f - cy) / r;

        if (fabsf(n) < 1.0f) {
            float half = r * sqrtf(1.0f - n * n);

            Row(y, (int)floorf(cx - half + 0.5f), (int)floorf(cx + half + 0.5f), gPaints[paint][Shade(n)]);
        }
    }
}

// Reverse has a slot of its own to the left of 1st, then come 1 and 2, 3 and 4, and so on
static int GateColumn(int gear) {
    return gear < 0 ? 0 : (gear + 1) / 2;
}

static int GateSide(int gear) {
    return gear < 0 || (gear & 1) ? -1 : 1; // odd gears and reverse are at the top
}

// The lever, moving through its gate. The sleeve decides where it is, so it stops where a synchro blocks it
static void DrawGate(tCar_spec* c, float size) {
    static float knob_x = -1.0f;
    static float knob_y;
    tGearbox* g = &gGearbox;
    int slots = (c->max_gear + 1) / 2;
    float pitch = 20.0f * size;
    float first = 11.0f * size;
    float middle = 33.0f * size;
    float reach = 17.0f * size;
    float half = MAX(1.0f, 2.0f * size);
    float dt = Limit(gFrame_period / 1000.0f, 0.0f, 0.1f);
    float target_x;
    float target_y;
    float jitter = 0.0f;
    int cockpit = gProgram_state.cockpit_on && gProgram_state.cockpit_image_index >= 0;
    int gear;
    int i;
    int x;
    int y;

    gView_width = (int)(2 * first + slots * pitch);
    gView_height = (int)(66 * size);
    gView_left = 0.0f;
    gView_scale = size; // Label() works in units
    if (size < 1.0f) {
        x = 71;
        y = cockpit ? 136 : 158;
    } else {
        x = cockpit ? 6 : 142;
        y = cockpit ? 366 : 372;
    }
    for (i = 0; i < gView_height; i++) {
        memset((tU8*)gView->pixels + i * gView->row_bytes, 0, gView_width);
    }

    // the slots
    Fill((int)(first - half), (int)(middle - half), (int)(slots * pitch + 2 * half), (int)(2 * half), gPaints[SHAFT][3]);
    for (gear = -1; gear <= c->max_gear; gear++) {
        float cx;

        if (gear == 0) {
            continue;
        }
        cx = first + GateColumn(gear) * pitch;
        Fill((int)(cx - half), (int)(GateSide(gear) < 0 ? middle - reach : middle), (int)(2 * half), (int)reach, gPaints[SHAFT][3]);
        LabelAt(gear, (int)cx, (int)(GateSide(gear) < 0 ? 2 * size : middle + reach + 6 * size), size < 1.0f ? 1 : 2,
            gear == c->gear ? GREEN : (gear == g->want ? YELLOW : WHITE));
    }

    // the knob rests in the middle of the neutral channel and only crosses between slots there
    target_x = first + (slots + 1) / 2 * pitch;
    target_y = 0.0f;
    if (g->act) {
        target_x = first + GateColumn(g->act) * pitch;
        target_y = GateSide(g->act) * g->travel * reach;
    }
    if (knob_x < 0.0f || knob_x > gView_width) {
        knob_x = target_x;
        knob_y = target_y;
    }
    if (fabsf(knob_x - target_x) > 2.0f * size) {
        target_y = 0.0f;
        if (fabsf(knob_y) > 3.0f * size) {
            target_x = knob_x;
        }
    }
    knob_x += (target_x - knob_x) * Limit(dt * 45.0f, 0.0f, 1.0f);
    knob_y += (target_y - knob_y) * Limit(dt * 45.0f, 0.0f, 1.0f);
    if (g->phase == eGearbox_grinding) {
        jitter = (rand() % 5 - 2) * size;
    }
    Disc(knob_x + jitter, middle + knob_y + jitter, 7.0f * size, g->phase == eGearbox_grinding ? RED : (g->phase == eGearbox_matching ? BRASS : STEEL));

    DimRectangle(gBack_screen, x - 2, y - 2, x + gView_width + 2, y + gView_height + 2, 1);
    DimRectangle(gBack_screen, x - 2, y - 2, x + gView_width + 2, y + gView_height + 2, 1);
    DRPixelmapRectangleMaskedCopy(gBack_screen, x, y, gView, 0, 0, gView_width, gView_height);
}

// The big view only comes out for a shift, then goes away again. Returns how far out it is, 0 to 1
static float ViewSlide(int mode) {
    static float out;
    static float stay;
    static int last_mode = -1;
    float dt = Limit(gFrame_period / 1000.0f, 0.0f, 0.1f);

    if (harness_game_config.gearbox_animation_stay < 0.0f || mode >= 3) {
        last_mode = mode;
        out = 1.0f; // so that it slides away when this is switched off
        return 1.0f;
    }
    if (gGearbox.phase != eGearbox_in || (last_mode >= 0 && mode != last_mode)) {
        stay = harness_game_config.gearbox_animation_stay;
        // a shift is over in a third of a second, so come out fast
        out = Limit(out + dt / 0.06f, 0.0f, 1.0f);
    } else if (stay > 0.0f) {
        stay -= dt;
        out = Limit(out + dt / 0.06f, 0.0f, 1.0f);
    } else {
        out = Limit(out - dt / 0.25f, 0.0f, 1.0f);
    }
    last_mode = mode;
    return out;
}

void GearboxDrawView(tCar_spec* c) {
    static float pan = GROUP_FIRST;
    static int last_group;
    tGearbox* g = &gGearbox;
    int mode = harness_game_config.gearbox_animation;
    int groups;
    int group;
    int i;
    int x;
    int y;
    int hidden = 0; // columns still off the left edge of the screen
    float end;
    float size;
    float slide;

    if (!GearboxActive(c) || c != gCar_to_view || gCurrent_palette == NULL) {
        return;
    }
    Turn(c);
    if (gAction_replay_mode || gMap_mode || gRace_finished || c->knackered) {
        return;
    }
    if (gView == NULL) {
        gView = BrPixelmapAllocate(BR_PMT_INDEX_8, VIEW_MAX_WIDTH, VIEW_MAX_HEIGHT, NULL, 0);
    }
    MixPaints();
    size = gBack_screen->width >= 640 ? 1.0f : 0.5f;
    if (harness_game_config.gearbox_gate) {
        DrawGate(c, size);
    }
    slide = ViewSlide(mode);
    if (mode >= 3) {
        mode -= 2; // the same views, always on
    }
    if (mode == 0 || slide <= 0.0f) {
        return;
    }
    groups = (c->max_gear + 1) / 2;
    if (g->want || g->act) {
        last_group = GroupOf(c, g->want ? g->want : g->act);
    }
    end = GroupCentre(groups) + 44.0f; // reverse has a group of its own
    if (mode == 1) {
        // close-up of the synchro in use
        gView_scale = 2.0f * size;
        gView_width = (int)(84 * gView_scale);
        gView_height = (int)(76 * gView_scale);
        pan = slide < 1.0f && gGearbox.phase != eGearbox_in ? GroupCentre(last_group) : pan + (GroupCentre(last_group) - pan) * Limit(gFrame_period * 0.03f, 0.0f, 1.0f);
        gView_left = pan - 42.0f;
        x = (int)(6 * size);
        y = size < 1.0f ? 52 : 206; // between the prat-cam and the rev counter
    } else {
        // the whole gearbox
        gView_width = (int)(424 * size);
        gView_scale = gView_width / end;
        gView_height = (int)(94 * gView_scale);
        gView_left = 0.0f;
        x = (int)(130 * size);
        y = (int)(46 * size);
        if (gProgram_state.cockpit_on && gProgram_state.cockpit_image_index >= 0) {
            y = (int)(92 * size); // below the rev bar
        }
    }
    for (i = 0; i < gView_height; i++) {
        memset((tU8*)gView->pixels + i * gView->row_bytes, 0, gView_width);
    }

    // shafts, clutch and the first pair of gears
    Cylinder(0.0f, 22.0f, MAIN_Y, 4.0f, SHAFT, gShaft_angle, 5, 0);
    Cylinder(18.0f, end - 4.0f, MAIN_Y, 4.0f, HUB, gOutput_angle, 5, 0);
    Cylinder(10.0f, GroupCentre(groups) + 40.0f, COUNTER_Y, 4.0f, SHAFT, -gShaft_angle / COUNTER_RATIO, 5, 0);
    Cylinder(0.0f, 3.0f, MAIN_Y, 17.0f, STEEL, gShaft_angle, 0, 0);
    Cylinder(3.5f + 3.0f * g->clutch, 6.0f + 3.0f * g->clutch, MAIN_Y, 15.0f, BRASS, gShaft_angle, 0, 0);
    Cylinder(12.0f, 22.0f, MAIN_Y, SHAFT_GAP / (1.0f + COUNTER_RATIO), STEEL, gShaft_angle, 12, 1);
    Cylinder(12.0f, 22.0f, COUNTER_Y, SHAFT_GAP * COUNTER_RATIO / (1.0f + COUNTER_RATIO), STEEL, -gShaft_angle / COUNTER_RATIO, 17, 1);

    for (group = 0; group <= groups; group++) {
        float centre = GroupCentre(group);
        int left_gear = group * 2 + 1;
        int right_gear = group * 2 + 2;

        if (ToX(centre + 40.0f) < 0 || ToX(centre - 40.0f) > gView_width) {
            continue;
        }
        if (group == groups) {
            left_gear = 99;
            right_gear = -1;
        } else {
            Gear(left_gear, centre, -1);
        }
        if (right_gear <= c->max_gear) {
            Gear(right_gear, centre, 1);
        }
        Sleeve(centre, left_gear, right_gear);
    }

    if (mode == 1) {
        x -= (int)((1.0f - slide) * (gView_width + x + 3));
        hidden = x < 0 ? -x : 0;
        if (hidden >= gView_width) {
            return;
        }
    }
    // twice, so the road does not show through too much
    DimRectangle(gBack_screen, MAX(0, x - 3), y - 3, x + gView_width + 3, y + gView_height + 3, 1);
    DimRectangle(gBack_screen, MAX(0, x - 3), y - 3, x + gView_width + 3, y + gView_height + 3, 1);
    DRPixelmapRectangleMaskedCopy(gBack_screen, x + hidden, y, gView, hidden, 0, gView_width - hidden, gView_height);
}
