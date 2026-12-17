// Drives a car on an endless flat floor with the game's own physics. Needs no game data.
#include "brender.h"
#include "car.h"
#include "constants.h"
#include "gearbox.h"
#include "globvars.h"
#include "globvrkm.h"
#include "graphics.h"
#include "harness/config.h"
#include "harness/hooks.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

extern void SetCarSuspGiveAndHeight(tCar_spec* pCar, br_scalar pFront_give_factor, br_scalar pRear_give_factor, br_scalar pDamping_factor, br_scalar pExtra_front_height, br_scalar pExtra_rear_height);
extern float gGravity_multiplier;
extern int gAction_replay_mode;

static br_actor actor;
static tCar_spec* c;
static unsigned char keys[256];
static tHarness_gamepad pad;
static int pad_on;
static char last_message[128];
static int failures;
static int rumbles;
static int scrapes;
static float dt = 0.04f;

int __wrap_PDKeyDown(int k) { return k >= 0 && keys[k]; }
int __wrap_NewTextHeadupSlot(int a, int b, int life, int f, char* s) { snprintf(last_message, sizeof(last_message), "%s", s); return 0; }
tS3_sound_tag __wrap_DRS3StartSound2(tS3_outlet_ptr o, tS3_sound_id s, tS3_repeats r, tS3_volume l, tS3_volume rv, tS3_pitch p, tS3_speed sp) { scrapes++; return 1; }
int __wrap_DRS3SoundStillPlaying(tS3_sound_tag t) { return 0; }
tU32 __wrap_PDGetTotalTime(void) { return 0; }
static int GetPad(tHarness_gamepad* p) { *p = pad; return pad_on; }
static void Rumble(float a, float b, br_uint_32 ms) { rumbles++; }

static float Mph(void) { return -c->velocity_car_space.v[2] * 2.237f; }
static void Check(int ok, const char* what) {
    printf("  %s %s\n", ok ? "ok  " : "FAIL", what);
    failures += !ok;
}

static void Step(void) {
    tCar_controls k;
    tJoystick j = { -1, -1, -1, -1 };

    memset(&k, 0, sizeof(k));
    if (!harness_game_config.gearbox_enabled) {
        k.acc = keys[KEY_E];
        k.dec = keys[KEY_W];
    }
    if (keys[KEY_SPACE]) k.brake = 1;
    GearboxPollControls(c, &k, &j, (tU32)(dt * 1000));
    k.backwards = c->keys.backwards;
    c->keys = k;
    c->joystick = j;
    ControlCar4(c, dt);
    if (GearboxActive(c)) {
        GearboxCalcEngineForce(c, dt);
        CalcForce(c, dt);
        GearboxDoRevs(c, dt);
    } else {
        CalcEngineForce(c, dt);
        CalcForce(c, dt);
        DoRevs(c, dt);
    }
    RotateCar((tCollision_info*)c, dt);
    TranslateCar((tCollision_info*)c, dt);
    BrMatrix34TApplyV(&c->velocity_car_space, &c->v, &actor.t.t.mat);
    c->speed = BrVector3Length(&c->v);
    if (!isfinite(c->revs) || !isfinite(c->speed)) {
        printf("  FAIL not a number\n");
        exit(1);
    }
}
static void Run(float s) { for (int i = 0; i < (int)(s / dt + 0.5f); i++) Step(); }
static void Tap(int k) { keys[k] = 1; Step(); keys[k] = 0; }

static void NewCar(int gears) {
    static const float w[4][3] = { { -0.13f, 0, 0.22f }, { 0.13f, 0, 0.22f }, { -0.13f, 0, -0.22f }, { 0.13f, 0, -0.22f } };
    float tb = 81.f, tf = 80.f;

    c = &gProgram_state.current_car;
    memset(c, 0, sizeof(*c));
    memset(keys, 0, sizeof(keys));
    memset(&pad, 0, sizeof(pad));
    BrMatrix34Identity(&actor.t.t.mat);
    actor.t.type = BR_TRANSFORM_MATRIX34;
    c->car_master_actor = &actor;
    c->driver = eDriver_local_human;
    c->red_line = 8000;
    c->M = 1.1f;
    c->damping = 4.f;
    c->susp_give[0] = c->susp_give[1] = 0.18f;
    for (int i = 0; i < 4; i++) {
        for (int k = 0; k < 3; k++) c->wpos[i].v[k] = w[i][k] * WORLD_SCALE;
        c->water_d = 10000.f;
    }
    c->ride_height = 0.1f;
    BrVector3Set(&c->cmpos, 0, 0.05f * WORLD_SCALE, 0);
    BrVector3Set(&c->I, c->M * 1.5f, c->M * 1.8f, c->M * 0.6f);
    c->maxcurve = 1.f / 5.f;
    c->rolling_r_front = c->rolling_r_back = 0.01f;
    c->max_gear = gears;
    c->freduction = 0.9f; // grip left once the tyres slide
    c->friction_elipticity = 1.f;
    c->down_force_speed = 2000.f;
    c->initial_brake = c->brake_increase = c->M * 6.f;
    c->speed_revs_ratio = 160.f * 4.f / 9.f / gears / 6000.f;
    c->force_torque_ratio = gears * c->M * 4.f;
    c->mu[1] = tanf(tf * 3.14f / 180) / 4;
    c->mu[0] = c->mu[2] = tanf(tb * 3.14f / 180) / 4;
    for (int i = 0; i < 3; i++) c->mu[i] *= sqrtf(0.5f * c->M * 5.f);
    c->grip_multiplier = c->engine_power_multiplier = c->damage_multiplier = 1.f;
    c->traction_control = 1;
    SetCarSuspGiveAndHeight(c, 1, 1, 1, 0, 0);
    for (int i = 0; i < 4; i++) c->oldd[i] = c->ride_height;
    actor.t.t.mat.m[3][1] = 0.12f;
    gCar_to_view = c;
    gCountdown = 0;
    gWait_for_it = 0;
    harness_game_config.gearbox_synchros = 1;
    GearboxReset(c);
    if (!harness_game_config.gearbox_enabled) c->revs = 0;
    Run(1.f);
    last_message[0] = 0;
    rumbles = scrapes = 0;
}

static int WaitGear(int g, float limit) { // steps taken, or -1
    for (int i = 0; i < (int)(limit / dt); i++) {
        Step();
        if (c->gear == g && gGearbox.phase == eGearbox_in) return i + 1;
    }
    return -1;
}
static void Cruise(int g, float mph) {
    Tap(KEY_1 + g - 1);
    WaitGear(g, 4);
    BrVector3Set(&c->v, 0, 0, -mph / 2.237f);
    BrVector3Set(&c->omega, 0, 0, 0);
    BrMatrix34TApplyV(&c->velocity_car_space, &c->v, &actor.t.t.mat);
    gGearbox.wheels = mph / 2.237f;
    c->revs = GearboxRevsForGear(c, g);
    gGearbox.shaft = c->revs;
    gGearbox.locked = 1;
    Run(.1f);
}

static void Race(const char* name, int manual) {
    float t60 = 0, t = 0;
    harness_game_config.gearbox_enabled = manual;
    NewCar(6);
    if (manual) { Tap(KEY_1); WaitGear(1, 2); }
    keys[KEY_E] = 1;
    for (; t < 40; t += dt) {
        Step();
        if (manual && c->gear > 0 && c->gear < 6 && c->target_revs > 6200 && gGearbox.phase == eGearbox_in) Tap(KEY_1 + c->gear), t += dt;
        if (!t60 && Mph() > 60) t60 = t;
    }
    printf("  %-9s 0-60 mph %.1f s, after 40 s %.0f mph in gear %d at %.0f rpm\n", name, t60, Mph(), c->gear, c->revs);
    harness_game_config.gearbox_enabled = 1;
}

static void Dump(const char* file) { // PPM of the gauge
    FILE* f = fopen(file, "wb");
    static const unsigned char pal[6][3] = { { 0, 0, 0 }, { 255, 255, 255 }, { 230, 40, 30 }, { 60, 220, 60 }, { 60, 60, 255 }, { 250, 230, 40 } };
    fprintf(f, "P6 %d %d 255\n", gBack_screen->width, gBack_screen->height);
    for (int i = 0; i < gBack_screen->width * gBack_screen->height; i++) {
        unsigned char p = ((unsigned char*)gBack_screen->pixels)[i];
        static const unsigned char bg[3] = { 90, 100, 90 };
        fwrite(p == 99 ? bg : pal[p % 6], 1, 3, f);
    }
    fclose(f);
}

int main(int argc, char** argv) {
    int n;
    float before;

    if (argc > 1) dt = atof(argv[1]) / 1000.f;
    printf("Physics step %.0f ms\n", dt * 1000);
    BrBegin();
    gHarness_platform.GetGamepad = GetPad;
    gHarness_platform.RumbleGamepad = Rumble;
    gProgram_state.racing = 1;
    gGame_to_load = -1;
    gGravity_multiplier = 1.f;
    for (int i = 0; i < 11; i++) {
        gCurrent_race.material_modifiers[i].car_wall_friction = 1;
        gCurrent_race.material_modifiers[i].tyre_road_friction = 1;
        gCurrent_race.material_modifiers[i].down_force = 1;
        gCurrent_race.material_modifiers[i].tyre_noise_index = -1;
    }
    harness_game_config.gearbox_enabled = 1;
    harness_game_config.gearbox_auto_clutch = 1;
    harness_game_config.gearbox_gauge = 1;
    harness_game_config.gearbox_rumble = 1;
    harness_game_config.gearbox_damage = 5;
    harness_game_config.gearbox_rev_float = 1000;

    printf("Against the original automatic\n");
    Race("original", 0);
    Race("manual", 1);

    printf("Every shift, with synchros\n");
    NewCar(6);
    for (int g = 1; g < 6; g++) {
        char s[96];
        float mph = g * 6000 * c->speed_revs_ratio * 2.237f;
        Cruise(g, mph);
        Tap(KEY_1 + g);
        n = WaitGear(g + 1, 3);
        snprintf(s, sizeof(s), "%d to %d at %.0f mph: gap %.0f rpm, %.2f s", g, g + 1, mph, gGearbox.gap, n * dt);
        Check(n > 0 && n * dt < 0.6f, s);
        Run(.5f);
        Tap(KEY_1 + g - 1);
        n = WaitGear(g, 3);
        snprintf(s, sizeof(s), "%d to %d: %.2f s", g + 1, g, n * dt);
        Check(n > 0 && n * dt < 0.7f, s);
    }

    printf("No synchros\n");
    NewCar(6);
    Cruise(3, 60);
    harness_game_config.gearbox_synchros = 0;
    Tap(KEY_2);
    Run(1.5f);
    Check(c->gear == 0 && scrapes > 0 && rumbles > 0, last_message);
    Check(c->damage_units[eDamage_transmission].damage_level == 5, "gearbox took a little damage");
    keys[KEY_E] = 1; // rev match in neutral
    for (n = 0; n < 500 && c->revs < GearboxRevsForGear(c, 2) + 150; n++) Step();
    keys[KEY_E] = 0;
    Tap(KEY_2);
    n = WaitGear(2, 1);
    Check(n > 0, "goes in after a rev match");

    printf("Clutch\n");
    NewCar(6);
    Cruise(3, 60);
    keys[KEY_Q] = 1; Run(.2f); keys[KEY_Q] = 0; Run(.3f);
    Tap(KEY_2); Run(1.5f);
    Check(c->gear == 0, last_message);
    keys[KEY_Q] = 1; Run(.2f); Tap(KEY_2); n = WaitGear(2, 1); keys[KEY_Q] = 0; Run(.5f);
    Check(n > 0 && c->gear == 2 && gGearbox.locked, "with the clutch held it goes in, and the clutch grips");
    keys[KEY_Q] = 1; Run(.2f); keys[KEY_E] = 1; before = Mph(); Run(1.5f);
    Check(Mph() < before + .5f && c->revs > 6500, "clutch in: revs without pulling");
    keys[KEY_Q] = keys[KEY_E] = 0;
    Tap(KEY_Y);

    printf("Standing still\n");
    NewCar(6);
    Tap(KEY_1); WaitGear(1, 2); Run(2);
    Check(fabsf(Mph()) < 1 && c->revs > 700 && c->revs < 900, "idles in 1st without creeping or stalling");
    gCountdown = 3; keys[KEY_E] = 1; Run(2);
    Check(fabsf(Mph()) < 1, "cannot jump the start");
    gCountdown = 0; Run(2);
    printf("  launch: %.0f mph after 2 s\n", Mph());
    Check(Mph() > 15, "pulls away");
    keys[KEY_E] = 0; keys[KEY_W] = 1; Run(6); keys[KEY_W] = 0; Run(1);
    Check(fabsf(Mph()) < 1 && c->gear == 1 && c->revs > 700, "brakes to a stop in gear without stalling");
    Tap(KEY_R); WaitGear(-1, 2); keys[KEY_E] = 1; Run(2); keys[KEY_E] = 0;
    printf("  reverse: %.0f mph\n", Mph());
    Check(Mph() < -5, "reverses on the gas");
    keys[KEY_W] = 1; Run(4); keys[KEY_W] = 0;
    Check(fabsf(Mph()) < 1, "brake stops it in reverse");
    Cruise(3, 50); keys[KEY_SPACE] = 1; Run(1); keys[KEY_SPACE] = 0;
    Check(c->gear == 3 && Mph() < 45, "handbrake slows it and leaves it in gear");

    printf("Driven wheels\n");
#define WHEELS (gGearbox.wheels * 2.237f)
#define TRACE(what) if (getenv("TRACE")) printf("    %-9s %5.2f s road %6.1f wheels %6.1f mph, revs %5.0f shaft %5.0f gear %d locked %d slip %d air %d\n", what, i * dt, Mph(), WHEELS, c->revs, gGearbox.shaft, c->gear, gGearbox.locked, c->wheel_slip, !c->number_of_wheels_on_ground)
    {
        float top = 0, worst = 0, jump = 0, last;
        int i, steps = (int)(2 / dt);

        NewCar(6);
        Cruise(3, 60);
        keys[KEY_E] = 1;
        for (i = 0; i < steps; i++) { Step(); worst = fmaxf(worst, fabsf(WHEELS - Mph())); TRACE("cruise"); }
        Check(worst < 1, "turn with the road while the tyres grip");

        NewCar(6);
        keys[KEY_Q] = 1; Run(.2f); Tap(KEY_1); WaitGear(1, 2); keys[KEY_E] = 1; Run(1.5f);
        keys[KEY_Q] = 0;
        for (i = 0; i < steps; i++) { last = WHEELS; Step(); top = fmaxf(top, WHEELS - Mph()); jump = fmaxf(jump, fabsf(WHEELS - last)); TRACE("burnout"); }
        Check(top > 10, "spin when the clutch is dropped at full revs");
        Check(fabsf(WHEELS - Mph()) < 2, "and hook up again");
        keys[KEY_E] = 0; Tap(KEY_Y);

        NewCar(6);
        Cruise(2, 40);
        actor.t.t.mat.m[3][1] += 40; keys[KEY_E] = 1; before = Mph();
        for (i = 0; i < steps / 2; i++) { Step(); TRACE("jump"); }
        Check(!c->number_of_wheels_on_ground && WHEELS > before + 8, "speed up on the gas in the air");
        Check(fabsf(gGearbox.shaft - c->revs) < 5 && c->revs < 7300, "with the engine and gearbox, up to the rev limiter");
        keys[KEY_E] = 0; keys[KEY_W] = 1;
        for (i = 0; i < steps / 4; i++) { Step(); TRACE("jump+brk"); }
        Check(!c->number_of_wheels_on_ground && fabsf(WHEELS) < 1 && c->revs > 600, "stop on the brakes in the air, without stalling");
        keys[KEY_W] = 0;

        NewCar(6);
        Cruise(3, 60);
        keys[KEY_SPACE] = 1;
        for (i = 0; i < steps / 4; i++) { Step(); TRACE("handbrake"); }
        Check(Mph() > 20 && fabsf(WHEELS) < 1 && fabsf(gGearbox.shaft) < 50, "the handbrake stops them and the output shaft");
        keys[KEY_SPACE] = 0;
        for (i = 0; i < steps / 4; i++) { Step(); TRACE("released"); }
        Check(fabsf(WHEELS - Mph()) < 2, "and they catch up when it is let go");

        NewCar(6);
        Cruise(4, 70);
        keys[KEY_Q] = 1; Run(.2f); Tap(KEY_2); WaitGear(2, 2); c->revs = 2500; keys[KEY_Q] = 0;
        for (i = 0; i < steps / 2; i++) { Step(); TRACE("downshift"); }
        Check(fabsf(WHEELS - Mph()) < 3, "survive a downshift without a blip");
        Tap(KEY_Y);
    }

    printf("Controller\n");
    NewCar(4);
    pad_on = 1; Run(.2f);
    pad.right_x = -.6f; pad.right_y = -.6f; Run(.6f); pad.right_x = pad.right_y = 0; Run(.2f);
    Check(c->gear == 1, "stick up-left is 1st, and it stays in");
    pad.right_trigger = 1; Run(3); Check(Mph() > 20, "right trigger is gas");
    pad.right_x = -.5f; pad.right_y = .5f; Run(.06f); pad.right_x = pad.right_y = 0; Run(.6f);
    Check(c->gear == 2, "a quick flick down-left gets 2nd");
    pad.right_trigger = 0; pad.left_trigger = 1; before = Mph(); Run(.5f); Check(Mph() < before - 3, "left trigger brakes");
    pad.left_trigger = 0; pad.left_x = -1; Run(.5f); Check(c->curvature > 0, "left stick steers left");
    pad.left_x = 0; Run(.3f); Check(fabsf(c->curvature) < .01f, "and centres");
    pad.right_x = 1; Run(.4f); pad.right_x = 0; Run(.4f); Check(c->gear == 0, "sideways is neutral");
    pad.right_x = pad.right_y = .6f; Run(.8f); pad.right_x = pad.right_y = 0; Run(.2f); Check(c->gear == 4, "down-right is 4th");
    pad.buttons = eHarness_pad_shoulder_left; Run(.2f); Check(gGearbox.clutch > .9f, "L is the clutch");
    pad.buttons = 0; Run(.2f); Tap(KEY_Y); Run(.2f);

    NewCar(9); Run(.2f);
    for (int g = 1; g <= 9; g++) { Tap(KEY_1 + g - 1); n = WaitGear(g, 3); if (n < 0) break; Cruise(g, g * 14); }
    Check(c->gear == 9, "a nine-speed goes through all its gears");
    Run(.2f); NewCar(4);

    printf("Push-down reverse\n");
    Tap(KEY_4); WaitGear(4, 2); Cruise(4, 60); Run(.1f);
    last_message[0] = 0;
    pad.buttons = eHarness_pad_stick_right; pad.right_x = pad.right_y = -.6f; Run(.6f); pad.right_x = pad.right_y = 0; pad.buttons = 0; Run(.5f);
    Check(Mph() > 11 && c->gear == 0 && strstr(last_message, "TOO FAST"), "refused at speed, lever in neutral");
    keys[KEY_W] = 1; Run(8); keys[KEY_W] = 0;
    pad.buttons = eHarness_pad_stick_right; Run(.1f); pad.right_x = pad.right_y = -.6f; Run(.6f); Check(c->gear == -1, "push in, then up-left: reverse");
    pad.buttons = 0; Run(.5f); Check(c->gear == -1, "button up, stick still held: stays in reverse");
    pad.right_x = pad.right_y = 0; Run(.5f); Check(c->gear == -1, "stick centred: stays in reverse");
    pad.right_x = pad.right_y = -.6f; Run(.6f); pad.right_x = pad.right_y = 0; Run(.2f); Check(c->gear == 1, "up-left without the button: 1st");
    pad.right_x = pad.right_y = -.6f; Run(.1f); pad.buttons = eHarness_pad_stick_right; Run(.6f); pad.buttons = 0; pad.right_x = pad.right_y = 0; Run(.2f); Check(c->gear == -1, "pushing first and clicking late still gets reverse");
    pad.buttons = eHarness_pad_stick_right; Run(.1f); pad.buttons = 0; Run(.4f); Check(c->gear == 0, "a click on the centred stick: neutral");
    pad.right_x = -.6f; pad.right_y = .6f; pad.buttons = eHarness_pad_stick_right; Run(.6f); pad.right_x = pad.right_y = 0; pad.buttons = 0; Run(.2f); Check(c->gear == 2, "other gears ignore the button");
    pad_on = 0;

    for (n = 0; n < 2; n++) {
        int w = n ? 320 : 640, h = n ? 200 : 480;
        gBack_screen = BrPixelmapAllocate(BR_PMT_INDEX_8, w, h, NULL, 0);
        memset(gBack_screen->pixels, 99, w * h);
        for (int i = 0; i < 6; i++) gColours[i] = i;
        NewCar(6);
        Cruise(3, 55);
        GearboxDrawGauge(c);
        Dump(n ? "gauge_320.ppm" : "gauge_640.ppm");
    }
    printf(failures ? "%d FAILED\n" : "All passed\n", failures);
    return failures != 0;
}
