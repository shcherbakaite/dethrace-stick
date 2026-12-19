#include "gearbox.h"

#include "brender.h"
#include "car.h"
#include "constants.h"
#include "controls.h"
#include "crush.h"
#include "displays.h"
#include "globvars.h"
#include "globvrpb.h"
#include "globvrkm.h"
#include "graphics.h"
#include "harness/config.h"
#include "harness/hooks.h"
#include "input.h"
#include "pd/sys.h"
#include "sound.h"
#include "utility.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

// The game measures engine torque so that 1 unit spins the free engine up by 1 / 0.0002 = 5000 rpm a second
#define ENGINE_INERTIA 0.0002f
#define IDLE_REVS 800.0f
#define STALL_REVS 750.0f
#define REV_LIMIT 7000.0f
#define CLUTCH_GRIP 2.5f          // torque the closed clutch can carry, against about 1 from the engine
#define LOCK_REVS 400.0f          // the clutch can stop slipping inside this
#define SHAFT_DRAG 300.0f         // rpm lost per second by the shaft coasting with the clutch in
#define SYNCHRO_RATE 14000.0f     // rpm per second a synchro can move the free shaft
#define SYNCHRO_RATE_LOADED 1600.0f // the same, when it has to drag the whole engine
#define SYNCHRO_DONE 60.0f        // rpm
#define DOG_WINDOW 350.0f         // without synchros the teeth drop in if the gap is smaller than this
#define CLASH_RATE 500.0f         // grinding teeth drag the speeds together a little
#define SYNCHRO_TIMEOUT 0.8f
#define GRIND_TIMEOUT 0.55f
#define TIME_PULL 0.06f
#define TIME_MOVE 0.05f
#define TIME_SLIDE 0.05f
#define WHEEL_MASS 0.3f           // of the driven wheels, against the car
#define TYRE_CATCH 80.0f          // m/s per second: how fast a gripping tyre, or the handbrake, changes the wheel's speed
#define TRACTION_RATE 12000.0f    // rpm per second the traction control takes off spinning wheels
#define REVERSE_LOCKOUT 4.5f      // m/s, about 10 mph. Rolling forwards faster than this, reverse is refused

tGearbox gGearbox;

static int gManual_clutch; // the clutch key was used, so the mod leaves the clutch alone
static int gClutch_held;
static float gPad_clutch;
static tS3_sound_tag gGrind_tag;

static const char* gGear_names[] = { "REVERSE", "NEUTRAL", "1ST", "2ND", "3RD", "4TH", "5TH", "6TH", "7TH", "8TH", "9TH" };

static float Approach(float pValue, float pTarget, float pStep) {
    if (pValue < pTarget) {
        return pValue + pStep < pTarget ? pValue + pStep : pTarget;
    }
    return pValue - pStep > pTarget ? pValue - pStep : pTarget;
}

static float Clamp(float pValue, float pMin, float pMax) {
    return pValue < pMin ? pMin : (pValue > pMax ? pMax : pValue);
}

static const char* GearName(int pGear) {
    return gGear_names[(int)Clamp(pGear, -1, COUNT_OF(gGear_names) - 2) + 1];
}

static void Say(int pFont, const char* pFormat, int pGear) {
    char s[64];

    sprintf(s, pFormat, GearName(pGear));
    NewTextHeadupSlot(eHeadupSlot_misc, 0, 900, -pFont, s);
}

int GearboxActive(tCar_spec* c) {
    return harness_game_config.gearbox_enabled && c->driver == eDriver_local_human && c == &gProgram_state.current_car;
}

void GearboxReset(tCar_spec* c) {
    memset(&gGearbox, 0, sizeof(gGearbox));
    gGearbox.shaft = IDLE_REVS;
    c->revs = IDLE_REVS;
    c->gear = 0;
}

static float ForwardSpeed(tCar_spec* c) {
    return -BrVector3Dot((br_vector3*)c->car_master_actor->t.t.mat.m[2], &c->v);
}

static float RevsAtSpeed(tCar_spec* c, float pSpeed, int pGear) {
    return pGear == 0 ? 0.0f : pSpeed / c->speed_revs_ratio / (float)pGear;
}

// The output shaft is bolted to the driven wheels, so this follows them and not the road
float GearboxRevsForGear(tCar_spec* c, int pGear) {
    return RevsAtSpeed(c, gGearbox.wheels, pGear);
}

float GearboxWheelSpeed(tCar_spec* c) {
    return gGearbox.wheels;
}

static int DrivenWheelsInAir(tCar_spec* c) {
    return !c->number_of_wheels_on_ground || (c->oldd[0] >= c->susp_height[0] && c->oldd[1] >= c->susp_height[0]);
}

// Called after the tyre forces are known. pRoad is the road speed
static void TurnWheels(tCar_spec* c, float pRoad, float dt) {
    tGearbox* g;
    float engine;
    float road_revs;
    float tyre;
    int in_air;
    int sliding;

    g = &gGearbox;
    in_air = DrivenWheelsInAir(c);
    sliding = in_air || (c->wheel_slip & 2);
    engine = c->revs * c->speed_revs_ratio * (float)c->gear;
    road_revs = RevsAtSpeed(c, pRoad, c->gear);
    if (c->keys.brake && c->damage_units[eDamage_lr_brake].damage_level < HANDBRAKE_FAIL_DAMAGE && c->damage_units[eDamage_rr_brake].damage_level < HANDBRAKE_FAIL_DAMAGE) {
        g->wheels = Approach(g->wheels, 0.0f, TYRE_CATCH * dt);
    } else if (in_air && c->brake_force > 0.0f) {
        g->wheels = Approach(g->wheels, 0.0f, TYRE_CATCH * dt);
    } else if (c->gear != 0 && g->locked && (in_air || c->revs - road_revs > (sliding ? 50.0f : 250.0f))) {
        g->wheels = engine; // one solid piece from the engine to the tyres
    } else if (sliding && c->brake_force == 0.0f) {
        // a slipping clutch drags them towards the engine's speed, against whatever grip the tyres have
        tyre = in_air ? 0.0f : c->acc_force;
        if (c->gear != 0 && fabsf(g->drive_force) > fabsf(tyre)) {
            g->wheels = Approach(g->wheels, engine, fabsf(g->drive_force - tyre) / (WHEEL_MASS * c->M) * dt);
        } else if (!in_air) {
            g->wheels = Approach(g->wheels, pRoad, TYRE_CATCH * dt);
        }
    } else {
        g->wheels = Approach(g->wheels, pRoad, TYRE_CATCH * dt);
    }
}

// ---------------------------------------------------------------- controls

// Uses the game's own key codes, so it works with any keyboard layout the game supports
static const int gGear_keys[] = { KEY_1, KEY_2, KEY_3, KEY_4, KEY_5, KEY_6, KEY_7, KEY_8, KEY_9 }; // the big APC has nine

int GearboxClaimsKey(int pKey) {
    int i;

    if (!harness_game_config.gearbox_enabled || !gProgram_state.racing || gEntering_message || gAction_replay_mode || gGame_to_load >= 0) {
        return 0;
    }
    // Leave Ctrl+Q and friends to the game, and the number keys when edit mode is on
    if (PDKeyDown(KEY_CTRL_ANY) || PDKeyDown(KEY_CTRL_ANY_2) || PDKeyDown(KEY_ALT_ANY)) {
        return 0;
    }
    if (pKey == KEY_Q || pKey == KEY_W || pKey == KEY_E || pKey == KEY_N || pKey == KEY_R || pKey == KEY_T || pKey == KEY_Y || pKey == KEY_G) {
        return 1;
    }
    for (i = 0; i < COUNT_OF(gGear_keys) && gI_am_cheating != 0xa11ee75d; i++) {
        if (pKey == gGear_keys[i]) {
            return 1;
        }
    }
    return 0;
}

static int ModKeyDown(int pKey) {
    return GearboxClaimsKey(pKey) && PDKeyDown(pKey);
}

static int ModKeyPressed(int pKey) {
    static tU8 was_down[128];
    int down;
    int pressed;

    down = ModKeyDown(pKey);
    pressed = down && !was_down[pKey];
    was_down[pKey] = down;
    return pressed;
}

static void PushLever(tCar_spec* c, int pGear) {
    if (pGear > c->max_gear || (pGear == gGearbox.want && pGear == c->gear)) {
        return;
    }
    if (pGear == -1 && ForwardSpeed(c) > REVERSE_LOCKOUT) {
        Say(kFont_ORANGHED, "TOO FAST FOR %s", pGear);
        pGear = 0;
    }
    gGearbox.want = pGear;
    gGearbox.contact_time = 0.0f;
    gGearbox.neutral_time = 0.0f;
}

// The right stick is the lever. Left slot 1 and 2; then 3 and 4, then 5 and 6 if the car has them
static int StickGear(tCar_spec* c, float x, float y) {
    float size;
    int column;

    size = sqrtf(x * x + y * y);
    if (fabsf(y) < 0.27f * size) {
        return 0; // sideways: along the neutral channel
    }
    if (c->max_gear <= 4) {
        if (fabsf(x) > 0.2f * size) {
            column = x > 0.0f;
        } else {
            column = (gGearbox.want ? gGearbox.want : gGearbox.act) > 2;
        }
    } else {
        column = fabsf(x) < 0.38f * size ? 1 : (x > 0.0f ? 2 : 0);
    }
    return column * 2 + (y > 0.0f ? 2 : 1);
}

static void PollPad(tCar_spec* c, tCar_controls* pKeys, tJoystick* pJoystick, float dt) {
    static tHarness_gamepad pad;
    static int aim = -2;
    static int command = -2;
    static int click_down;
    int clicked;
    static int steering;
    static int rested;
    static float hold;
    static float need = 0.02f;
    static float rest = 1.0f;
    static float late;
    int can_drive;
    int gear;
    float size;

    gPad_clutch = 0.0f;
    if (gHarness_platform.GetGamepad == NULL || !gHarness_platform.GetGamepad(&pad)) {
        rested = 0;
        command = aim = -2;
        steering = 0;
        return;
    }
    can_drive = !gRace_finished && !c->knackered && !gWait_for_it;

    // Left stick steers. Once used it keeps control until it is centred, so the keyboard still works
    if (fabsf(pad.left_x) > 0.12f) {
        steering = 1;
        size = (fabsf(pad.left_x) - 0.12f) / 0.88f;
        // the game squares this value, which gives a gentle centre
        pJoystick->left = pad.left_x < 0.0f ? (tS32)(size * 65535.0f) : -1;
        pJoystick->right = pad.left_x > 0.0f ? (tS32)(size * 65535.0f) : -1;
    } else if (steering) {
        steering = 0;
        pJoystick->left = -1;
        pJoystick->right = 0;
    }
    if (can_drive) {
        if (pad.right_trigger > 0.04f) {
            pJoystick->acc = (tS32)(Clamp(pad.right_trigger, 0.0f, 1.0f) * 65535.0f);
        }
        if (pad.left_trigger > 0.04f) {
            pJoystick->dec = (tS32)(Clamp(pad.left_trigger, 0.0f, 1.0f) * 65535.0f);
        }
    }
    if (pad.buttons & (eHarness_pad_shoulder_left | eHarness_pad_dpad)) {
        gPad_clutch = 1.0f;
    }
    if (pad.buttons & eHarness_pad_south) {
        pKeys->brake = 1;
    }
    if (pad.buttons & eHarness_pad_north) {
        pKeys->horn = 1;
    }

    clicked = (pad.buttons & eHarness_pad_stick_right) != 0;
    size = sqrtf(pad.right_x * pad.right_x + pad.right_y * pad.right_y);
    if (size < 0.2f) {
        rested = 1;
        rest += dt;
        aim = -2;
        // A click on the centred stick selects neutral
        if (clicked && !click_down) {
            PushLever(c, 0);
            command = -2;
        }
        click_down = clicked;
        // A flick gets a moment to finish. After that a centred stick stops pushing
        if (command == -2 || command == 0 || gGearbox.want != command || c->gear == command) {
            command = -2;
        } else {
            late += dt;
            if (late > 0.4f || gGearbox.phase == eGearbox_grinding) {
                PushLever(c, 0);
                command = -2;
            }
        }
        return;
    }
    if (size < 0.35f || !rested) {
        return; // a stick that has never been seen at rest cannot shift
    }
    late = 0.0f;
    click_down = clicked;
    gear = StickGear(c, pad.right_x, pad.right_y);
    // Push the stick down and towards 1st for reverse, as on many real cars.
    // Letting the button up again while holding the stick there does not turn it into 1st
    if (gear == 1 && (clicked || command == -1)) {
        gear = -1;
    }
    if (gear != aim) {
        aim = gear;
        hold = 0.0f;
        need = rest < 0.1f ? 0.07f : 0.02f; // just released: ignore the spring back past centre
    }
    hold += dt;
    if (hold > need) {
        rest = 0.0f;
        if (gear != command) {
            command = gear;
            PushLever(c, gear);
        }
    }
}

void GearboxPollControls(tCar_spec* c, tCar_controls* pKeys, tJoystick* pJoystick, tU32 pTime_difference) {
    int i;
    int can_drive;
    float dt;

    if (!GearboxActive(c)) {
        return;
    }
    dt = pTime_difference / 1000.0f;
    can_drive = !gRace_finished && !c->knackered && !gWait_for_it;

    for (i = 0; i < COUNT_OF(gGear_keys); i++) {
        if (ModKeyPressed(gGear_keys[i])) {
            PushLever(c, i + 1);
        }
    }
    if (ModKeyPressed(KEY_N)) {
        PushLever(c, 0);
    }
    if (ModKeyPressed(KEY_R)) {
        PushLever(c, -1);
    }
    if (ModKeyPressed(KEY_T)) {
        harness_game_config.gearbox_synchros = !harness_game_config.gearbox_synchros;
        NewTextHeadupSlot(eHeadupSlot_misc, 0, 1500, -kFont_MEDIUMHD, harness_game_config.gearbox_synchros ? "SYNCHROS FITTED" : "NO SYNCHROS");
    }
    if (ModKeyPressed(KEY_G)) {
        static const char* names[] = { "GEARBOX VIEW OFF", "CLOSE-UP ON SHIFTS", "WHOLE GEARBOX ON SHIFTS", "CLOSE-UP ALWAYS ON", "WHOLE GEARBOX ALWAYS ON" };
        static const int next[] = { 1, 3, 4, 2, 0 }; // on shifts, then always, for each view

        harness_game_config.gearbox_animation = next[harness_game_config.gearbox_animation];
        NewTextHeadupSlot(eHeadupSlot_misc, 0, 1000, -kFont_MEDIUMHD, (char*)names[harness_game_config.gearbox_animation]);
    }
    if (ModKeyPressed(KEY_Y)) {
        gManual_clutch = !(gManual_clutch || !harness_game_config.gearbox_auto_clutch);
        harness_game_config.gearbox_auto_clutch = !gManual_clutch;
        NewTextHeadupSlot(eHeadupSlot_misc, 0, 1500, -kFont_MEDIUMHD, gManual_clutch ? "MANUAL CLUTCH" : "AUTOMATIC CLUTCH");
    }
    if (can_drive) {
        if (ModKeyDown(KEY_W)) {
            pKeys->dec = 1;
        }
        if (ModKeyDown(KEY_E)) {
            pKeys->acc = 1;
        }
    }
    PollPad(c, pKeys, pJoystick, dt);

    gClutch_held = ModKeyDown(KEY_Q) || gPad_clutch > 0.5f;
    if (gClutch_held && !gManual_clutch) {
        gManual_clutch = 1; // the driver has taken over
    }
}

// ---------------------------------------------------------------- mechanism

static void Grind(tCar_spec* c, float pGap) {
    float strength;

    strength = Clamp(0.55f + fabsf(pGap) / 5000.0f, 0.0f, 1.0f);
    if (!gGrind_tag || !DRS3SoundStillPlaying(gGrind_tag)) {
        // the game's own metal scrapes
        gGrind_tag = DRS3StartSound2(gCar_outlet, IRandomBetween(5010, 5012), 1, (int)(strength * 255), (int)(strength * 255), IRandomBetween(70000, 95000), 0x10000);
    }
    if (harness_game_config.gearbox_rumble && gHarness_platform.RumbleGamepad != NULL) {
        gHarness_platform.RumbleGamepad(strength, strength * 0.7f, 150);
    }
}

static int MidShift(void) {
    return gGearbox.want != 0 && gGearbox.phase != eGearbox_in;
}

static void GiveUp(void) {
    gGearbox.want = 0;
}

static void MoveSleeve(tCar_spec* c, float dt) {
    tGearbox* g;
    float stop;
    float diff;
    float rate;

    g = &gGearbox;
    if (g->act && g->act != g->want) {
        g->phase = eGearbox_pulling;
        g->travel -= dt / TIME_PULL;
        if (g->travel < 0.7f && c->gear) {
            c->gear = 0;
            g->locked = 0;
        }
        if (g->travel > 0.0f) {
            return;
        }
        g->travel = 0.0f;
        g->act = 0;
    }
    if (!g->want) {
        g->phase = eGearbox_in;
        g->neutral_time += dt;
        return;
    }
    if (c->gear == g->want) {
        g->phase = eGearbox_in;
        return;
    }
    g->act = g->want;
    stop = harness_game_config.gearbox_synchros ? 0.4f : 0.56f;
    if (g->phase != eGearbox_sliding && g->travel < stop) {
        g->phase = eGearbox_moving;
        g->travel += stop * dt / TIME_MOVE;
        if (g->travel < stop) {
            return;
        }
        g->travel = stop;
        g->contact_time = 0.0f;
        g->gap = g->shaft - GearboxRevsForGear(c, g->want);
    }
    if (g->phase != eGearbox_sliding) {
        diff = g->shaft - GearboxRevsForGear(c, g->want);
        g->contact_time += dt;
        if (harness_game_config.gearbox_synchros) {
            g->phase = eGearbox_matching;
            rate = g->clutch > 0.5f ? SYNCHRO_RATE : SYNCHRO_RATE_LOADED;
            g->shaft = Approach(g->shaft, g->shaft - diff, rate * dt);
            if (g->clutch <= 0.5f) {
                // the engine comes along too
                c->revs = Approach(c->revs, c->revs - diff, rate * dt);
            }
            if (fabsf(g->shaft - GearboxRevsForGear(c, g->want)) < SYNCHRO_DONE) {
                g->phase = eGearbox_sliding;
            } else if (g->contact_time > (g->clutch > 0.5f ? 3.0f : SYNCHRO_TIMEOUT)) {
                Say(kFont_ORANGHED, "%s BLOCKED - CLUTCH!", g->want);
                GiveUp();
            }
        } else if (fabsf(diff) < DOG_WINDOW) {
            g->phase = eGearbox_sliding;
        } else {
            g->phase = eGearbox_grinding;
            Grind(c, diff);
            g->shaft = Approach(g->shaft, g->shaft - diff, CLASH_RATE * dt);
            if (g->contact_time > GRIND_TIMEOUT) {
                Say(kFont_ORANGHED, "GRIND! %s REFUSED", g->want);
                if (harness_game_config.gearbox_damage > 0 && c->damage_units[eDamage_transmission].damage_level + harness_game_config.gearbox_damage <= 60) {
                    DamageUnit2(c, eDamage_transmission, harness_game_config.gearbox_damage);
                }
                GiveUp();
            }
        }
        if (g->phase != eGearbox_sliding) {
            return;
        }
    }
    g->travel += (1.0f - stop) * dt / TIME_SLIDE;
    if (g->travel >= 1.0f) {
        g->travel = 1.0f;
        g->phase = eGearbox_in;
        g->locked = 0;
        c->gear = g->want;
    }
}

static void MoveClutch(tCar_spec* c, float dt) {
    tGearbox* g;
    int pressed;

    g = &gGearbox;
    if (gManual_clutch || !harness_game_config.gearbox_auto_clutch) {
        pressed = gClutch_held;
    } else {
        pressed = MidShift() || g->phase == eGearbox_pulling;
    }
    // Revving on the grid must not jump the start, and the handbrake must not stop the engine
    if (gCountdown || gWait_for_it || c->keys.brake) {
        pressed = 1;
    }
    g->clutch_pedal = pressed;
    g->clutch = Approach(g->clutch, g->clutch_pedal, dt / (pressed ? 0.06f : 0.14f));
    if (g->clutch > 0.3f) {
        g->locked = 0;
    }
}

// ---------------------------------------------------------------- engine

static float Throttle(tCar_spec* c) {
    if (gManual_clutch == 0 && harness_game_config.gearbox_auto_clutch && MidShift()) {
        return 0.0f; // whoever works the clutch also lifts off the gas
    }
    if (c->joystick.acc > 0) {
        return Clamp(c->joystick.acc / 65535.0f, 0.0f, 1.0f);
    }
    return c->keys.acc ? 1.0f : 0.0f;
}

static float EngineTorque(tCar_spec* c, float pThrottle, int pFree) {
    float friction;
    float pull;
    float limit;

    friction = c->revs * c->revs / 100000000.0f + 0.2f;
    if (c->revs < IDLE_REVS && pThrottle <= 0.0f) {
        return (IDLE_REVS - c->revs) / 400.0f; // idle control
    }
    if (pThrottle <= 0.0f) {
        if (pFree) {
            // rev float: how fast a free engine drops, in rpm per second, set at 3000 rpm. Friction and pumping
            // grow with speed, so a street engine falls about twice as fast from 6000 and half as fast near idle
            return -harness_game_config.gearbox_rev_float * (0.4f + 0.6f * powf(c->revs / 3000.0f, 1.5f)) * ENGINE_INERTIA;
        }
        return -friction;
    }
    // the original engine, including damage and power-ups
    pull = 1.2f;
    if (fabs(c->curvature) > c->maxcurve / 2.0f && c->gear == 1 && c->traction_control && !pFree) {
        pull = 0.7f;
    }
    pull *= c->engine_power_multiplier * gEngine_powerup_factor[c->power_up_levels[1]];
    if (c->damage_units[eDamage_engine].damage_level > 10) {
        pull *= 1.0f - (float)(c->damage_units[eDamage_engine].damage_level - 10) / 100.0f;
    }
    if (pFree) {
        // a part-pressed pedal holds part revs
        limit = IDLE_REVS + pThrottle * (REV_LIMIT - IDLE_REVS);
        return (pull - friction) * Clamp((limit - c->revs) / 300.0f, 0.0f, 1.0f);
    }
    // the top gear keeps the original top speed, the others hit a rev limiter
    if (c->gear != c->max_gear || DrivenWheelsInAir(c)) {
        pull *= Clamp((REV_LIMIT - c->revs) / 200.0f, 0.0f, 1.0f);
    }
    return pull * pThrottle - friction;
}

void GearboxCalcEngineForce(tCar_spec* c, br_scalar dt) {
    tGearbox* g;
    float throttle;
    float brake;
    float target; // the gearbox's speed
    float road;   // what it would be without wheelspin
    float grip;
    float torque;
    int braked; // wheels held by the brakes with nothing to turn them
    br_scalar ts;
    br_scalar ts2;

    g = &gGearbox;
    c->acc_force = 0.0f;
    c->keys.backwards = c->gear < 0;

    // Something else took the car out of gear: a respawn, a recovery or a wrecked gearbox
    if (c->gear == 0 && g->phase == eGearbox_in && g->act != 0) {
        g->act = g->want = 0;
        g->travel = 0.0f;
        g->locked = 0;
    }

    MoveClutch(c, dt);
    MoveSleeve(c, dt);

    throttle = Throttle(c);
    if (throttle <= 0.0f) {
        c->traction_control = 1;
    }

    // Brakes, as in the original, except that a trigger works by how far it is pulled
    brake = c->joystick.dec > 0 ? Clamp(c->joystick.dec / 65535.0f, 0.0f, 1.0f) : (c->keys.dec ? 1.0f : 0.0f);
    if (brake > 0.0f) {
        if (c->brake_force == 0.0f) {
            c->brake_force = c->initial_brake * brake;
        } else {
            c->brake_force = Approach(c->brake_force, (c->initial_brake + c->brake_increase) * brake, (c->brake_increase + c->initial_brake) * dt);
        }
    } else {
        c->brake_force = 0.0f;
    }

    target = GearboxRevsForGear(c, c->gear);
    road = RevsAtSpeed(c, ForwardSpeed(c), c->gear);
    torque = EngineTorque(c, throttle, c->gear == 0 || g->clutch > 0.5f);
    c->torque = torque;
    g->clutch_torque = 0.0f;
    g->drive_force = 0.0f;
    if (c->gear == 0) {
        g->locked = 0;
        return;
    }

    grip = CLUTCH_GRIP * Clamp(1.0f - 2.0f * g->clutch, 0.0f, 1.0f) * MAX(1.0f, c->engine_power_multiplier * gEngine_powerup_factor[c->power_up_levels[1]]);
    if (!DrivenWheelsInAir(c)) {
        target = MAX(target, road); // wheels dragged below the road's speed are soon pulled round by it
    }
    braked = brake > 0.0f && DrivenWheelsInAir(c);
    if (g->locked && (target < STALL_REVS || braked)) {
        g->locked = 0; // too slow for this gear: slip the clutch rather than stall
    }
    if (!g->locked) {
        if (target < IDLE_REVS) {
            grip *= Clamp((c->revs - IDLE_REVS - 50.0f) / 2000.0f, 0.0f, 1.0f);
        }
        // torque that would bring the engine to the gearbox's speed in this step
        ts = (c->revs - target) * ENGINE_INERTIA / dt + torque;
        g->clutch_torque = Clamp(ts, -grip, grip);
        if (fabsf(c->revs - target) < LOCK_REVS && fabsf(ts) < grip && target >= STALL_REVS && grip >= CLUTCH_GRIP && !braked) {
            g->locked = 1;
        } else {
            c->acc_force = c->force_torque_ratio * g->clutch_torque / (float)c->gear;
            g->drive_force = c->acc_force;
            return;
        }
    }

    // Clutch fully home: the original engine model, which works from the road's speed
    c->target_revs = road;
    c->acc_force = c->force_torque_ratio * c->torque / (float)c->gear;
    if (c->brake_force != 0.0f) {
        c->revs = road;
    } else if (c->revs - 1.0f > road || c->revs + 1.0f < road) {
        ts = (c->torque * dt / ENGINE_INERTIA) + (c->revs - road);
        ts2 = (1.0 / (c->speed_revs_ratio * c->M) / (float)c->gear + 1.0 / (c->force_torque_ratio * ENGINE_INERTIA) * (double)c->gear) * dt;
        c->acc_force += ts / ts2;
    }
}

void GearboxDoRevs(tCar_spec* c, br_scalar dt) {
    tGearbox* g;
    float road;
    float target;
    float before;
    br_scalar wheel_spin_force;

    g = &gGearbox;
    road = ForwardSpeed(c);
    target = RevsAtSpeed(c, road, c->gear);
    if (c->gear != 0 && g->locked) {
        before = c->revs;
        if (DrivenWheelsInAir(c)) {
            wheel_spin_force = c->force_torque_ratio * c->torque;
        } else {
            wheel_spin_force = c->force_torque_ratio * c->torque - (double)c->gear * c->acc_force;
        }
        c->revs += wheel_spin_force / c->force_torque_ratio * dt / ENGINE_INERTIA;
        if (c->traction_control && wheel_spin_force > 0.0f && c->revs > target && target > 1000.0f && !DrivenWheelsInAir(c)) {
            // the original jumps straight to the road's speed
            c->revs = Approach(MAX(before, target), target, TRACTION_RATE * dt);
        }
    } else {
        c->revs += (c->torque - g->clutch_torque) * dt / ENGINE_INERTIA;
        // keep the game from treating clutch slip as wheelspin
        c->traction_control = 1;
    }
    c->revs = Clamp(c->revs, 0.0f, 12000.0f);
    TurnWheels(c, road, dt);

    // The input shaft turns with the gearbox when in gear, with the engine when only the clutch holds it
    if (c->gear != 0) {
        g->shaft = GearboxRevsForGear(c, c->gear);
    } else if (g->clutch < 0.5f && g->phase != eGearbox_matching) {
        g->shaft = c->revs;
    } else {
        g->shaft = Approach(g->shaft, 0.0f, SHAFT_DRAG * dt);
    }
    c->target_revs = MAX(target, 0.0f);
    c->just_changed_gear = 0;
}

// ---------------------------------------------------------------- gauge

// Colours are indices into gRGB_colours
static void Box(int pX, int pY, int pWidth, int pHeight, int pColour) {
    if (pWidth <= 0 || pHeight <= 0) {
        return;
    }
    if (harness_game_config.opengl_3dfx_mode) {
        // the OpenGL driver fills with 16-bit colour and counts rows from the bottom
        BrPixelmapRectangleFill(gBack_screen, pX, gBack_screen->height - pY - pHeight, pWidth, pHeight,
            BR_COLOUR_565(BR_RED(gRGB_colours[pColour]) >> 3, BR_GRN(gRGB_colours[pColour]) >> 2, BR_BLU(gRGB_colours[pColour]) >> 3));
    } else {
        BrPixelmapRectangleFill(gBack_screen, pX, pY, pWidth, pHeight, gColours[pColour]);
    }
}

// A linear rev bar, with a mark for the revs each gear needs to match the driven wheels
void GearboxDrawGauge(tCar_spec* c) {
    enum { BLACK, WHITE, RED, GREEN, BLUE, YELLOW };
    tGearbox* g;
    int scale;
    int left;
    int top;
    int width;
    int x;
    int i;
    int j;
    int row;
    int colour;
    int last_x;
    float bar;
    // 3x5 digits, one octal digit per row
    static const int digits[] = { 075557, 026227, 071747, 071717, 055711, 074717, 074757, 071111, 075757, 075717 };

    if (!GearboxActive(c) || !harness_game_config.gearbox_gauge || gAction_replay_mode || gMap_mode || gRace_finished || c->knackered || c != gCar_to_view) {
        return;
    }
    g = &gGearbox;
    scale = gBack_screen->width >= 640 ? 2 : 1;
    width = 100 * scale;
    left = (gBack_screen->width - width) / 2;
    top = gBack_screen->height - 17 * scale;
    if (gProgram_state.cockpit_on && gProgram_state.cockpit_image_index >= 0) {
        top = 28 * scale; // the dashboard has its own dials at the bottom, so sit under the race timer
    }

#define GAUGE_X(r) (left + (int)(Clamp((r) / 8000.0f, 0.0f, 1.0f) * width))
    Box(left - scale, top + 7 * scale, width + 2 * scale, 6 * scale, BLACK);
    Box(GAUGE_X(REV_LIMIT), top + 8 * scale, left + width - GAUGE_X(REV_LIMIT), 4 * scale, RED);
    // The game's engine model lets the revs trail the wheels slightly under power. That would read as a speed gap
    // in the bar, so show the gearbox's speed once the clutch has gripped
    bar = g->locked ? GearboxRevsForGear(c, c->gear) : c->revs;
    Box(left, top + 9 * scale, GAUGE_X(bar) - left, 2 * scale, g->phase == eGearbox_grinding ? RED : WHITE);

    last_x = left + 2 * width;
    for (i = 1; i <= c->max_gear && i < COUNT_OF(digits); i++) {
        float revs = GearboxRevsForGear(c, i);

        if (revs < 300.0f || revs > 8000.0f) {
            continue;
        }
        colour = i == c->gear ? GREEN : (i == g->want ? YELLOW : WHITE);
        x = GAUGE_X(revs);
        Box(x, top + 6 * scale, scale, 7 * scale, colour);
        // the high gears bunch up at low speed, so leave out numbers that would touch
        if (last_x - x < 4 * scale) {
            continue;
        }
        last_x = x;
        for (row = 0; row < 5; row++) {
            int bits = (digits[i] >> (3 * (4 - row))) & 7;

            for (j = 0; j < 3; j++) {
                if (bits & (4 >> j)) {
                    Box(x + (j - 1) * scale, top + row * scale, scale, scale, colour);
                }
            }
        }
    }
    // clutch: the bar empties as the pedal goes down
    Box(left - 5 * scale, top + 7 * scale, 3 * scale, 6 * scale, BLACK);
    i = (int)((1.0f - g->clutch) * 6 * scale + 0.5f);
    Box(left - 5 * scale, top + 13 * scale - i, 3 * scale, i, GREEN);
#undef GAUGE_X
}
