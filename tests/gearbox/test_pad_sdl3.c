// Feeds a virtual SDL3 gamepad through the real controller code in sdl3.c
#include "../../src/harness/platforms/sdl3.c"
#include <math.h>
br_pixelmap* gBack_screen;
void QuitGame(void) {}
tHarness_game_config harness_game_config;
tHarness_platform gHarness_platform;
int harness_debug_level;
void debug_printf(const char* fmt, const char* fn, const char* f2, ...) {}
void panic_printf(const char* fmt, const char* fn, const char* f2, ...) {}
static int rumbled;
static bool SDLCALL Rumble(void* u, Uint16 lo, Uint16 hi) { rumbled = lo; return true; }
int main(void) {
    SDL_VirtualJoystickDesc d;
    tHarness_gamepad p;
    int bad = 0;
    SDL_SetMainReady();
    if (SDL3_LoadSymbols() != 0) return 1;
    SDL_SetHint(SDL_HINT_JOYSTICK_ALLOW_BACKGROUND_EVENTS, "1");
    if (!SDL_Init(SDL_INIT_GAMEPAD)) { printf("init %s\n", SDL_GetError()); return 1; }
    if (SDL3_Harness_GetGamepad(&p)) { printf("unexpected pad\n"); return 1; }
    SDL_INIT_INTERFACE(&d);
    d.type = SDL_JOYSTICK_TYPE_GAMEPAD; d.naxes = SDL_GAMEPAD_AXIS_COUNT; d.nbuttons = SDL_GAMEPAD_BUTTON_COUNT; d.Rumble = Rumble; d.name = "Test pad";
    d.axis_mask = (1 << SDL_GAMEPAD_AXIS_COUNT) - 1; d.button_mask = (1u << SDL_GAMEPAD_BUTTON_COUNT) - 1;
    SDL_JoystickID id = SDL_AttachVirtualJoystick(&d);
    SDL_Delay(1100); SDL_PumpEvents();
    if (!id || !SDL3_Harness_GetGamepad(&p)) { printf("FAIL no pad: %s\n", SDL_GetError()); return 1; }
    SDL_Joystick* j = SDL_GetGamepadJoystick(gamepad);
#define AX(a, v) SDL_SetJoystickVirtualAxis(j, SDL_GAMEPAD_AXIS_##a, v)
#define READ() (SDL_UpdateJoysticks(), SDL_PumpEvents(), SDL3_Harness_GetGamepad(&p))
#define CHECK(c) do { printf("  %s %s\n", (c) ? "ok  " : "FAIL", #c); bad += !(c); } while (0)
    AX(LEFT_TRIGGER, -32768); AX(RIGHT_TRIGGER, -32768); READ();
    CHECK(p.left_trigger < .02f && p.right_trigger < .02f);
    AX(RIGHT_TRIGGER, 32767); AX(LEFTX, -32768); AX(RIGHTX, 20000); AX(RIGHTY, -20000); READ();
    CHECK(p.right_trigger > .98f && p.left_trigger < .02f);
    CHECK(p.left_x < -.98f && p.right_x > .5f && p.right_y < -.5f);
    CHECK(p.buttons == 0);
    SDL_SetJoystickVirtualButton(j, SDL_GAMEPAD_BUTTON_LEFT_SHOULDER, true); READ(); CHECK(p.buttons == eHarness_pad_shoulder_left);
    SDL_SetJoystickVirtualButton(j, SDL_GAMEPAD_BUTTON_LEFT_SHOULDER, false);
    SDL_SetJoystickVirtualButton(j, SDL_GAMEPAD_BUTTON_DPAD_LEFT, true); READ(); CHECK(p.buttons == eHarness_pad_dpad);
    SDL_SetJoystickVirtualButton(j, SDL_GAMEPAD_BUTTON_DPAD_LEFT, false);
    SDL_SetJoystickVirtualButton(j, SDL_GAMEPAD_BUTTON_RIGHT_STICK, true); READ(); CHECK(p.buttons == eHarness_pad_stick_right);
    SDL3_Harness_RumbleGamepad(1.f, .5f, 150); CHECK(rumbled > 60000);
    SDL_DetachVirtualJoystick(id); SDL_PumpEvents(); SDL_UpdateJoysticks(); CHECK(!SDL3_Harness_GetGamepad(&p));
    printf(bad ? "FAILED\n" : "All passed\n");
    return bad;
}
