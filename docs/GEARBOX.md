# Manual gearbox mod

Swaps Carmageddon's automatic gearbox for an H-pattern manual with a clutch and synchros.
Only your own car changes. Opponents keep the automatic.

## Controls

| | Keyboard | Controller |
|---|---|---|
| Clutch | hold Q | hold L, or the D-pad |
| Brake | W | left trigger |
| Gas | E | right trigger |
| Gears | 1 to 9, as many as the car has | right stick, up to 6th |
| Neutral | N | right stick sideways, or click it in |
| Reverse | R | push the right stick in and towards 1st (up-left) |
| Steering | the game's own keys | left stick |
| Handbrake | the game's own key | bottom face button |
| Horn | the game's own key | top face button |
| Synchros on or off | T | |
| Automatic clutch on or off | Y | |
| Gearbox view: close-up on shifts, close-up always, whole gearbox on shifts, whole gearbox always, off | G | |

Right stick, car with up to four gears: up-left 1, down-left 2, up-right 3, down-right 4.
Most cars have six gears, a few have four or five, and the big APC has nine (7 to 9 from the keyboard).
Car with five gears or more: up-left 1, down-left 2, up 3, down 4, up-right 5, down-right 6.

Reverse is refused if you are rolling forwards faster than about 10 mph.

The game's own accelerate and brake keys still work. While you race, the mod takes over Q, W, E, R, T, Y, G, N
and the number keys. Q, W and E normally look left, ahead and right in the cockpit. Menus are keyboard and mouse only.

## How it behaves

- **Synchros on:** the lever waits while the synchro matches speeds, then the gear slides in. Let go of the clutch too
  early and the synchro has to drag the whole engine, so it blocks the shift.
- **Synchros off:** if the speeds are more than 350 rpm apart the teeth grind, the gear is refused and the gearbox takes
  a little damage. Match the revs first: go to neutral, let the clutch out, blip the gas, then shift.
- **Automatic clutch:** on at the start. Touching the clutch turns it off; Y turns it back on.
- The output shaft turns with the driven wheels, not with the road. They spin if you drop the clutch at high revs, run up
  to the rev limiter on the gas in the air, and stop with the handbrake, and the gearbox goes with them.
- The clutch slips rather than stalling the engine. It is held in during the countdown and while the handbrake is on.

The bar at the bottom of the screen (at the top in the cockpit view) shows engine rpm. The numbers mark the rpm each gear needs to match the driven wheels, so
a shift is smooth when the bar ends at that number. The small green block on the left is the clutch.

## The gearbox view

It slides in while you shift and goes away a second later, or G keeps either view on screen. It is a live cutaway of your gearbox, drawn from what the mod is really doing. Pale parts turn with the engine, coral parts
with the wheels. The brass ring glows while it matches speeds, and the dog teeth throw sparks when they clash. The
gears turn about 80 times slower than real life so you can follow them. The close-up follows the synchro you are using.

The small H-pattern by the rev counter shows where the lever is. It turns brass while a synchro holds it back, and red and
shaking while the teeth grind.

## Settings

Add this to `dethrace.ini`:

```ini
[Gearbox]
; 0 brings back the original automatic
Enabled = 1
Synchros = 1
AutoClutch = 1
Gauge = 1
; Gearbox view at the start: 0 off, 1 close-up on shifts, 2 whole gearbox on shifts, 3 close-up always, 4 whole gearbox always
Animation = 1
; Seconds the view stays after a shift. -1 keeps it on screen all the time
AnimationStay = 1
; The H-pattern by the rev counter
Gate = 1
Rumble = 1
; Damage each time the teeth are refused. 0 turns it off, otherwise use 5 or more. Grinding stops at 60% damage
GrindDamage = 5
; How fast the free engine loses revs at 3000 rpm, in rpm per second, 50 to 5000. 2000 is a typical street car,
; 3500 or more a light race engine. It drops faster at high revs and slower near idle
RevFloat = 2000
```

Command line: `--no-gearbox`, `--no-synchros`, `--manual-clutch`.

## Nintendo Switch 2 Pro Controller

Needs SDL 3.4 built with libusb, and a USB cable. The packaged Windows build has both.

## Testing

`tests/gearbox/run.sh` drives a car on a flat floor with the game's real physics code. It needs a Linux Ninja build in
`build` and no game data.
