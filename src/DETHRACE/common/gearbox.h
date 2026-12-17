#ifndef GEARBOX_H
#define GEARBOX_H

// Manual gearbox mod. Not part of the original game.
//
// Replaces the automatic gearbox of the local player's car with an H-pattern manual:
// a clutch, sliding sleeves, and synchros that can be switched off.

#include "dr_types.h"

typedef enum tGearbox_phase {
    eGearbox_in,       // in gear, or resting in neutral
    eGearbox_pulling,  // sleeve leaving the old gear
    eGearbox_moving,   // sleeve crossing to the new gear
    eGearbox_matching, // synchro ring rubbing, sleeve blocked
    eGearbox_grinding, // no synchro, dog teeth clashing
    eGearbox_sliding,  // speeds match, sleeve going home
} tGearbox_phase;

typedef struct tGearbox {
    // what the driver is doing
    int want;           // gear the lever is being pushed towards (-1 reverse, 0 neutral)
    float clutch_pedal; // 0 = foot off, 1 = floored
    // mechanism
    int act;            // gear the sleeve is at or approaching
    tGearbox_phase phase;
    float travel;       // sleeve travel: 0 = neutral, 1 = home
    float clutch;       // clutch position, follows the pedal
    float shaft;        // input shaft speed, in engine rpm
    float contact_time; // how long the ring or the teeth have been touching
    float gap;          // speed gap when they first touched
    int locked;         // clutch has stopped slipping
    float clutch_torque; // torque through a slipping clutch
    float neutral_time;
    float wheels;       // speed of the driven tyres' surface, m/s. Not the road's when they spin, lock or leave the ground
    float drive_force;  // what the gearbox asked of the tyres
} tGearbox;

extern tGearbox gGearbox;

// Is this car driven through the manual gearbox right now?
int GearboxActive(tCar_spec* c);

// Called once a frame, before and after the game reads its own controls
int GearboxClaimsKey(int pKey);
void GearboxPollControls(tCar_spec* c, tCar_controls* pKeys, tJoystick* pJoystick, tU32 pTime_difference);

// Physics. These stand in for CalcEngineForce and DoRevs
void GearboxCalcEngineForce(tCar_spec* c, br_scalar dt);
void GearboxDoRevs(tCar_spec* c, br_scalar dt);

// Engine rpm at which gear pGear would match the driven wheels
float GearboxRevsForGear(tCar_spec* c, int pGear);

// Speed of the driven wheels, m/s at the tread
float GearboxWheelSpeed(tCar_spec* c);

void GearboxReset(tCar_spec* c);
void GearboxDrawGauge(tCar_spec* c);

// The animated cutaway, in gearbox_view.c
void GearboxDrawView(tCar_spec* c);

#endif
