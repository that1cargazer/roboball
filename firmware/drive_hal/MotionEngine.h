#ifndef MOTION_ENGINE_H
#define MOTION_ENGINE_H

#include <Arduino.h>
#include "HAL.h"

// -------------------------------------------------------------
// Layer 2: Motion Engine
// -------------------------------------------------------------

enum SpeedLevel {
    SPEED_VERY_SLOW = 50,
    SPEED_SLOW      = 80,
    SPEED_MEDIUM    = 130,
    SPEED_FAST      = 180,
    SPEED_MAXIMUM   = 255,
    SPEED_CRUISE    = 120,
    SPEED_PRECISION = 60
};

enum RampProfile {
    RAMP_INSTANT,
    RAMP_LINEAR,
    RAMP_S_CURVE
};

enum DriveStyle {
    STYLE_TANK,
    STYLE_ARC,
    STYLE_CONSTANT_HEADING,
    STYLE_REVERSE
};

void motionEngineInit();
void motionEngineStep();

// Primitive Movements
void Motion_forward(SpeedLevel speed = SPEED_MEDIUM);
void Motion_backward(SpeedLevel speed = SPEED_MEDIUM);
void Motion_stop();
void Motion_brake();
void Motion_coast();

// Turning Primitives
void Motion_turnLeft(SpeedLevel speed = SPEED_MEDIUM);
void Motion_turnRight(SpeedLevel speed = SPEED_MEDIUM);
void Motion_pivotLeft(SpeedLevel speed = SPEED_MEDIUM);
void Motion_pivotRight(SpeedLevel speed = SPEED_MEDIUM);
void Motion_rotate(double targetDegrees, SpeedLevel speed = SPEED_MEDIUM);
void Motion_rotate180(SpeedLevel speed = SPEED_MEDIUM);

// Distance Primitives
bool Motion_moveDistance(double targetMeters, SpeedLevel speed = SPEED_MEDIUM);

// Speed & Ramping Controls
void Motion_setSpeed(int speedPwm);
void Motion_setRampProfile(RampProfile profile);
RampProfile Motion_getRampProfile();
void Motion_setDriveStyle(DriveStyle style);
DriveStyle Motion_getDriveStyle();

bool Motion_isMoving();

#endif // MOTION_ENGINE_H
