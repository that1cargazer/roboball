#include "MotionEngine.h"

static RampProfile currentProfile = RAMP_LINEAR;
static DriveStyle currentStyle = STYLE_TANK;
static int currentSpeedPwm = SPEED_MEDIUM;
static bool isMovingState = false;

// Distance movement state
static bool distanceTaskActive = false;
static double distanceTargetMeters = 0.0;
static double distanceTravelledStart = 0.0;

// Rotation state
static bool rotationTaskActive = false;
static double rotationTargetHeading = 0.0;

void motionEngineInit()
{
    currentProfile = RAMP_LINEAR;
    currentStyle = STYLE_TANK;
    currentSpeedPwm = SPEED_MEDIUM;
    isMovingState = false;
    distanceTaskActive = false;
    rotationTaskActive = false;
}

void motionEngineStep()
{
    // Distance primitive tick
    if (distanceTaskActive)
    {
        double currentDist = HAL_Encoder_distanceTravelled() - distanceTravelledStart;
        if (abs(currentDist) >= distanceTargetMeters)
        {
            Motion_stop();
            distanceTaskActive = false;
        }
    }

    // Rotation primitive tick
    if (rotationTaskActive)
    {
        double currentHeading = HAL_IMU_yaw();
        double diff = rotationTargetHeading - currentHeading;
        while (diff > 3.141592653589793)  diff -= 2.0 * 3.141592653589793;
        while (diff < -3.141592653589793) diff += 2.0 * 3.141592653589793;

        if (abs(diff) < 0.15) // ~8.6 degrees tolerance
        {
            Motion_stop();
            rotationTaskActive = false;
        }
        else
        {
            int pwr = (abs(diff) > 0.40) ? 75 : 50;
            if (diff > 0)
                HAL_Motors_pivotLeft(pwr);
            else
                HAL_Motors_pivotRight(pwr);
        }
    }
}

void Motion_forward(SpeedLevel speed)
{
    distanceTaskActive = false;
    rotationTaskActive = false;
    currentSpeedPwm = (int)speed;
    isMovingState = true;
    HAL_Motors_forward(currentSpeedPwm);
}

void Motion_backward(SpeedLevel speed)
{
    distanceTaskActive = false;
    rotationTaskActive = false;
    currentSpeedPwm = (int)speed;
    isMovingState = true;
    HAL_Motors_backward(currentSpeedPwm);
}

void Motion_stop()
{
    distanceTaskActive = false;
    rotationTaskActive = false;
    isMovingState = false;
    HAL_Motors_stop();
}

void Motion_brake()
{
    distanceTaskActive = false;
    rotationTaskActive = false;
    isMovingState = false;
    HAL_Motors_brake();
}

void Motion_coast()
{
    distanceTaskActive = false;
    rotationTaskActive = false;
    isMovingState = false;
    HAL_Motors_coast();
}

void Motion_turnLeft(SpeedLevel speed)
{
    currentSpeedPwm = (int)speed;
    isMovingState = true;
    HAL_Motors_turnLeft(currentSpeedPwm);
}

void Motion_turnRight(SpeedLevel speed)
{
    currentSpeedPwm = (int)speed;
    isMovingState = true;
    HAL_Motors_turnRight(currentSpeedPwm);
}

void Motion_pivotLeft(SpeedLevel speed)
{
    currentSpeedPwm = (int)speed;
    isMovingState = true;
    HAL_Motors_pivotLeft(currentSpeedPwm);
}

void Motion_pivotRight(SpeedLevel speed)
{
    currentSpeedPwm = (int)speed;
    isMovingState = true;
    HAL_Motors_pivotRight(currentSpeedPwm);
}

void Motion_rotate(double targetDegrees, SpeedLevel speed)
{
    double rad = targetDegrees * (3.141592653589793 / 180.0);
    double initialHeading = HAL_IMU_yaw();
    rotationTargetHeading = initialHeading + rad;
    while (rotationTargetHeading > 3.141592653589793)  rotationTargetHeading -= 2.0 * 3.141592653589793;
    while (rotationTargetHeading < -3.141592653589793) rotationTargetHeading += 2.0 * 3.141592653589793;

    rotationTaskActive = true;
    distanceTaskActive = false;
    isMovingState = true;
}

void Motion_rotate180(SpeedLevel speed)
{
    Motion_rotate(180.0, speed);
}

bool Motion_moveDistance(double targetMeters, SpeedLevel speed)
{
    distanceTargetMeters = targetMeters;
    distanceTravelledStart = HAL_Encoder_distanceTravelled();
    distanceTaskActive = true;
    rotationTaskActive = false;
    isMovingState = true;
    HAL_Motors_forward((int)speed);
    return true;
}

void Motion_setSpeed(int speedPwm)
{
    currentSpeedPwm = constrain(speedPwm, 0, 255);
}

void Motion_setRampProfile(RampProfile profile)
{
    currentProfile = profile;
}

RampProfile Motion_getRampProfile()
{
    return currentProfile;
}

void Motion_setDriveStyle(DriveStyle style)
{
    currentStyle = style;
}

DriveStyle Motion_getDriveStyle()
{
    return currentStyle;
}

bool Motion_isMoving()
{
    return isMovingState;
}
