#include "Drive.h"
#include "Motor.h"
#include "Encoder.h"
#include "RobotConfig.h"
#include "IMU.h"
#include "NavEngine.h"

// Logical target and measured RPM variables for telemetry.
static double targetLeftRPM = 0.0;
static double targetRightRPM = 0.0;
static double measuredLeftRPM = 0.0;
static double measuredRightRPM = 0.0;

// Last commanded PWM values for telemetry.
static double lastLeftOut = 0.0;
static double lastRightOut = 0.0;

// Total cumulative encoder counts.
static long totalLeftCounts = 0;
static long totalRightCounts = 0;

// Diagnostic flag (set via WebSocket 't' key).
static bool diagActive = false;

// Odometry coordinates: X, Y, Z (in meters), Heading (in radians)
static double odomX = 0.0;
static double odomY = 0.0;
static double odomZ = 0.0;
static double odomHeading = 0.0;
static bool hasIMU = false;

// Distance Calibration Scale Factor
static double distanceScale = DEFAULT_DISTANCE_SCALE;

// Distance Calibration Test Mode
static bool distanceTestActive = false;
static double distanceTestTarget = 1.0;
static double distanceTestProgress = 0.0;

// 2-Second Linear Throttle Ramping (Applies ONLY to W/S Throttle, NOT Steering)
static bool rampEnabled = true;
static double rampedThrottle = 0.0;
static int rawTargetThrottle = 0;
static int rawTargetSteering = 0;

// Robot physical state tracking
static String botState = "Ground";
static unsigned long lastCollisionTime = 0;
static bool emergencyStopActive = false;
static bool eBrakeActive = false;

// Active straight-line gyro heading lock
static bool headingHoldActive = false;
static double targetHeadingHold = 0.0;

static double pwmToRPMTarget(int pwm)
{
    return (pwm / 255.0) * MAX_RPM;
}

void driveInit()
{
    motorInit();
    encoderInit();

    targetLeftRPM = 0.0;
    targetRightRPM = 0.0;
    measuredLeftRPM = 0.0;
    measuredRightRPM = 0.0;
    lastLeftOut = 0.0;
    lastRightOut = 0.0;
    totalLeftCounts = 0;
    totalRightCounts = 0;
    odomX = 0.0;
    odomY = 0.0;
    odomZ = 0.0;
    odomHeading = 0.0;
    botState = "Ground";
    distanceTestActive = false;
    distanceTestProgress = 0.0;
    rampedThrottle = 0.0;
    rawTargetThrottle = 0;
    rawTargetSteering = 0;
    emergencyStopActive = false;
    eBrakeActive = false;
    headingHoldActive = false;
    targetHeadingHold = 0.0;

    // Initialize onboard QMI8658 motion sensor
    hasIMU = imuInit();
}

void drive(int throttle, int steering)
{
    if (diagActive || emergencyStopActive) return;

    // Manual control input cancels autonomous Go Home or Distance Test drive
    if (throttle != 0 || steering != 0)
    {
        if (Nav_isGoingHome() || Nav_getState() != NAV_IDLE)
        {
            Nav_stopGoHome();
            Nav_cancelGoal();
            Serial.println("[NAV] Manual control override: Aborted Go Home / Navigation.");
        }
        if (distanceTestActive)
        {
            distanceTestActive = false;
            Serial.println("[TEST] Manual control override: Aborted Distance Test.");
        }
    }
    else if (Nav_isGoingHome() || distanceTestActive || Nav_getState() != NAV_IDLE)
    {
        return;
    }

    rawTargetThrottle = constrain(throttle, -255, 255);
    rawTargetSteering = constrain(steering, -255, 255);
}

void driveUpdate()
{
    if (emergencyStopActive)
    {
        stopMotors();
        botState = "EMERGENCY STOPPED";
        return;
    }

    long leftCounts = leftEncoder.getCount();
    leftEncoder.clearCount();
    totalLeftCounts += leftCounts;

    long rightCounts = rightEncoder.getCount();
    rightEncoder.clearCount();
    totalRightCounts += rightCounts;

    measuredLeftRPM = (leftCounts * 3000.0) / ENCODER_COUNTS_PER_REV;
    measuredRightRPM = (rightCounts * 3000.0) / ENCODER_COUNTS_PER_REV;

    if (eBrakeActive && rawTargetThrottle == 0 && rawTargetSteering == 0)
    {
        stopMotors();
        botState = "E-BRAKE ACTIVE";
        return;
    }

    // 1. Encoder Odometry Calculations (with distance calibration scale factor)
    double distancePerCount = (WHEEL_CIRCUMFERENCE / ENCODER_COUNTS_PER_REV) * distanceScale;
    double dLeft = leftCounts * distancePerCount;
    double dRight = rightCounts * distancePerCount;
    double dCenter = (dLeft + dRight) / 2.0;
    double dTheta = (dRight - dLeft) / WHEEL_BASE;

    odomZ = 0.0; // Flat ground assumption

    if (hasIMU)
    {
        imuUpdate();
        odomHeading = getImuYaw();

        // Project 2D position coordinates using center displacement and gyro yaw
        odomX += dCenter * cos(odomHeading);
        odomY += dCenter * sin(odomHeading);

        // --- Multi-Sensor State Classification ---
        double ax = getImuAccelX();
        double ay = getImuAccelY();
        double az = getImuAccelZ();
        double pitch = getImuPitch();
        double roll = getImuRoll();

        double gForce = sqrt(ax*ax + ay*ay + az*az);
        double horizontalAccel = sqrt(ax*ax + ay*ay);

        if (horizontalAccel > 1.6)
        {
            lastCollisionTime = millis();
        }

        if (millis() - lastCollisionTime < 1000)
        {
            botState = "Collision";
        }
        else if (abs(gForce - 1.0) > 0.4)
        {
            botState = "Lifted/Shaken";
        }
        else if (abs(pitch) > 0.52 || abs(roll) > 0.52)
        {
            botState = "High Tilt";
        }
        else if ((abs(lastLeftOut) > 100 || abs(lastRightOut) > 100) &&
                 (abs(measuredLeftRPM) < 5.0 && abs(measuredRightRPM) < 5.0))
        {
            botState = "Stalled";
        }
        else
        {
            botState = "Normal";
        }
    }
    else
    {
        // When driving pure straight (no steering input), ignore tiny encoder noise differential so heading stays rock-solid straight
        if (rawTargetSteering == 0 && rawTargetThrottle != 0)
        {
            dTheta = 0.0;
        }

        odomX += dCenter * cos(odomHeading + dTheta / 2.0);
        odomY += dCenter * sin(odomHeading + dTheta / 2.0);
        odomHeading += dTheta;
        botState = "Normal (No IMU)";

        // Normalize heading to [-PI, PI]
        while (odomHeading > 3.141592653589793)  odomHeading -= 2.0 * 3.141592653589793;
        while (odomHeading < -3.141592653589793) odomHeading += 2.0 * 3.141592653589793;
    }

    // 2. Autonomous Distance Test Mode
    if (distanceTestActive)
    {
        distanceTestProgress += abs(dCenter);
        if (distanceTestProgress < distanceTestTarget)
        {
            int pwrLeft = (int)round(150 * STRAIGHT_LEFT_SCALE);
            int pwrRight = (int)round(150 * STRAIGHT_RIGHT_SCALE);
            lastLeftOut = pwrLeft;
            lastRightOut = pwrRight;
            targetLeftRPM = pwmToRPMTarget(pwrLeft);
            targetRightRPM = pwmToRPMTarget(pwrRight);
            setLeftMotorTarget(pwrLeft);
            setRightMotorTarget(pwrRight);
            botState = "Distance Test";
        }
        else
        {
            driveStop();
            distanceTestActive = false;
            botState = "Test Complete";
            Serial.printf("[TEST] Distance Test Finished! Target: %.2fm, Calculated: %.2fm\n", distanceTestTarget, distanceTestProgress);
        }
        return;
    }

    // If autonomous navigation (NavEngine / Go Home) is active, do not overwrite motor targets with manual (0,0) targets
    if (Nav_isGoingHome() || Nav_getState() != NAV_IDLE)
    {
        return;
    }

    // 3. Manual Driving Execution with Optional 2-Second Linear Throttle Ramping
    if (rampEnabled)
    {
        const double RAMP_STEP = 2.55;
        if (rawTargetThrottle > rampedThrottle)
        {
            rampedThrottle += RAMP_STEP;
            if (rampedThrottle > rawTargetThrottle) rampedThrottle = rawTargetThrottle;
        }
        else if (rawTargetThrottle < rampedThrottle)
        {
            rampedThrottle -= RAMP_STEP;
            if (rampedThrottle < rawTargetThrottle) rampedThrottle = rawTargetThrottle;
        }
    }
    else
    {
        rampedThrottle = rawTargetThrottle;
    }

    int activeThrottle = (int)round(rampedThrottle);
    int activeSteering = rawTargetSteering;

    int mixedLeft = 0;
    int mixedRight = 0;

    if (activeThrottle != 0 && activeSteering == 0)
    {
        if (!headingHoldActive)
        {
            targetHeadingHold = odomHeading;
            headingHoldActive = true;
        }

        // Active gyro straight-line heading stabilization
        double driftErr = targetHeadingHold - odomHeading;
        while (driftErr > 3.141592653589793)  driftErr -= 2.0 * 3.141592653589793;
        while (driftErr < -3.141592653589793) driftErr += 2.0 * 3.141592653589793;

        double gz = HAL_IMU_angularVelocity(); // rad/s
        int autoCorr = (int)(driftErr * 45.0 - gz * 6.0);
        autoCorr = constrain(autoCorr, -30, 30);

        if (activeThrottle > 0)
        {
            mixedLeft = (int)round((activeThrottle - autoCorr) * STRAIGHT_LEFT_SCALE);
            mixedRight = (int)round((activeThrottle + autoCorr) * STRAIGHT_RIGHT_SCALE);
        }
        else
        {
            mixedLeft = (int)round((activeThrottle + autoCorr) * STRAIGHT_LEFT_SCALE);
            mixedRight = (int)round((activeThrottle - autoCorr) * STRAIGHT_RIGHT_SCALE);
        }
    }
    else
    {
        headingHoldActive = false;

        if (activeThrottle == 0 && activeSteering != 0)
        {
            double scale = abs(activeSteering) / 255.0;
            int pwrLeft = (int)round(TURN_LEFT_PWM * scale);
            int pwrRight = (int)round(TURN_RIGHT_PWM * scale);

            if (activeSteering > 0)
            {
                mixedLeft = pwrLeft;
                mixedRight = -pwrRight;
            }
            else
            {
                mixedLeft = -pwrLeft;
                mixedRight = pwrRight;
            }
        }
        else
        {
            mixedLeft = activeThrottle + activeSteering;
            mixedRight = activeThrottle - activeSteering;
        }
    }

    mixedLeft = constrain(mixedLeft, -255, 255);
    mixedRight = constrain(mixedRight, -255, 255);

    lastLeftOut = mixedLeft;
    lastRightOut = mixedRight;
    targetLeftRPM = pwmToRPMTarget(mixedLeft);
    targetRightRPM = pwmToRPMTarget(mixedRight);

    // Direct, uncorrupted motor target output (no artificial feedback interference!)
    setLeftMotorTarget(mixedLeft);
    setRightMotorTarget(mixedRight);
}

void driveStop()
{
    Nav_stopGoHome();
    distanceTestActive = false;
    headingHoldActive = false;
    rawTargetThrottle = 0;
    rawTargetSteering = 0;
    rampedThrottle = 0.0;
    targetLeftRPM = 0.0;
    targetRightRPM = 0.0;
    lastLeftOut = 0.0;
    lastRightOut = 0.0;
    stopMotors();
}

void setDiagActive(bool active)
{
    diagActive = active;
}

bool getDiagActive()
{
    return diagActive;
}

double getLeftTargetRPM()  { return targetLeftRPM; }
double getRightTargetRPM() { return targetRightRPM; }
double getLeftMeasuredRPM()  { return measuredLeftRPM; }
double getRightMeasuredRPM() { return measuredRightRPM; }
double getLeftPIDOutput()  { return lastLeftOut; }
double getRightPIDOutput() { return lastRightOut; }
long getLeftTotalCounts()  { return totalLeftCounts; }
long getRightTotalCounts() { return totalRightCounts; }

double getOdometryX() { return odomX; }
double getOdometryY() { return odomY; }
double getOdometryZ() { return 0.0; }
double getOdometryHeading() { return odomHeading; }

void resetOdometry()
{
    odomX = 0.0;
    odomY = 0.0;
    odomZ = 0.0;
    odomHeading = 0.0;
    resetImuHeading();
    botState = "Ground";

    Nav_resetPose();
    Serial.println("[NAV] Reset Map: Wiped checkpoint trail back to fresh Home Base (0,0).");
}

bool isImuActive()
{
    return hasIMU;
}

String getBotState()
{
    return botState;
}

void startGoHome()
{
    driveStop();
    Nav_startGoHome();
}

void stopGoHome()
{
    Nav_stopGoHome();
    driveStop();
}

bool isGoingHome()
{
    return Nav_isGoingHome();
}

void startDistanceTest(double targetMeters)
{
    driveStop();
    distanceTestTarget = targetMeters > 0.05 ? targetMeters : 1.0;
    distanceTestProgress = 0.0;
    distanceTestActive = true;
    Nav_stopGoHome();
    Serial.printf("[TEST] Distance Calibration Test started for target %.2fm\n", distanceTestTarget);
}

void stopDistanceTest()
{
    distanceTestActive = false;
    driveStop();
}

bool isDistanceTestActive()
{
    return distanceTestActive;
}

double getDistanceTestProgress()
{
    return distanceTestProgress;
}

double getDistanceTestTarget()
{
    return distanceTestTarget;
}

void setDistanceScale(double scale)
{
    if (scale > 0.1 && scale < 5.0)
    {
        distanceScale = scale;
        Serial.printf("[TEST] Applied new distance scale factor: %.4f\n", distanceScale);
    }
}

double getDistanceScale()
{
    return distanceScale;
}

void setRampEnabled(bool enabled)
{
    rampEnabled = enabled;
    if (!enabled)
    {
        rampedThrottle = rawTargetThrottle;
    }
}

bool getRampEnabled()
{
    return rampEnabled;
}

void driveBrake()
{
    Nav_stopGoHome();
    distanceTestActive = false;
    headingHoldActive = false;
    rawTargetThrottle = 0;
    rawTargetSteering = 0;
    rampedThrottle = 0.0;
    targetLeftRPM = 0.0;
    targetRightRPM = 0.0;
    lastLeftOut = 0.0;
    lastRightOut = 0.0;
    stopMotors();
}

void triggerEmergencyStop()
{
    emergencyStopActive = true;
    driveBrake();
    botState = "EMERGENCY STOPPED";
    Serial.println("[SAFETY] Emergency Stop Triggered!");
}

void clearEmergencyStop()
{
    emergencyStopActive = false;
    botState = "Ground";
    Serial.println("[SAFETY] Emergency Stop Cleared.");
}

bool isEmergencyStopped()
{
    return emergencyStopActive;
}

void setEBrakeMode(bool active)
{
    eBrakeActive = active;
    if (active)
    {
        driveBrake();
        botState = "E-BRAKE ACTIVE";
    }
}

bool isEBrakeMode()
{
    return eBrakeActive;
}