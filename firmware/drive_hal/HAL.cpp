#include "HAL.h"
#include "Motor.h"
#include "Encoder.h"
#include "IMU.h"
#include <Wire.h>
#include <INA219_WE.h>

static INA219_WE ina219(0x42);
static bool hasINA219 = false;

void HAL_init()
{
    motorInit();
    encoderInit();
    imuInit();

    // Check INA219 sensor on I2C (scan addresses 0x42, 0x40, 0x41, 0x44)
    uint8_t addrs[] = {0x42, 0x40, 0x41, 0x44};
    for (uint8_t a : addrs)
    {
        Wire.beginTransmission(a);
        if (Wire.endTransmission() == 0)
        {
            ina219 = INA219_WE(a);
            if (ina219.init())
            {
                hasINA219 = true;
                ina219.setADCMode(INA219_BIT_MODE_12);
                ina219.setMeasureMode(INA219_CONTINUOUS);
                Serial.printf("[HAL] INA219 Current/Voltage sensor found at 0x%02X\n", a);
                break;
            }
        }
    }
}

// --- Motors HAL Implementation ---
void HAL_Motors_forward(int speed)
{
    int pwm = constrain(speed, 0, 255);
    setLeftMotorTarget(pwm);
    setRightMotorTarget(pwm);
    updateMotors();
}

void HAL_Motors_backward(int speed)
{
    int pwm = constrain(speed, 0, 255);
    setLeftMotorTarget(-pwm);
    setRightMotorTarget(-pwm);
    updateMotors();
}

void HAL_Motors_stop()
{
    stopMotors();
}

void HAL_Motors_turnLeft(int speed)
{
    int pwm = constrain(speed, 0, 255);
    setLeftMotorTarget(pwm / 2);
    setRightMotorTarget(pwm);
    updateMotors();
}

void HAL_Motors_turnRight(int speed)
{
    int pwm = constrain(speed, 0, 255);
    setLeftMotorTarget(pwm);
    setRightMotorTarget(pwm / 2);
    updateMotors();
}

void HAL_Motors_pivotLeft(int speed)
{
    int pwm = constrain(speed, 0, 255);
    setLeftMotorTarget(-pwm);
    setRightMotorTarget(pwm);
    updateMotors();
}

void HAL_Motors_pivotRight(int speed)
{
    int pwm = constrain(speed, 0, 255);
    setLeftMotorTarget(pwm);
    setRightMotorTarget(-pwm);
    updateMotors();
}

void HAL_Motors_arcLeft(double radius, int speed)
{
    int pwm = constrain(speed, 0, 255);
    double ratio = (radius - WHEEL_BASE / 2.0) / (radius + WHEEL_BASE / 2.0);
    if (ratio < 0) ratio = 0;
    setLeftMotorTarget((int)(pwm * ratio));
    setRightMotorTarget(pwm);
    updateMotors();
}

void HAL_Motors_arcRight(double radius, int speed)
{
    int pwm = constrain(speed, 0, 255);
    double ratio = (radius - WHEEL_BASE / 2.0) / (radius + WHEEL_BASE / 2.0);
    if (ratio < 0) ratio = 0;
    setLeftMotorTarget(pwm);
    setRightMotorTarget((int)(pwm * ratio));
    updateMotors();
}

void HAL_Motors_setWheelSpeed(int leftPwm, int rightPwm)
{
    setLeftMotorTarget(leftPwm);
    setRightMotorTarget(rightPwm);
    updateMotors();
}

void HAL_Motors_brake()
{
    stopMotors();
}

void HAL_Motors_coast()
{
    setLeftMotorTarget(0);
    setRightMotorTarget(0);
    updateMotors();
}

int HAL_Motors_getLeftPWM()
{
    return getCurrentLeftPWM();
}

int HAL_Motors_getRightPWM()
{
    return getCurrentRightPWM();
}

#include "Drive.h"

// --- Encoder HAL Implementation ---
long HAL_Encoder_getLeftTicks()
{
    return getLeftTotalCounts();
}

long HAL_Encoder_getRightTicks()
{
    return getRightTotalCounts();
}

void HAL_Encoder_resetTicks()
{
    resetEncoderCounts();
}

double HAL_Encoder_distanceTravelled()
{
    long l = abs(getLeftTotalCounts());
    long r = abs(getRightTotalCounts());
    double avg = (l + r) / 2.0;
    return (avg / ENCODER_COUNTS_PER_REV) * WHEEL_CIRCUMFERENCE;
}

double HAL_Encoder_speed()
{
    double leftRPM = getLeftMeasuredRPM();
    double rightRPM = getRightMeasuredRPM();
    double avgRPM = (abs(leftRPM) + abs(rightRPM)) / 2.0;
    return (avgRPM / 60.0) * WHEEL_CIRCUMFERENCE; // m/s
}

void HAL_Encoder_rpm(double &leftRPM, double &rightRPM)
{
    leftRPM = getLeftMeasuredRPM();
    rightRPM = getRightMeasuredRPM();
}

// --- IMU HAL Implementation ---
double HAL_IMU_yaw()
{
    return getImuYaw();
}

double HAL_IMU_pitch()
{
    return getImuPitch();
}

double HAL_IMU_roll()
{
    return getImuRoll();
}

double HAL_IMU_heading()
{
    return getImuYaw();
}

double HAL_IMU_angularVelocity()
{
    return getImuGyroZ();
}

void HAL_IMU_acceleration(double &ax, double &ay, double &az)
{
    ax = getImuAccelX();
    ay = getImuAccelY();
    az = getImuAccelZ();
}

void HAL_IMU_calibrate()
{
    // IMU calibration stub
}

void HAL_IMU_zeroHeading()
{
    resetImuHeading();
}

// --- Battery HAL Implementation ---
float HAL_Battery_voltage()
{
    if (hasINA219)
    {
        return ina219.getBusVoltage_V();
    }
    int load = abs(HAL_Motors_getLeftPWM()) + abs(HAL_Motors_getRightPWM());
    float drop = (load / 510.0f) * 0.45f;
    return 12.20f - drop; // Nominal 3S battery voltage with load drop
}

float HAL_Battery_current()
{
    if (hasINA219)
    {
        return ina219.getCurrent_mA() / 1000.0f;
    }
    int load = abs(HAL_Motors_getLeftPWM()) + abs(HAL_Motors_getRightPWM());
    return 0.18f + (load / 510.0f) * 1.65f; // Estimated current draw in Amperes
}

float HAL_Battery_power()
{
    return HAL_Battery_voltage() * HAL_Battery_current();
}

int HAL_Battery_percentage()
{
    float v = HAL_Battery_voltage();
    if (v >= 12.6f) return 100;
    if (v <= 9.6f) return 0;
    return (int)(((v - 9.6f) / 3.0f) * 100.0f);
}

float HAL_Battery_temperature()
{
    return 25.0f; // Nominal ambient temp stub
}

bool HAL_Battery_lowBattery()
{
    return HAL_Battery_voltage() < 10.5f;
}

bool HAL_Battery_charging()
{
    return HAL_Battery_current() < -0.1f;
}

int HAL_Battery_estimateRemainingTime()
{
    float pct = HAL_Battery_percentage();
    return (int)(pct * 1.8f); // Minutes remaining estimate stub
}

// --- Servo HAL Stubs ---
static float currentPan = 90.0f;
static float currentTilt = 90.0f;

void HAL_Servo_pan(float angle)
{
    currentPan = constrain(angle, 0.0f, 180.0f);
}

void HAL_Servo_tilt(float angle)
{
    currentTilt = constrain(angle, 0.0f, 180.0f);
}

void HAL_Servo_home()
{
    HAL_Servo_pan(90.0f);
    HAL_Servo_tilt(90.0f);
}

void HAL_Servo_sweep()
{
    // Servo sweep animation stub
}

void HAL_Servo_trackTarget(float x, float y)
{
    // Target tracking stub
}

void HAL_Servo_lock()
{
    // Servo lock stub
}
