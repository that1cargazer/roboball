#ifndef HAL_H
#define HAL_H

#include <Arduino.h>
#include "RobotConfig.h"

// -------------------------------------------------------------
// Layer 1: Hardware Abstraction Layer (HAL)
// -------------------------------------------------------------

void HAL_init();

// --- Motors API ---
void HAL_Motors_forward(int speed);
void HAL_Motors_backward(int speed);
void HAL_Motors_stop();
void HAL_Motors_turnLeft(int speed);
void HAL_Motors_turnRight(int speed);
void HAL_Motors_pivotLeft(int speed);
void HAL_Motors_pivotRight(int speed);
void HAL_Motors_arcLeft(double radius, int speed);
void HAL_Motors_arcRight(double radius, int speed);
void HAL_Motors_setWheelSpeed(int leftPwm, int rightPwm);
void HAL_Motors_brake();
void HAL_Motors_coast();
int HAL_Motors_getLeftPWM();
int HAL_Motors_getRightPWM();

// --- Encoder API ---
long HAL_Encoder_getLeftTicks();
long HAL_Encoder_getRightTicks();
void HAL_Encoder_resetTicks();
double HAL_Encoder_distanceTravelled();
double HAL_Encoder_speed();
void HAL_Encoder_rpm(double &leftRPM, double &rightRPM);

// --- IMU API ---
double HAL_IMU_yaw();
double HAL_IMU_pitch();
double HAL_IMU_roll();
double HAL_IMU_heading();
double HAL_IMU_angularVelocity();
void HAL_IMU_acceleration(double &ax, double &ay, double &az);
void HAL_IMU_calibrate();
void HAL_IMU_zeroHeading();

// --- Battery API ---
float HAL_Battery_voltage();
float HAL_Battery_current();
float HAL_Battery_power();
int HAL_Battery_percentage();
float HAL_Battery_temperature();
bool HAL_Battery_lowBattery();
bool HAL_Battery_charging();
int HAL_Battery_estimateRemainingTime();

// --- Servo API (Stubs for Hardware Expansion) ---
void HAL_Servo_pan(float angle);
void HAL_Servo_tilt(float angle);
void HAL_Servo_home();
void HAL_Servo_sweep();
void HAL_Servo_trackTarget(float x, float y);
void HAL_Servo_lock();

#endif // HAL_H
