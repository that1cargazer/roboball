#ifndef MOTOR_H
#define MOTOR_H

#include <Arduino.h>
#include "RobotConfig.h"

// Compatibility aliases used by the motor driver implementation.
#define PWMA LEFT_PWM_PIN
#define AIN1 LEFT_IN1_PIN
#define AIN2 LEFT_IN2_PIN
#define PWMB RIGHT_PWM_PIN
#define BIN1 RIGHT_IN1_PIN
#define BIN2 RIGHT_IN2_PIN

// PWM Configuration
#define PWM_FREQ 20000
#define PWM_RESOLUTION 8

#define LEFT_CHANNEL LEFT_PWM_CHANNEL
#define RIGHT_CHANNEL RIGHT_PWM_CHANNEL

// Legacy constant kept for compatibility; updateMotors now applies targets immediately.
#define MAX_PWM_STEP 255

void motorInit();
void setLeftMotorTarget(int pwm);
void setRightMotorTarget(int pwm);
void updateMotors();
void stopMotors(); // Immediate stop (bypasses ramp, for safety/failsafe)

// Accessors for telemetry & settings
int getCurrentLeftPWM();
int getCurrentRightPWM();
void setSCurveEnabled(bool enabled);
bool getSCurveEnabled();

#endif // MOTOR_H