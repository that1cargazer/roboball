#ifndef ENCODER_H
#define ENCODER_H

#include <Arduino.h>
#include <ESP32Encoder.h>
#include "RobotConfig.h"

// Compatibility aliases for board encoder labels.
#define AENCA LEFT_ENCODER_A_PIN
#define AENCB LEFT_ENCODER_B_PIN
#define BENCA RIGHT_ENCODER_A_PIN
#define BENCB RIGHT_ENCODER_B_PIN

// Encoder Constants
#define ENCODER_PPR 11.0         // Encoder counts per motor-shaft revolution
#define GEAR_RATIO 45.0          // Gearbox reduction ratio
// 4x resolution count: 11 * 4 * 45 = 1980 counts per full wheel revolution
#define ENCODER_COUNTS_PER_REV (ENCODER_PPR * 4.0 * GEAR_RATIO)

extern ESP32Encoder leftEncoder;
extern ESP32Encoder rightEncoder;

void encoderInit();
void getEncoderSpeeds(double &leftRPM, double &rightRPM);
void resetEncoderCounts();

#endif // ENCODER_H