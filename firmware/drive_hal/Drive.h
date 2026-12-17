#ifndef DRIVE_H
#define DRIVE_H

#include <Arduino.h>

// Drive Constants
#define MAX_RPM 180.0 // Maximum physical RPM of the wheels

void driveInit();
void drive(int throttle, int steering);
void driveUpdate();
void driveStop();

void setDiagActive(bool active);
bool getDiagActive();

// Telemetry accessors
double getLeftTargetRPM();
double getRightTargetRPM();
double getLeftMeasuredRPM();
double getRightMeasuredRPM();
double getLeftPIDOutput();
double getRightPIDOutput();
long getLeftTotalCounts();
long getRightTotalCounts();

// Odometry functions
double getOdometryX();
double getOdometryY();
double getOdometryZ();
double getOdometryHeading();
void resetOdometry();
bool isImuActive();
String getBotState();

// Autonomous Go-Home Navigation
void startGoHome();
void stopGoHome();
bool isGoingHome();

// Distance Calibration Test Mode
void startDistanceTest(double targetMeters);
void stopDistanceTest();
bool isDistanceTestActive();
double getDistanceTestProgress();
double getDistanceTestTarget();
void setDistanceScale(double scale);
double getDistanceScale();

// 2-Second Linear Throttle Ramping Settings
void setRampEnabled(bool enabled);
bool getRampEnabled();

// E-Brake & Emergency Stop Controls
void driveBrake();
void triggerEmergencyStop();
void clearEmergencyStop();
bool isEmergencyStopped();
void setEBrakeMode(bool active);
bool isEBrakeMode();

#endif // DRIVE_H
