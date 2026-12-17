#ifndef ROBOT_CONFIG_H
#define ROBOT_CONFIG_H

// Board-side connector layout:
// Left  header: MA1 3V3 AC1 AC2 GND MA2
// Right header: MB1 3V3 BC1 BC2 GND MB2
//
// Motor/encoder-side layout reported by the user: - + V G A B
// A straight-through plug is not electrically compatible with the board header.
// Wire by function instead:
//   - -> MA1/MB1, + -> MA2/MB2
//   V -> 3V3, G -> GND
//   A -> AC1/BC1, B -> AC2/BC2

// Motor A: logical left track, board labels MA1/MA2/PWMA.
#define LEFT_PWM_PIN 26
#define LEFT_IN1_PIN 22
#define LEFT_IN2_PIN 23
#define LEFT_PWM_CHANNEL 6

// Motor B: logical right track, board labels MB1/MB2/PWMB.
#define RIGHT_PWM_PIN 25
#define RIGHT_IN1_PIN 21
#define RIGHT_IN2_PIN 17
#define RIGHT_PWM_CHANNEL 5

// Encoder pins from the Waveshare UGV01 board labels.
#define LEFT_ENCODER_A_PIN 27  // BC1
#define LEFT_ENCODER_B_PIN 16  // BC2
#define RIGHT_ENCODER_A_PIN 35 // AC1
#define RIGHT_ENCODER_B_PIN 34 // AC2

// Direction trims. Flip one of these from 1 to -1 only if that physical side
// moves/counts backward after the wiring is corrected.
#define LEFT_MOTOR_DIRECTION -1
#define RIGHT_MOTOR_DIRECTION -1
#define LEFT_ENCODER_DIRECTION 1
#define RIGHT_ENCODER_DIRECTION 1

// Open-loop straight-drive trim. Keep turns at full power, but reduce the
// faster side for W/S so the chassis tracks straighter. Tune in 0.05 steps.
#define STRAIGHT_LEFT_SCALE 1.00
#define STRAIGHT_RIGHT_SCALE 1.00

// Pure A/D turn power.
#define TURN_LEFT_PWM 225
#define TURN_RIGHT_PWM 225

// Physical dimensions for odometry (in meters)
// Note: If the minimap shows more or less distance than the robot physically travels,
// you can calibrate this by slightly adjusting WHEEL_DIAMETER.
#define WHEEL_DIAMETER 0.045          // 45mm effective diameter (43mm sprocket + track thickness)
#define WHEEL_BASE 0.186              // 186mm track-to-track separation (230mm - 44mm)
#define WHEEL_CIRCUMFERENCE (WHEEL_DIAMETER * 3.141592653589793)

// I2C pins for Waveshare board
#define S_SDA 32
#define S_SCL 33

// Default distance calibration scale (1.00 = uncalibrated).
// Can be adjusted via dashboard calibration run or updated here.
#define DEFAULT_DISTANCE_SCALE 1.00

// IMU yaw direction calibration. Set to 1 or -1 depending on physical mounting.
// Standard right-hand Z-up orientation: positive gyro Z = counterclockwise (left turn).
#define IMU_YAW_DIRECTION 1
#endif // ROBOT_CONFIG_H