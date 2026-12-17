# GPIO Pinout — Orbis Rover (ESP32)

This document lists the pin assignments for both the **Waveshare Drive HAL** (`firmware/drive_hal/RobotConfig.h`) and the **Coaxial Reaction-Wheel Controller** (`firmware/reaction_wheel/OrbisReactionDriver.hpp`).

---

## 1. Waveshare Drive HAL Pinout (`RobotConfig.h`)

| GPIO | Macro | Alias | Direction / Peripheral | Function |
| :--- | :--- | :--- | :--- | :--- |
| **26** | `LEFT_PWM_PIN` | `PWMA` | Output (LEDC Ch 6, 20 kHz, 8-bit) | Left motor PWM |
| **22** | `LEFT_IN1_PIN` | `AIN1` | Output | Left motor direction 1 |
| **23** | `LEFT_IN2_PIN` | `AIN2` | Output | Left motor direction 2 |
| **25** | `RIGHT_PWM_PIN` | `PWMB` | Output (LEDC Ch 5, 20 kHz, 8-bit) | Right motor PWM |
| **21** | `RIGHT_IN1_PIN` | `BIN1` | Output | Right motor direction 1 |
| **17** | `RIGHT_IN2_PIN` | `BIN2` | Output | Right motor direction 2 |
| **27** | `LEFT_ENCODER_A_PIN` | `AENCA` | Input (ESP32 PCNT) | Left encoder channel A |
| **16** | `LEFT_ENCODER_B_PIN` | `AENCB` | Input (ESP32 PCNT) | Left encoder channel B |
| **35** | `RIGHT_ENCODER_A_PIN` | `BENCA` | Input-only (ESP32 PCNT) | Right encoder channel A |
| **34** | `RIGHT_ENCODER_B_PIN` | `BENCB` | Input-only (ESP32 PCNT) | Right encoder channel B |
| **32** | `S_SDA` | — | I2C SDA | QMI8658 IMU (`0x6B`) + INA219 |
| **33** | `S_SCL` | — | I2C SCL | QMI8658 IMU (`0x6B`) + INA219 |

> [!NOTE]
> GPIO 34 and GPIO 35 on ESP32 are input-only and lack internal pull-up resistors. `Encoder.cpp` configures `puType::none` and relies on external board-side pull-ups.

### Motor / Encoder Header Wiring Note

```text
Board header layout:
  Left  header: MA1  3V3  AC1  AC2  GND  MA2
  Right header: MB1  3V3  BC1  BC2  GND  MB2

Standard 6-pin motor harness order:  -  +  V  G  A  B
Do NOT plug straight-through — map by signal function:
  -  -> MA1 / MB1
  +  -> MA2 / MB2
  V  -> 3V3
  G  -> GND
  A  -> AC1 / BC1
  B  -> AC2 / BC2
```

> [!CAUTION]
> Verify physical header silkscreen on the bench before powering on: trust the verified GPIO groupings (**26/22/23 + 27/16** for Left, **25/21/17 + 35/34** for Right).

---

## 2. Coaxial Reaction-Wheel Controller Pinout (`OrbisReactionDriver.hpp`)

| GPIO | Constant | Peripheral | Function |
| :--- | :--- | :--- | :--- |
| **4** | `ESC_LEFT_PIN` | LEDC Ch 0 (50 Hz, 16-bit) | Lower/Left BLHeli_S 20A ESC signal |
| **5** | `ESC_RIGHT_PIN` | LEDC Ch 1 (50 Hz, 16-bit) | Upper/Right BLHeli_S 20A ESC signal |
| **18** | `TB6612_PWMA` | LEDC Ch 2 (20 kHz, 8-bit) | Left TT drive motor PWM (50% clamped) |
| **19** | `TB6612_AIN1` | Output | Left TT motor direction 1 |
| **23** | `TB6612_AIN2` | Output | Left TT motor direction 2 |
| **25** | `TB6612_PWMB` | LEDC Ch 3 (20 kHz, 8-bit) | Right TT drive motor PWM (50% clamped) |
| **26** | `TB6612_BIN1` | Output | Right TT motor direction 1 |
| **27** | `TB6612_BIN2` | Output | Right TT motor direction 2 |
| **33** | `TB6612_STBY` | Output (Active HIGH) | TB6612FNG driver enable |
| **21 / 22** | `IMU_SDA / IMU_SCL` | I2C | MPU6050 / ICM20948 6-axis IMU |

---

## 3. Software Direction Trims (`RobotConfig.h`)

| Macro | Default | Effect |
| :--- | :---: | :--- |
| `LEFT_MOTOR_DIRECTION` | `-1` | Inverts left logical PWM sign prior to IN1/IN2 output |
| `RIGHT_MOTOR_DIRECTION` | `-1` | Inverts right logical PWM sign prior to IN1/IN2 output |
| `LEFT_ENCODER_DIRECTION` | `1` | Swaps A/B channels when `-1` |
| `RIGHT_ENCODER_DIRECTION` | `1` | Swaps A/B channels when `-1` |
| `IMU_YAW_DIRECTION` | `1` | Multiplies gyro-Z rate (positive = counter-clockwise) |
