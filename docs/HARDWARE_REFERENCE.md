# Hardware Reference — Orbis Rover Drive & Control Electronics

Technical specification for the **Orbis Rover** ESP32 drive controller layer located in [`firmware/drive_hal/`](../firmware/drive_hal/) and the coaxial reaction-wheel driver in [`firmware/reaction_wheel/`](../firmware/reaction_wheel/).

---

## 1. Hardware Inventory

| Subsystem | Specification | Source Reference |
| :--- | :--- | :--- |
| **Controller Board** | Waveshare General Driver / UGV01 carrier board (see [`datasheets/General_Driver_for_Robots.pdf`](datasheets/General_Driver_for_Robots.pdf)) | `RobotConfig.h`, `Encoder.cpp` |
| **MCU** | ESP32 (`esp32dev`, Arduino core 2.x LEDC API) | `Motor.cpp` |
| **Motor Driver** | Dual H-bridge (`IN1` / `IN2` / `PWM`, TB6612FNG-compatible control interface) | `Motor.h`, `Motor.cpp` |
| **Drive Motors** | 2 × DC gearmotors (11 PPR motor shaft, 45:1 gear ratio) or voltage-clamped TT gearmotors | `Encoder.h`, `OrbisReactionDriver.hpp` |
| **Encoders** | 2 × full-quadrature (4×) A/B encoders via ESP32 hardware PCNT (`ESP32Encoder`) | `Encoder.h`, `Encoder.cpp` |
| **Reaction Wheels** | 2 × Emax ECOII 2004 3000KV outrunners on BLHeli_S 20A 3D-mode ESCs | `OrbisReactionDriver.hpp` |
| **IMU** | QMI8658 6-axis IMU on I2C (`0x6B`) — or MPU6050/ICM20948 on standalone reaction-wheel build | `HAL.cpp`, `OrbisReactionDriver.hpp` |
| **Power Monitor** | INA219 over I2C (auto-probed across `0x42`, `0x40`, `0x41`, `0x44`) | `HAL.cpp` |
| **Power Supply** | 3S LiPo (12.6 V full, 11.1 V nominal, 9.6 V 0% floor; low-battery alert < 10.5 V) | `HAL.cpp` |

---

## 2. Firmware Module Overview

### `firmware/reaction_wheel/`
- `OrbisReactionDriver.hpp` — Header-only ESP32 controller for the coaxial dual reaction-wheel assembly (`ReactionWheelSystem`), 50% duty-clamped 3S-safe TT drive motors (`DriveMotorSystem`), and Z-axis rate stabilizer (`ReactionPIDMixer`).

### `firmware/drive_hal/`
- `RobotConfig.h` — Central GPIO pin definitions, LEDC channels, software direction trims, wheel geometry, and I2C pins.
- `Motor.h` / `Motor.cpp` — Dual H-bridge PWM output stage (20 kHz, 8-bit LEDC).
- `Encoder.h` / `Encoder.cpp` — Hardware PCNT quadrature encoder reader with 1023-cycle glitch filter.
- `HAL.h` / `HAL.cpp` — Unified Hardware Abstraction Layer covering motors, encoders, IMU wrappers, INA219 telemetry, and servo expansion stubs.
- `Drive.h` / `Drive.cpp` — 50 Hz odometry integration, linear throttle ramp, IMU heading hold, tank mixing, and latched E-stop / E-brake safety logic.
- `MotionEngine.h` / `MotionEngine.cpp` — High-level motion primitives and velocity ramp helpers.
- `PIDController.h` / `PIDController.cpp` — Anti-windup PID controller with derivative-on-measurement low-pass filtering.

---

## 3. Toolchain & Library Requirements

| Dependency | Recommended Version | Notes |
| :--- | :--- | :--- |
| **ESP32 Arduino Core** | `2.0.17` (core 2.x) | Uses `ledcSetup()` / `ledcAttachPin()` (removed in core 3.x) |
| **ESP32Encoder** | `0.12.0` | Uses `attachFullQuad()`, `setFilter()`, `puType::none` |
| **INA219_WE** | `1.4.1` | Continuous 12-bit bus voltage & current sensing |
| **ArduinoJson** | `7.4.3` | v7 `JsonDocument` API for WebSocket telemetry/commands |
| **WebSockets (Links2004)** | `2.7.2` | Real-time Port 81 WebSocket server |

---

## 4. Control Timing & Safety Guarantees

- **Control Loop Cadence:** 50 Hz (20 ms period) for encoder accumulation, RPM calculation, odometry integration, and motor target updates.
- **Comms Watchdog:** 2000 ms timeout; if no valid WebSocket JSON frame arrives within 2 seconds, `driveStop()` halts both motors and clears active targets.
- **Emergency Stop (`estop`):** Latched hardware-safe halt (`IN1 = LOW`, `IN2 = LOW`, `PWM = 0`) until explicitly cleared via `{"clearEstop": true}`.
- **IMU Calibration:** Keep the robot completely stationary during boot calibration (QMI8658 auto-offset + 150-sample gyro-Z bias routine).

---

## 5. Battery Telemetry Fallback

When an INA219 sensor is detected on I2C, real bus voltage and current are reported. If absent, `HAL.cpp` provides a load-compensated estimate:

| Metric | With INA219 | Without INA219 (Fallback) |
| :--- | :--- | :--- |
| **Voltage (V)** | `getBusVoltage_V()` | `12.20 - (|L| + |R|) / 510 * 0.45` |
| **Current (A)** | `getCurrent_mA() / 1000` | `0.18 + (|L| + |R|) / 510 * 1.65` |
| **State of Charge (%)** | `clamp((V - 9.6) / 3.0 * 100, 0, 100)` | Same |
| **Low-Battery Warning** | `V < 10.5 V` | Same |
