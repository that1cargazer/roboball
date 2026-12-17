# Motor, Encoder & Control Loop Specification

Detailed kinematic and electrical parameters for `firmware/drive_hal/` (`Motor`, `Encoder`, `Drive`, `HAL`, and `PIDController`).

---

## 1. H-Bridge PWM Output Stage (`Motor.cpp`)

- **Carrier Frequency:** `20,000 Hz` (ultrasonic, eliminates audible whine)
- **Resolution:** 8-bit (`0–255`), channels 6 (Left) and 5 (Right)
- **Direction Truth Table** (after software trim `physicalPWM = dir * logicalPWM`):

| `physicalPWM` | `IN1` | `IN2` | LEDC Duty | State |
| :---: | :---: | :---: | :---: | :--- |
| `> 0` | `HIGH` | `LOW` | `pwm` | Forward |
| `< 0` | `LOW` | `HIGH` | `-pwm` | Reverse |
| `= 0` | `LOW` | `LOW` | `0` | Coast / Stop |

---

## 2. Quadrature Encoder Specification (`Encoder.cpp`)

- **Peripheral:** ESP32 hardware PCNT via `ESP32Encoder` (no software ISR overhead)
- **Decoding Mode:** Full quadrature (`4×`)
- **Glitch Filter:** `setFilter(1023)` APB clock cycles for PWM noise immunity
- **Resolution Constants:**
  - `ENCODER_PPR = 11.0` counts per motor shaft revolution
  - `GEAR_RATIO = 45.0` gearbox reduction
  - `ENCODER_COUNTS_PER_REV = 11 × 4 × 45 = 1,980` counts per wheel revolution

### Derived Mechanical Figures

| Parameter | Formula | Value |
| :--- | :--- | :--- |
| Wheel Circumference | `0.045 m × π` | **0.141372 m** |
| Linear Resolution | `0.141372 / 1980` | **71.40 µm / count** |
| Counts per Meter | `1980 / 0.141372` | **≈ 14,006 counts/m** |
| RPM Resolution (20 ms tick) | `3000 / 1980` | **1.515 RPM / count** |
| Max Linear Speed (`180 RPM`) | `(180 / 60) × 0.141372` | **0.424 m/s** |
| Wheel Base | `WHEEL_BASE` | **0.186 m** |

---

## 3. Speed & Odometry Equations (`Drive.cpp`)

Executed nominally at **50 Hz** (`20 ms` interval):

```cpp
measuredLeftRPM  = (leftCounts  * 3000.0) / ENCODER_COUNTS_PER_REV;
measuredRightRPM = (rightCounts * 3000.0) / ENCODER_COUNTS_PER_REV;

distancePerCount = (WHEEL_CIRCUMFERENCE / ENCODER_COUNTS_PER_REV) * distanceScale;
dLeft   = leftCounts  * distancePerCount;
dRight  = rightCounts * distancePerCount;
dCenter = (dLeft + dRight) / 2.0;
dTheta  = (dRight - dLeft) / WHEEL_BASE;
```

- **With IMU active:** `heading = getImuYaw()`, and `(x, y)` integrates using `dCenter · cos(heading)` and `dCenter · sin(heading)`.
- **Without IMU:** `heading` integrates `dTheta` (normalized to `[-π, π]`) using midpoint integration.

---

## 4. Throttle Ramp & Heading Hold

- **Linear Throttle Ramp:** Enabled by default (`RAMP_STEP = 2.55 PWM / 20 ms`, yielding a 2.0 s full-scale ramp from `0 → 255`). Steering applies immediately.
- **IMU Heading Hold (Straight Drive):** When driving straight (`T ≠ 0, S = 0`), latches current yaw and applies PD correction:
  `c = clamp((latchedHeading - heading) * 45.0 - gyroZ * 6.0, -30, 30)`
- **Drive Mixing Table** (`T, S ∈ [-255, 255]`):

| Regime | Left Command | Right Command |
| :--- | :--- | :--- |
| Straight forward | `round((T - c) * STRAIGHT_LEFT_SCALE)` | `round((T + c) * STRAIGHT_RIGHT_SCALE)` |
| Straight reverse | `round((T + c) * STRAIGHT_LEFT_SCALE)` | `round((T - c) * STRAIGHT_RIGHT_SCALE)` |
| Pure pivot turn | `±TURN_LEFT_PWM * |S| / 255` | `∓TURN_RIGHT_PWM * |S| / 255` |
| Mixed arc | `T + S` | `T - S` |

---

## 5. PID Controller Module (`PIDController.cpp`)

Provides a reusable discrete PID class (`Kp`, `Ki`, `Kd`, `sampleTime = 0.02 s`) featuring:
- Anti-creep zero-setpoint reset
- Conditional anti-windup clamping on the integral accumulator (`±255`)
- Derivative-on-measurement with first-order low-pass filter (`α = 0.8`)
