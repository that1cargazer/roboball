/**
 * ============================================================================
 * Orbis Rover — Dual Reaction-Wheel & Drive Firmware Driver (ESP32)
 * ============================================================================
 * Hardware Architecture:
 * - MCU:             ESP32 WROOM-32 / NodeMCU
 * - Power Bus:       3S 11.1V (12.6V max) LiPo + 1000 uF 35V Low-ESR bulk cap
 * - Reaction Wheels: Dual Emax ECOII 2004 3000KV on BLHeli_S 20A ESCs (3D Mode)
 * - Drive Motors:    Dual TT Gearmotors on TB6612FNG (50% duty voltage clamp)
 * - IMU:             MPU6050 / ICM20948 over I2C (SDA = 21, SCL = 22)
 * ============================================================================
 */

#pragma once

#include <Arduino.h>
#include <Wire.h>

namespace OrbisRover {

// ----------------------------------------------------------------------------
// GPIO Pin Map
// ----------------------------------------------------------------------------
namespace Pins {
    // BLHeli_S ESC signal outputs (ESP32 LEDC hardware PWM)
    constexpr int ESC_LEFT_PIN   = 4;
    constexpr int ESC_RIGHT_PIN  = 5;

    // TB6612FNG dual H-bridge control pins
    constexpr int TB6612_PWMA    = 18; // Left TT motor PWM
    constexpr int TB6612_AIN1    = 19; // Left direction 1
    constexpr int TB6612_AIN2    = 23; // Left direction 2
    constexpr int TB6612_PWMB    = 25; // Right TT motor PWM
    constexpr int TB6612_BIN1    = 26; // Right direction 1
    constexpr int TB6612_BIN2    = 27; // Right direction 2
    constexpr int TB6612_STBY    = 33; // Driver standby (active HIGH)

    // I2C bus for 6-axis IMU
    constexpr int IMU_SDA        = 21;
    constexpr int IMU_SCL        = 22;
}

// ----------------------------------------------------------------------------
// ESP32 LEDC PWM Configuration
// ----------------------------------------------------------------------------
namespace PWMConfig {
    // BLHeli_S ESC channels (50 Hz standard servo frame, 1000-2000 us pulses)
    constexpr int ESC_L_CHANNEL  = 0;
    constexpr int ESC_R_CHANNEL  = 1;
    constexpr int ESC_FREQ_HZ    = 50;
    constexpr int ESC_RESOLUTION = 16; // 0 - 65535 ticks per 20,000 us

    constexpr uint32_t ESC_NEUTRAL_PULSE_US = 1500; // 3D neutral (0 RPM)
    constexpr uint32_t ESC_MIN_PULSE_US     = 1000; // Full reverse
    constexpr uint32_t ESC_MAX_PULSE_US     = 2000; // Full forward

    inline uint32_t usToTicks(uint32_t us) {
        return (us * 65535UL) / 20000UL;
    }

    // TB6612 TT motor PWM channels (20 kHz ultrasonic)
    constexpr int TT_L_CHANNEL   = 2;
    constexpr int TT_R_CHANNEL   = 3;
    constexpr int TT_FREQ_HZ     = 20000;
    constexpr int TT_RESOLUTION  = 8; // 0 - 255

    // Voltage safety clamp for 3S LiPo feeding 3-6V TT gearmotors (50% max duty)
    constexpr uint8_t TT_MAX_PWM = 127;
}

// ----------------------------------------------------------------------------
// Coaxial Reaction-Wheel Controller
// ----------------------------------------------------------------------------
class ReactionWheelSystem {
public:
    void begin() {
        ledcSetup(PWMConfig::ESC_L_CHANNEL, PWMConfig::ESC_FREQ_HZ, PWMConfig::ESC_RESOLUTION);
        ledcAttachPin(Pins::ESC_LEFT_PIN, PWMConfig::ESC_L_CHANNEL);

        ledcSetup(PWMConfig::ESC_R_CHANNEL, PWMConfig::ESC_FREQ_HZ, PWMConfig::ESC_RESOLUTION);
        ledcAttachPin(Pins::ESC_RIGHT_PIN, PWMConfig::ESC_R_CHANNEL);

        setNeutral();
    }

    /**
     * BLHeli_S 3D bi-directional arming sequence: holds 1500 us neutral
     * pulses until the ESCs lock zero-throttle.
     */
    void armESCs(uint32_t arming_duration_ms = 3000) {
        Serial.println(F("[Orbis/ESC] Holding 1500 us neutral for 3D arming..."));
        const uint32_t start = millis();
        while (millis() - start < arming_duration_ms) {
            setNeutral();
            delay(20);
        }
        Serial.println(F("[Orbis/ESC] ESCs armed and ready."));
    }

    void setNeutral() {
        const uint32_t neutral_ticks = PWMConfig::usToTicks(PWMConfig::ESC_NEUTRAL_PULSE_US);
        ledcWrite(PWMConfig::ESC_L_CHANNEL, neutral_ticks);
        ledcWrite(PWMConfig::ESC_R_CHANNEL, neutral_ticks);
    }

    /**
     * Command coaxial reaction torque along the vertical Z axis.
     * @param control_effort Normalized yaw demand in [-1.0, 1.0].
     */
    void setReactionTorque(float control_effort) {
        control_effort = constrain(control_effort, -1.0f, 1.0f);
        const int delta_us = static_cast<int>(control_effort * 450.0f);

        const int left_us  = constrain(PWMConfig::ESC_NEUTRAL_PULSE_US + delta_us, 1050, 1950);
        const int right_us = constrain(PWMConfig::ESC_NEUTRAL_PULSE_US + delta_us, 1050, 1950);

        ledcWrite(PWMConfig::ESC_L_CHANNEL, PWMConfig::usToTicks(left_us));
        ledcWrite(PWMConfig::ESC_R_CHANNEL, PWMConfig::usToTicks(right_us));
    }
};

// ----------------------------------------------------------------------------
// Voltage-Clamped TT Drive Motor Controller
// ----------------------------------------------------------------------------
class DriveMotorSystem {
public:
    void begin() {
        pinMode(Pins::TB6612_AIN1, OUTPUT);
        pinMode(Pins::TB6612_AIN2, OUTPUT);
        pinMode(Pins::TB6612_BIN1, OUTPUT);
        pinMode(Pins::TB6612_BIN2, OUTPUT);
        pinMode(Pins::TB6612_STBY, OUTPUT);

        digitalWrite(Pins::TB6612_STBY, HIGH);

        ledcSetup(PWMConfig::TT_L_CHANNEL, PWMConfig::TT_FREQ_HZ, PWMConfig::TT_RESOLUTION);
        ledcAttachPin(Pins::TB6612_PWMA, PWMConfig::TT_L_CHANNEL);

        ledcSetup(PWMConfig::TT_R_CHANNEL, PWMConfig::TT_FREQ_HZ, PWMConfig::TT_RESOLUTION);
        ledcAttachPin(Pins::TB6612_PWMB, PWMConfig::TT_R_CHANNEL);

        stop();
    }

    void setSpeeds(float left_speed, float right_speed) {
        setSingleMotor(left_speed, Pins::TB6612_AIN1, Pins::TB6612_AIN2, PWMConfig::TT_L_CHANNEL);
        setSingleMotor(right_speed, Pins::TB6612_BIN1, Pins::TB6612_BIN2, PWMConfig::TT_R_CHANNEL);
    }

    void stop() {
        ledcWrite(PWMConfig::TT_L_CHANNEL, 0);
        ledcWrite(PWMConfig::TT_R_CHANNEL, 0);
        digitalWrite(Pins::TB6612_AIN1, LOW);
        digitalWrite(Pins::TB6612_AIN2, LOW);
        digitalWrite(Pins::TB6612_BIN1, LOW);
        digitalWrite(Pins::TB6612_BIN2, LOW);
    }

private:
    void setSingleMotor(float speed, int in1, int in2, int pwm_channel) {
        speed = constrain(speed, -1.0f, 1.0f);
        const uint32_t pwm_val = static_cast<uint32_t>(fabs(speed) * PWMConfig::TT_MAX_PWM);

        if (speed > 0.02f) {
            digitalWrite(in1, HIGH);
            digitalWrite(in2, LOW);
            ledcWrite(pwm_channel, pwm_val);
        } else if (speed < -0.02f) {
            digitalWrite(in1, LOW);
            digitalWrite(in2, HIGH);
            ledcWrite(pwm_channel, pwm_val);
        } else {
            digitalWrite(in1, LOW);
            digitalWrite(in2, LOW);
            ledcWrite(pwm_channel, 0);
        }
    }
};

// ----------------------------------------------------------------------------
// Z-Axis Gyro Rate PID Stabilizer
// ----------------------------------------------------------------------------
class ReactionPIDMixer {
public:
    struct Gains {
        float Kp = 0.008f;
        float Ki = 0.0005f;
        float Kd = 0.0002f;
    } pid;

    void reset() {
        integral = 0.0f;
        last_error = 0.0f;
    }

    /**
     * Compute normalized reaction-wheel effort [-1.0, 1.0] from gyro Z-rate error.
     */
    float update(float target_yaw_rate_dps, float current_gyro_z_dps, float dt_sec) {
        if (dt_sec <= 0.0001f) dt_sec = 0.005f;

        const float error = target_yaw_rate_dps - current_gyro_z_dps;
        const float P = pid.Kp * error;

        integral = constrain(integral + error * dt_sec, -200.0f, 200.0f);
        const float I = pid.Ki * integral;

        const float D = pid.Kd * (error - last_error) / dt_sec;
        last_error = error;

        return constrain(P + I + D, -1.0f, 1.0f);
    }

private:
    float integral = 0.0f;
    float last_error = 0.0f;
};

} // namespace OrbisRover
