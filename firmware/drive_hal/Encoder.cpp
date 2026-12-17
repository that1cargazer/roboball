#include "Encoder.h"

ESP32Encoder leftEncoder;
ESP32Encoder rightEncoder;

static void attachEncoderWithDirection(ESP32Encoder &encoder, int pinA, int pinB, int direction)
{
    if (direction >= 0)
    {
        encoder.attachFullQuad(pinA, pinB);
    }
    else
    {
        encoder.attachFullQuad(pinB, pinA);
    }
}

void encoderInit()
{
    // The Waveshare UGV01 board has board-side pull-ups for the encoder inputs.
    ESP32Encoder::useInternalWeakPullResistors = puType::none;

    attachEncoderWithDirection(leftEncoder, LEFT_ENCODER_A_PIN, LEFT_ENCODER_B_PIN, LEFT_ENCODER_DIRECTION);
    attachEncoderWithDirection(rightEncoder, RIGHT_ENCODER_A_PIN, RIGHT_ENCODER_B_PIN, RIGHT_ENCODER_DIRECTION);

    // Hardware glitch filter in APB clock cycles. 1023 is conservative for motor PWM noise.
    leftEncoder.setFilter(1023);
    rightEncoder.setFilter(1023);

    leftEncoder.clearCount();
    rightEncoder.clearCount();
}

void getEncoderSpeeds(double &leftRPM, double &rightRPM)
{
    long leftCountsCopy = leftEncoder.getCount();
    leftEncoder.clearCount();

    long rightCountsCopy = rightEncoder.getCount();
    rightEncoder.clearCount();

    leftRPM = (leftCountsCopy * 3000.0) / ENCODER_COUNTS_PER_REV;
    rightRPM = (rightCountsCopy * 3000.0) / ENCODER_COUNTS_PER_REV;
}

void resetEncoderCounts()
{
    leftEncoder.clearCount();
    rightEncoder.clearCount();
}