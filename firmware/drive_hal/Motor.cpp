#include "Motor.h"

// Target and current PWM states
static int targetLeftPWM = 0;
static int targetRightPWM = 0;
static int currentLeftPWM = 0;
static int currentRightPWM = 0;

void motorInit()
{
    pinMode(AIN1, OUTPUT);
    pinMode(AIN2, OUTPUT);
    pinMode(BIN1, OUTPUT);
    pinMode(BIN2, OUTPUT);
    pinMode(PWMA, OUTPUT);
    pinMode(PWMB, OUTPUT);

    // Set up LEDC PWM channels
    ledcSetup(LEFT_CHANNEL, PWM_FREQ, PWM_RESOLUTION);
    ledcAttachPin(PWMA, LEFT_CHANNEL);

    ledcSetup(RIGHT_CHANNEL, PWM_FREQ, PWM_RESOLUTION);
    ledcAttachPin(PWMB, RIGHT_CHANNEL);

    stopMotors();
}

void setLeftMotorTarget(int pwm)
{
    targetLeftPWM = constrain(pwm, -255, 255);
}

void setRightMotorTarget(int pwm)
{
    targetRightPWM = constrain(pwm, -255, 255);
}

void stopMotors()
{
    targetLeftPWM = 0;
    targetRightPWM = 0;
    currentLeftPWM = 0;
    currentRightPWM = 0;

    ledcWrite(LEFT_CHANNEL, 0);
    ledcWrite(RIGHT_CHANNEL, 0);

    digitalWrite(AIN1, LOW);
    digitalWrite(AIN2, LOW);
    digitalWrite(BIN1, LOW);
    digitalWrite(BIN2, LOW);
}

static int applyDirection(int pwm, int direction)
{
    return direction >= 0 ? pwm : -pwm;
}

static void writeMotorPins(int pwm, int in1Pin, int in2Pin, int pwmChannel)
{
    if (pwm > 0)
    {
        digitalWrite(in1Pin, HIGH);
        digitalWrite(in2Pin, LOW);
        ledcWrite(pwmChannel, pwm);
    }
    else if (pwm < 0)
    {
        digitalWrite(in1Pin, LOW);
        digitalWrite(in2Pin, HIGH);
        ledcWrite(pwmChannel, -pwm);
    }
    else
    {
        digitalWrite(in1Pin, LOW);
        digitalWrite(in2Pin, LOW);
        ledcWrite(pwmChannel, 0);
    }
}

void updateMotors()
{
    currentLeftPWM = targetLeftPWM;
    currentRightPWM = targetRightPWM;

    int physicalLeftPWM = applyDirection(currentLeftPWM, LEFT_MOTOR_DIRECTION);
    int physicalRightPWM = applyDirection(currentRightPWM, RIGHT_MOTOR_DIRECTION);

    writeMotorPins(physicalLeftPWM, AIN1, AIN2, LEFT_CHANNEL);
    writeMotorPins(physicalRightPWM, BIN1, BIN2, RIGHT_CHANNEL);
}

int getCurrentLeftPWM()
{
    return currentLeftPWM;
}

int getCurrentRightPWM()
{
    return currentRightPWM;
}

static bool sCurveEnabled = false;

void setSCurveEnabled(bool enabled)
{
    sCurveEnabled = enabled;
}

bool getSCurveEnabled()
{
    return sCurveEnabled;
}