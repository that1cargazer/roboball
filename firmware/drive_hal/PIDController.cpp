#include "PIDController.h"

PIDController::PIDController(double kp, double ki, double kd, double sampleTimeSec)
    : _kp(kp), _ki(ki), _kd(kd), _sampleTime(sampleTimeSec),
      _integral(0.0), _prevInput(0.0), _filteredDeriv(0.0),
      _minOut(-255.0), _maxOut(255.0), _maxIntegral(255.0), _alpha(0.8) {}

double PIDController::compute(double setpoint, double input) {
    // If the target is speed 0, reset PID and output 0 to prevent creeping.
    if (setpoint == 0.0) {
        reset();
        return 0.0;
    }

    double error = setpoint - input;
    
    // Proportional term
    double pTerm = _kp * error;
    
    // Compute output without the new integration step to check saturation status
    double rawDeriv = -(input - _prevInput) / _sampleTime;
    _filteredDeriv = (_alpha * _filteredDeriv) + ((1.0 - _alpha) * rawDeriv);
    double dTerm = _kd * _filteredDeriv;

    double tempOutput = pTerm + (_ki * _integral) + dTerm;
    
    // Anti-windup conditional integration (clamping)
    bool saturated = (tempOutput >= _maxOut && error > 0) || (tempOutput <= _minOut && error < 0);
    if (!saturated)
    {
        _integral += error * _sampleTime;
        _integral = constrain(_integral, -_maxIntegral, _maxIntegral);
    }
    double iTerm = _ki * _integral;
    
    _prevInput = input;
    
    // Compute total output
    double output = pTerm + iTerm + dTerm;
    
    // Clamp output
    output = constrain(output, _minOut, _maxOut);
    
    return output;
}

void PIDController::setGains(double kp, double ki, double kd) {
    _kp = kp;
    _ki = ki;
    _kd = kd;
}

void PIDController::setOutputLimits(double minOut, double maxOut) {
    _minOut = minOut;
    _maxOut = maxOut;
}

void PIDController::setIntegralLimit(double limit) {
    _maxIntegral = limit;
}

void PIDController::setDerivativeFilter(double alpha) {
    _alpha = constrain(alpha, 0.0, 1.0);
}

void PIDController::reset() {
    _integral = 0.0;
    _prevInput = 0.0;
    _filteredDeriv = 0.0;
}
