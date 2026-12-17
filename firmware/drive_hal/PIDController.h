#ifndef PID_CONTROLLER_H
#define PID_CONTROLLER_H

#include <Arduino.h>

class PIDController {
public:
    // Constructor
    PIDController(double kp, double ki, double kd, double sampleTimeSec = 0.02);

    // Compute PID output
    double compute(double setpoint, double input);

    // Setters
    void setGains(double kp, double ki, double kd);
    void setOutputLimits(double minOut, double maxOut);
    void setIntegralLimit(double limit);
    void setDerivativeFilter(double alpha);
    
    // Reset state variables
    void reset();

private:
    double _kp;
    double _ki;
    double _kd;
    
    double _sampleTime; // in seconds
    
    double _integral;
    double _prevInput;
    double _filteredDeriv;
    
    double _minOut;
    double _maxOut;
    double _maxIntegral;
    
    double _alpha; // Low-pass filter coefficient for derivative (0 = no filter, 1 = maximum filtering)
};

#endif // PID_CONTROLLER_H
