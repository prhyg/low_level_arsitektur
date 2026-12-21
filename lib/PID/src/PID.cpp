#include "PID.h"

PID::PID(float kp, float ki, float kd, float outMin, float outMax)
    : _kp(kp),
      _ki(ki),
      _kd(kd),
      _outMin(outMin),
      _outMax(outMax),
      _integralMin(outMin),
      _integralMax(outMax),
      _integral(0.0f),
      _lastError(0.0f),
      _lastOutput(0.0f),
      _hasLastError(false) {}

void PID::setTunings(float kp, float ki, float kd) {
  _kp = kp;
  _ki = ki;
  _kd = kd;
}

void PID::setOutputLimits(float minOut, float maxOut) {
  if (minOut > maxOut) {
    return;
  }

  _outMin = minOut;
  _outMax = maxOut;

  // Keep integral limits within the output range.
  if (_integralMin < _outMin) {
    _integralMin = _outMin;
  }
  if (_integralMax > _outMax) {
    _integralMax = _outMax;
  }

  _integral = clamp(_integral, _integralMin, _integralMax);
  _lastOutput = clamp(_lastOutput, _outMin, _outMax);
}

void PID::setIntegralLimits(float minIntegral, float maxIntegral) {
  if (minIntegral > maxIntegral) {
    return;
  }

  _integralMin = minIntegral;
  _integralMax = maxIntegral;
  _integral = clamp(_integral, _integralMin, _integralMax);
}

void PID::reset() {
  _integral = 0.0f;
  _lastError = 0.0f;
  _lastOutput = 0.0f;
  _hasLastError = false;
}

float PID::compute(float setpoint, float measurement, float dtSeconds) {
  return compute(setpoint - measurement, dtSeconds);
}

float PID::compute(float error, float dtSeconds) {
  if (dtSeconds <= 0.0f) {
    return _lastOutput;
  }

  const float proportional = _kp * error;

  _integral += _ki * error * dtSeconds;
  _integral = clamp(_integral, _integralMin, _integralMax);

  float derivative = 0.0f;
  if (_hasLastError) {
    derivative = _kd * (error - _lastError) / dtSeconds;
  }

  _lastError = error;
  _hasLastError = true;

  _lastOutput = clamp(proportional + _integral + derivative, _outMin, _outMax);
  return _lastOutput;
}

float PID::getKp() const { return _kp; }

float PID::getKi() const { return _ki; }

float PID::getKd() const { return _kd; }

float PID::getIntegral() const { return _integral; }

float PID::getLastError() const { return _lastError; }

float PID::getLastOutput() const { return _lastOutput; }

float PID::clamp(float value, float minVal, float maxVal) const {
  if (value < minVal) {
    return minVal;
  }
  if (value > maxVal) {
    return maxVal;
  }
  return value;
}
