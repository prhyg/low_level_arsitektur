#ifndef PID_H
#define PID_H

/**
 * @brief Simple PID controller for embedded use.
 *
 * Computes output from setpoint/measurement error using proportional,
 * integral, and derivative terms. Includes output clamping and basic
 * anti-windup (integral clamping).
 */
class PID {
public:
  PID(float kp = 0.0f, float ki = 0.0f, float kd = 0.0f,
      float outMin = -255.0f, float outMax = 255.0f);

  /** Set PID gains. */
  void setTunings(float kp, float ki, float kd);

  /** Set output limits. Also clamps the current integral term if needed. */
  void setOutputLimits(float minOut, float maxOut);

  /** Set limits for the integral accumulator (anti-windup). */
  void setIntegralLimits(float minIntegral, float maxIntegral);

  /** Reset internal state (integral and last error). */
  void reset();

  /**
   * Compute PID output from setpoint and measurement.
   * @param setpoint   Desired value.
   * @param measurement Current measured value.
   * @param dtSeconds  Elapsed time since last compute, in seconds. Must be > 0.
   * @return PID output clamped to [outMin, outMax].
   */
  float compute(float setpoint, float measurement, float dtSeconds);

  /**
   * Compute PID output from a precomputed error.
   * @param error      setpoint - measurement
   * @param dtSeconds  Elapsed time since last compute, in seconds. Must be > 0.
   * @return PID output clamped to [outMin, outMax].
   */
  float compute(float error, float dtSeconds);

  float getKp() const;
  float getKi() const;
  float getKd() const;
  float getIntegral() const;
  float getLastError() const;
  float getLastOutput() const;

private:
  float clamp(float value, float minVal, float maxVal) const;

  float _kp;
  float _ki;
  float _kd;

  float _outMin;
  float _outMax;

  float _integralMin;
  float _integralMax;

  float _integral;
  float _lastError;
  float _lastOutput;
  bool _hasLastError;
};

#endif // PID_H
