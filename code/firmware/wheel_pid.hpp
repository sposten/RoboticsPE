// PID with derivative on measurement, a derivative filter and clamping anti-windup.
// The same algorithm as controllers.PID in Python. No Arduino dependencies.
#pragma once
#include <algorithm>

class WheelPid {
 public:
  WheelPid(float kp, float ki, float kd, float dt, float limit, float tau_d = 0.0f)
      : kp_(kp), ki_(ki), kd_(kd), dt_(dt), limit_(limit), alpha_(dt / (tau_d + dt)) {}

  // target and measured in rad/s, feedforward and result in volts
  float update(float target, float measured, float feedforward = 0.0f) {
    const float error = target - measured;
    if (has_last_) d_ += alpha_ * ((measured - last_) / dt_ - d_);
    last_ = measured;
    has_last_ = true;
    const float base = feedforward + kp_ * error - kd_ * d_;
    const float trial = integral_ + ki_ * error * dt_;
    const float wanted = base + trial;
    if ((wanted <= limit_ && wanted >= -limit_) || error * trial < 0) integral_ = trial;
    return std::max(-limit_, std::min(limit_, base + integral_));
  }

  void reset() { integral_ = d_ = 0.0f; has_last_ = false; }

 private:
  float kp_, ki_, kd_, dt_, limit_, alpha_;
  float integral_ = 0.0f, d_ = 0.0f, last_ = 0.0f;
  bool has_last_ = false;
};
