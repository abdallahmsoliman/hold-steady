// Balancing logic with no Arduino calls, so the same code runs on the robot and in PC tests.
#pragma once
#include <math.h>

namespace balance {

inline float clampf(float v, float lo, float hi) { return v < lo ? lo : v > hi ? hi : v; }

struct Settings {
  float kp = 28.0f;          // PWM per degree
  float ki = 120.0f;         // PWM per degree-second
  float kd = 1.1f;           // PWM per degree/second
  float kv = 0.018f;         // degrees of lean-back per PWM of average drive
  float trim = 0.0f;         // degrees, angle where the robot balances
  float filterTime = 0.5f;   // seconds, complementary filter
  float driveTime = 0.35f;   // seconds, average of the drive used as a speed estimate
  float maxLean = 6.0f;      // degrees, limit of the lean request
  float maxPwm = 255.0f;
  float fallAngle = 35.0f;   // degrees, motors stop beyond this
  float armAngle = 3.0f;     // degrees, robot must be held this upright to start
  float armTime = 0.5f;      // seconds held upright before the motors start
};

// Trust the gyro over short times and gravity over long times.
class ComplementaryFilter {
 public:
  void reset(float angle) { angle_ = angle; }
  float update(float accelAngle, float gyroRate, float dt, float tau) {
    const float a = tau / (tau + dt);
    angle_ = a * (angle_ + gyroRate * dt) + (1.0f - a) * accelAngle;
    return angle_;
  }
  float angle() const { return angle_; }

 private:
  float angle_ = 0.0f;
};

class Balancer {
 public:
  explicit Balancer(const Settings& s = Settings()) : s_(s) {}

  void begin(float accelAngle) {
    filter_.reset(accelAngle);
    stop();
  }

  // Angles in degrees, forward lean positive. Returns the motor command in PWM units.
  float update(float accelAngle, float gyroRate, float dt) {
    if (!(dt > 0.0f) || !isfinite(accelAngle) || !isfinite(gyroRate)) {
      stop();
      return 0.0f;
    }
    const float angle = filter_.update(accelAngle, gyroRate, dt, s_.filterTime) - s_.trim;
    if (!running_) {
      upright_ = fabsf(angle) < s_.armAngle ? upright_ + dt : 0.0f;
      if (upright_ < s_.armTime) return 0.0f;
      running_ = true;
    }
    if (fabsf(angle) > s_.fallAngle) {
      stop();
      return 0.0f;
    }
    // Outer loop: driving forward for a while asks for a lean backwards.
    const float target = clampf(-s_.kv * drive_, -s_.maxLean, s_.maxLean);
    const float error = angle - target;
    const float base = s_.kp * error + s_.kd * gyroRate;
    // Anti-windup: integrate only while that does not push further into saturation.
    const float next = integral_ + s_.ki * error * dt;
    const float raw = base + next;
    if (fabsf(raw) < s_.maxPwm || raw * error < 0.0f) integral_ = next;
    const float pwm = clampf(base + integral_, -s_.maxPwm, s_.maxPwm);
    drive_ += (pwm - drive_) * dt / (s_.driveTime + dt);
    return pwm;
  }

  void stop() {
    running_ = false;
    upright_ = integral_ = drive_ = 0.0f;
  }
  bool running() const { return running_; }
  float angle() const { return filter_.angle() - s_.trim; }
  Settings& settings() { return s_; }

 private:
  Settings s_;
  ComplementaryFilter filter_;
  bool running_ = false;
  float upright_ = 0.0f, integral_ = 0.0f, drive_ = 0.0f;
};

}  // namespace balance
