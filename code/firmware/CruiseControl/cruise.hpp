// Cruise-control logic with no Arduino calls, so the same code runs on the board and in PC tests.
#pragma once
#include <math.h>

namespace cruise {

inline float clampf(float v, float lo, float hi) { return v < lo ? lo : v > hi ? hi : v; }

enum class State : unsigned char { Off, Standby, Active };

struct Inputs {
  float speed = 0.0f;         // km/h
  bool speedValid = true;
  bool brake = false;
  bool power = true;          // main switch
  bool set = false;           // buttons: true for one update per press
  bool resume = false;
  bool cancel = false;
  bool faster = false;
  bool slower = false;
  float pedal = 0.0f;         // driver's throttle, 0 to 1
};

struct Settings {
  float kp = 0.06f;           // throttle per km/h
  float ki = 0.012f;          // throttle per km/h per second
  float minSpeed = 30.0f;     // km/h
  float maxSpeed = 130.0f;
  float step = 2.0f;          // km/h per press of faster or slower
  float ramp = 3.0f;          // km/h per second, how fast the target moves
};

class Controller {
 public:
  explicit Controller(const Settings& s = Settings()) : s_(s) {}

  // Returns the throttle, 0 to 1.
  float update(const Inputs& in, float dt) {
    const float pedal = clampf(isfinite(in.pedal) ? in.pedal : 0.0f, 0.0f, 1.0f);
    const bool sane = in.speedValid && isfinite(in.speed) && dt > 0.0f;
    if (!in.power) {
      state_ = State::Off;
      target_ = 0.0f;                                   // the stored speed is forgotten
      return in.brake ? 0.0f : pedal;
    }
    if (state_ == State::Off) state_ = State::Standby;

    // Safety first: these win over every button.
    if (in.brake || in.cancel || !sane) {
      state_ = State::Standby;
      return in.brake ? 0.0f : pedal;
    }
    const bool inRange = in.speed >= s_.minSpeed && in.speed <= s_.maxSpeed;
    if (state_ == State::Active && in.speed < s_.minSpeed - 5.0f) state_ = State::Standby;
    if (in.set && inRange) {
      target_ = in.speed;
      engage(in.speed, pedal);
    } else if (in.resume && state_ == State::Standby && target_ > 0.0f && inRange) {
      engage(in.speed, pedal);
    } else if (state_ == State::Active && in.faster != in.slower) {
      target_ = clampf(target_ + (in.faster ? s_.step : -s_.step), s_.minSpeed, s_.maxSpeed);
    }
    if (state_ != State::Active) return pedal;

    reference_ += clampf(target_ - reference_, -s_.ramp * dt, s_.ramp * dt);
    const float error = reference_ - in.speed;
    const float next = integral_ + s_.ki * error * dt;
    const float raw = s_.kp * error + next;
    // Anti-windup: stop integrating while the throttle is saturated in the same direction.
    if ((raw < 1.0f || error < 0.0f) && (raw > 0.0f || error > 0.0f)) integral_ = clampf(next, 0.0f, 1.0f);
    const float throttle = clampf(s_.kp * error + integral_, 0.0f, 1.0f);
    return throttle > pedal ? throttle : pedal;         // the driver can always add throttle
  }

  State state() const { return state_; }
  float target() const { return target_; }

 private:
  void engage(float speed, float pedal) {
    if (state_ != State::Active) integral_ = pedal;     // take over without a jerk
    reference_ = speed;
    state_ = State::Active;
  }
  Settings s_;
  State state_ = State::Off;
  float target_ = 0.0f, reference_ = 0.0f, integral_ = 0.0f;
};

}  // namespace cruise
