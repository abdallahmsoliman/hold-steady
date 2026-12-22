// g++ -std=c++11 -Wall -Wextra -Werror test_cruise.cpp -o test_cruise && ./test_cruise
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include "../CruiseControl/cruise.hpp"

using namespace cruise;
static int checks = 0;
#define CHECK(x) do { ++checks; if (!(x)) { std::printf("FAILED line %d: %s\n", __LINE__, #x); std::exit(1); } } while (0)

const float DT = 0.05f;

struct Car {                                  // same model as cruise.py
  double v = 25, force = 0;                   // m/s, N
  void step(double throttle, double grade) {
    const double want = throttle * std::min(4500.0, 85e3 / std::max(v, 1.0));
    force += (want - force) * DT / 0.4;
    v += DT * (force - 0.5 * 1.2 * 0.65 * v * v - 1400 * 9.80665 * (0.011 + grade)) / 1400;
    if (v < 0) v = 0;
  }
};

Inputs at(float speed) { Inputs in; in.speed = speed; return in; }

Controller active(float speed) {
  Controller c;
  Inputs in = at(speed);
  in.set = true;
  c.update(in, DT);
  CHECK(c.state() == State::Active);
  return c;
}

int main() {
  {  // it refuses to engage below the minimum speed, or to resume with nothing stored
    Controller c;
    Inputs in = at(20);
    in.set = true;
    c.update(in, DT);
    CHECK(c.state() == State::Standby);
    in = at(80);
    in.resume = true;
    c.update(in, DT);
    CHECK(c.state() == State::Standby);
  }
  {  // brake wins over every button in the same instant, then resume restores the speed
    Controller c = active(90);
    Inputs in = at(90);
    in.brake = in.set = in.resume = in.faster = true;
    in.pedal = 1;
    CHECK(c.update(in, DT) == 0);
    CHECK(c.state() == State::Standby);
    in = at(70);
    in.resume = true;
    c.update(in, DT);
    CHECK(c.state() == State::Active && c.target() == 90);
  }
  {  // cancel, sensor faults and NaN give the throttle back to the driver
    for (int k = 0; k < 3; ++k) {
      Controller c = active(90);
      Inputs in = at(k == 2 ? NAN : 80);
      in.cancel = k == 0;
      in.speedValid = k != 1;
      in.pedal = 0.2f;
      CHECK(c.update(in, DT) == 0.2f);
      CHECK(c.state() == State::Standby);
    }
  }
  {  // main switch off forgets the stored speed
    Controller c = active(90);
    Inputs in = at(90);
    in.power = false;
    c.update(in, DT);
    CHECK(c.state() == State::Off && c.target() == 0);
  }
  {  // the target stays inside its limits
    Controller c = active(128);
    Inputs in = at(128);
    in.faster = true;
    for (int i = 0; i < 10; ++i) c.update(in, DT);
    CHECK(c.target() == 130);
  }
  {  // closed loop on a 5 % hill
    Controller c;
    Car car;
    double low = 1e9, high = 0;
    for (int i = 0; i < 2400; ++i) {
      Inputs in = at((float)(car.v * 3.6));
      in.set = i == 0;
      in.pedal = i == 0 ? 0.15f : 0;
      const double t = i * DT;
      car.step(c.update(in, DT), t > 30 && t < 70 ? 0.05 : 0);
      if (t > 20) { low = std::min(low, car.v * 3.6); high = std::max(high, car.v * 3.6); }
    }
    std::printf("hill: speed stays between %.1f and %.1f km/h, target 90\n", low, high);
    CHECK(low > 85 && high < 95);
    CHECK(std::fabs(car.v * 3.6 - 90) < 0.5);
  }
  std::printf("OK, %d checks\n", checks);
}
