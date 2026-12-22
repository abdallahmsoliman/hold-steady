// g++ -std=c++11 -Wall -Wextra -Werror test_balance.cpp -o test_balance && ./test_balance
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include "../SelfBalancingRobot/balance.hpp"

static int checks = 0;
#define CHECK(x) do { ++checks; if (!(x)) { std::printf("FAILED line %d: %s\n", __LINE__, #x); std::exit(1); } } while (0)

// Same plant as balance.py: wheeled inverted pendulum with DC gear motors.
struct Plant {
  double x = 0, v = 0, th = 0, w = 0;
  void step(double pwm, double push, double h) {
    const double M = 0.35, m = 0.75, l = 0.09, J = 0.004, r = 0.0325, stall = 0.45, noload = 36.0, b = 0.5, g = 9.80665;
    const double F = 2 * stall * (pwm / 255 - v / r / noload) / r - b * v;
    const double c = std::cos(th), s = std::sin(th), a = J + m * l * l;
    const double R1 = F + m * l * s * w * w, R2 = m * g * l * s + push * l;
    const double det = (M + m) * a - m * m * l * l * c * c;
    v += h * (a * R1 - m * l * c * R2) / det;
    w += h * ((M + m) * R2 - m * l * c * R1) / det;
    x += h * v;
    th += h * w;
  }
};

const double DEG = 57.29577951;

int main() {
  using namespace balance;
  {  // filter follows gravity in the long run and the gyro in the short run
    ComplementaryFilter f;
    for (int i = 0; i < 2000; ++i) f.update(5, 0, 0.005f, 0.5f);
    CHECK(std::fabs(f.angle() - 5) < 0.01);
    f.reset(0);
    f.update(0, 100, 0.005f, 0.5f);
    CHECK(f.angle() > 0.49f);
  }
  {  // motors stay off until the robot is held upright
    Balancer b;
    b.begin(20);
    for (int i = 0; i < 400; ++i) CHECK(b.update(20, 0, 0.005f) == 0);
    CHECK(!b.running());
    b.begin(0);
    for (int i = 0; i < 120; ++i) b.update(0, 0, 0.005f);
    CHECK(b.running());
    CHECK(b.update(2, 50, 0.005f) > 0);      // leaning forward drives forward
    CHECK(b.update(NAN, 0, 0.005f) == 0);    // a bad reading stops the motors
    CHECK(!b.running());
  }
  {  // closed loop: recover from a push, stay close to the start
    Balancer b;
    Plant p;
    b.begin(0);
    double pwm = 0, worst = 0;
    std::srand(1);
    for (int i = 0; i < 2000; ++i) {
      const double noise = (std::rand() / (double)RAND_MAX - 0.5) * 2;
      pwm = b.update((float)(p.th * DEG + noise), (float)(p.w * DEG), 0.005f);
      const double t = i * 0.005, push = t > 3 && t < 3.1 ? 4 : 0;
      if (!b.running()) continue;            // held by hand until armed
      for (int k = 0; k < 10; ++k) p.step(pwm, push, 0.0005);
      if (t > 3) worst = std::fmax(worst, std::fabs(p.th * DEG));
    }
    CHECK(b.running());
    CHECK(worst > 0.5 && worst < 20);
    CHECK(std::fabs(p.th * DEG) < 2);
    CHECK(std::fabs(p.x) < 1.0);
    std::printf("push: largest lean %.1f deg, final lean %.2f deg, drift %.2f m\n", worst, p.th * DEG, p.x);
  }
  {  // a robot that has fallen stays off
    Balancer b;
    b.begin(0);
    for (int i = 0; i < 120; ++i) b.update(0, 0, 0.005f);
    float out = 1;
    for (int i = 0; i < 600; ++i) out = b.update(60, 0, 0.005f);
    CHECK(out == 0 && !b.running());
  }
  std::printf("OK, %d checks\n", checks);
}
