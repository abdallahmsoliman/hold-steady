# Hold Steady

[![Tests](https://github.com/EdroSoli/hold-steady/actions/workflows/tests.yml/badge.svg)](https://github.com/EdroSoli/hold-steady/actions/workflows/tests.yml)

**For makers who want to test a controller before the robot falls over.**

![The home screen of Hold Steady with its two tuners](assets/home.png)

**Status:** Simulated, not yet on hardware.

**Built with:** C++, Arduino, Python, PySide6, Matplotlib

**My role:** This is my own project. I had the idea, designed it, built it and tested it.

Two Arduino controllers, each with its own simulator. One keeps a two-wheeled robot standing. The other keeps a car at its speed, up and down the hill.

## What you can do

- Push the robot and see if it stays up
- Drive the car over a hill and see if it keeps its speed
- Change the controller and see the result at once
- Use the same code on an Arduino

## Start it

You need Python 3.12 or newer. On Windows:

```
git clone https://github.com/EdroSoli/hold-steady.git
cd hold-steady/code
python -m venv .venv
.venv\Scripts\activate
pip install -r requirements.txt
python app.py
```

## The tools

| Tool | Use it to |
|---|---|
| [Balance tuner](assets/worked-examples.md#balance-tuner) | Tune the controller on a simulated robot before touching the real one. A push arrives at half time. |
| [Cruise tuner](assets/worked-examples.md#cruise-tuner) | Change the target speed, drive over a hill and tune the controller. |

## How I checked it

All C++ and Python tests pass, and the code builds for Arduino Uno. In the simulator the robot recovers from a push, and the car stays within 3 km/h of its speed on a 5 % hill.

To run the tests yourself:

```
pytest
```

## What is missing

It has not run on a real robot yet. The cruise controller is only a model for the desk, and must never be connected to a real car.

<details>
<summary><b>More details</b></summary>

### How it works

- The robot joins gyro and accelerometer into one lean angle, and a PID loop at 200 Hz holds it.
- The robot motors only start once it is held upright, and stop when it falls or the sensor fails.
- The cruise controller uses a PI loop with anti-windup, and the brake wins over everything.
- A lost speed signal hands the throttle back to the driver.
- The simulators include motor limits, sensor noise, a push, air drag, hills and limited engine power.

### Use it on an Arduino

The wiring and the first start are in [Arduino setup](assets/arduino-setup.md).

### Tests in detail

In simulation the robot recovers from a push and tolerates changes in mass, height and noise. On a 5 % hill the car stays within 3 km/h of a 90 km/h target. Tests also cover the brake, a sensor fault and an engine that is too weak for the hill.

The controllers have their own C++ tests:

```
cd firmware/tests
g++ -std=c++11 -Wall -Wextra -Werror test_balance.cpp -o test_balance && ./test_balance
g++ -std=c++11 -Wall -Wextra -Werror test_cruise.cpp -o test_cruise && ./test_cruise
```

### Limits in detail

Neither controller has run on real hardware. Gains, dead band and sensor direction must be checked on the robot. The cruise controller is a bench model and must never be connected to a real vehicle.

### Files

| Path | Contents |
|---|---|
| `code/firmware/SelfBalancingRobot/` | robot firmware, with the controller in `balance.hpp` |
| `code/firmware/CruiseControl/` | bench model firmware, with the controller in `cruise.hpp` |
| `code/firmware/tests/` | C++ tests for both controllers |
| `code/balance.py` | robot model and tuner |
| `code/cruise.py` | car model and tuner |
| `code/calcsheet/` | shared inputs, checks, reports and window |
| `code/tests/` | Python tests |
| `assets/` | screenshots and worked examples |

### References

- Lagrangian model of a wheeled inverted pendulum
- Longitudinal vehicle dynamics with a PI controller

</details>

## License

MIT, see [LICENSE](LICENSE).

Made by [Abdallah Soliman](https://edrosoli.github.io/) · [LinkedIn](https://www.linkedin.com/in/abdallah392)
