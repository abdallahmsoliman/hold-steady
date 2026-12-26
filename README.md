# Hold Steady

[![Tests](https://github.com/abdallahmsoliman/hold-steady/actions/workflows/tests.yml/badge.svg)](https://github.com/abdallahmsoliman/hold-steady/actions/workflows/tests.yml)

**For makers who want to test a controller before the robot falls over.**

![The home screen of Hold Steady with its four tools](assets/home.png)

**Status:** Simulated, not yet on hardware.

**Built with:** C++, Arduino, Python, PySide6, Matplotlib

**My role:** This is my own project. I had the idea, designed it, built it and tested it.

Two Arduino controllers, each with its own simulator. One keeps a two-wheeled robot standing. The other keeps a car at its speed, up and down the hill.

## What you can do

- Push the robot and see if it stays up
- Drive the car over a hill and see if it keeps its speed
- Change the controller and see the result at once
- Type the size of your robot, and get the numbers for its controller
- Use the same code on an Arduino
- Paste the log of a real robot, and compare it with the simulator
- See why the robot fell
- Use it in English or in Arabic

## Start it

You need Python 3.12 or newer. On Windows:

```
git clone https://github.com/abdallahmsoliman/hold-steady.git
cd hold-steady/code
python -m venv .venv
.venv\Scripts\activate
pip install -r requirements.txt
python app.py
```

## The tools

| Tool | Use it to |
|---|---|
| [Balance tuner](docs/worked-examples.md#balance-tuner) | Tune the controller on a simulated robot before touching the real one. A push arrives at half time. |
| [Find the gains](docs/worked-examples.md#find-the-gains) | Type the size of your robot, and get gains that hold it. They are tested in the simulator at once. |
| [Robot against simulator](docs/worked-examples.md#robot-against-simulator) | Paste the log of your real robot. See how fast it came back after a push, and how close the simulator was. |
| [Cruise tuner](docs/worked-examples.md#cruise-tuner) | Change the target speed, drive over a hill and tune the controller. |

## In this repository

| Folder | What is inside |
|---|---|
| [code](code/) | The app |
| [code/firmware](code/firmware/) | The Arduino code for the robot and the cruise control |
| [tests](tests/) | The automatic tests |
| [docs](docs/) | Worked examples and the Arduino setup |
| [assets](assets/) | The pictures |

## Built on

This project stands on open source work. Thank you to the people who made it.

- [SciPy](https://github.com/scipy/scipy) (BSD licence): solves the equation behind the automatic gains (LQR).
- [Matplotlib](https://github.com/matplotlib/matplotlib): the pictures.

The idea, the design and the rest of the code are mine.

## How I checked it

All C++ and Python tests pass, and the code builds for Arduino Uno. In the simulator the robot recovers from a push, and the car stays within 3 km/h of its speed on a 5 % hill.

To run the tests yourself, go back to the main folder:

```
cd ..
pytest tests
```

## What is missing

It has not run on a real robot yet. The log in the app is an example from the simulator. The cruise controller is only a model for the desk, and must never be connected to a real car.

<details>
<summary><b>More details</b></summary>

### How it works

- The robot joins gyro and accelerometer into one lean angle, and a PID loop at 200 Hz holds it.
- The automatic gains come from a linear quadratic regulator (LQR). Its model is measured from the simulator itself, so both agree.
- The robot sends its lean and motor command 25 times a second. The app puts this log on top of the simulated run, and measures the difference.
- The robot motors only start once it is held upright, and stop when it falls or the sensor fails.
- The cruise controller uses a PI loop with anti-windup, and the brake wins over everything.
- A lost speed signal hands the throttle back to the driver.
- The simulators include motor limits, sensor noise, a push, air drag, hills and limited engine power.

### Use it on an Arduino

The wiring and the first start are in [Arduino setup](docs/arduino-setup.md).

### Tests in detail

In simulation the robot recovers from a push and tolerates changes in mass, height and noise. On a 5 % hill the car stays within 3 km/h of a 90 km/h target. Tests also cover the brake, a sensor fault and an engine that is too weak for the hill.

The controllers have their own C++ tests:

```
cd code/firmware/tests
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
| `code/arabic.py` | the Arabic words |
| `code/calcsheet/` | shared inputs, checks, reports and window |
| `tests/` | Python tests |
| `docs/` | worked examples |
| `assets/` | screenshots |

### References

- Lagrangian model of a wheeled inverted pendulum
- Linear quadratic regulator
- Longitudinal vehicle dynamics with a PI controller

</details>

<div dir="rtl">

## بالعربية

متحكمان بالأردوينو، لكل منهما محاكٍ. أحدهما يبقي روبوتًا بعجلتين واقفًا، والآخر يحفظ سرعة السيارة صعودًا ونزولًا.

- ادفع الروبوت وانظر هل يبقى واقفًا
- قُد السيارة فوق تل وانظر هل تحفظ سرعتها
- غيّر المتحكم وشاهد النتيجة فورًا
- اكتب مقاسات روبوتك واحصل على أرقام متحكمه
- استخدم نفس الكود على أردوينو
- ألصق سجل روبوت حقيقي وقارنه بالمحاكي
- اعرف لماذا سقط الروبوت
- استخدمه بالإنجليزية أو بالعربية

</div>

## License

MIT, see [LICENSE](LICENSE).

Made by [Abdallah Soliman](https://abdallahmsoliman.github.io/) · [LinkedIn](https://www.linkedin.com/in/abdallah392)
