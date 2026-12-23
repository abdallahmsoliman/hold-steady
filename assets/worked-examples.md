# Worked examples

Each calculator run with its starting values. The app's **Export report** button writes the same kind of sheet for your own numbers.

## Balance tuner

![Balance tuner](balance-tuner.png)

Tune the controller on a simulated robot before touching the real one. A push arrives at half time.

### Inputs

| Input | Value |
|---|---|
| Kp | 28 PWM/deg |
| Ki | 120 PWM/(deg·s) |
| Kd | 1.1 PWM/(deg/s) |
| Kv, lean per average drive | 0.018 deg/PWM |
| Body mass | 0.75 kg |
| Centre of mass above axle | 90 mm |
| Wheel diameter | 65 mm |
| Stall torque per motor | 0.45 N·m |
| No-load speed | 344 rpm |
| Starting lean | 4 deg |
| Push for 0.1 s | 4 N |
| Accelerometer noise | 1 deg |
| Duration | 8 s |

### Calculation

| Quantity | Formula | Result |
|---|---|---|
| Largest lean | max \|θ\| | 4 deg |
| Largest lean after the push | second half of the run | 3.6072 deg |
| Distance from the start | x at the end | 0.80561 m |
| Largest motor command | 255 is full power | 167.85 |

### Checks

- **PASS** Stays up: balanced for the whole run
- **PASS** Settles: lean within 0.19° during the last second
- **PASS** Motors keep a reserve: at full power 0.0 % of the time

### Assumptions and notes

- Rigid body, no wheel slip, no gear backlash. Use the gains as a starting point and tune the real robot with the wheels lifted first.

Reference: Lagrangian model of a wheeled inverted pendulum.

## Find the gains

![Find the gains](find-the-gains.png)

Type the size of your robot, and get gains that hold it. They are tested in the simulator at once.

### Inputs

| Input | Value |
|---|---|
| Body mass | 0.75 kg |
| Centre of mass above axle | 90 mm |
| Wheel diameter | 65 mm |
| Stall torque per motor | 0.45 N·m |
| No-load speed | 344 rpm |
| Quiet motors, 1 is normal | 1  |
| Starting lean | 4 deg |
| Push for 0.1 s | 4 N |

### Calculation

| Quantity | Formula | Result |
|---|---|---|
| Kp | from the LQR gains | 33.09 PWM/deg |
| Ki | 4·Kp | 132.36 PWM/(deg·s) |
| Kd | from the LQR gains | 2.6282 PWM/(deg/s) |
| Kv | from the LQR gains | 0.072361 deg/PWM |
| Without control it falls | time to grow 2.7 times | 0.11607 s |
| Largest lean | max \|θ\| | 7.9258 deg |
| Largest lean after the push | second half of the run | 7.9258 deg |
| Distance from the start | x at the end | 0.20013 m |
| Largest motor command | 255 is full power | 177.11 |

### Checks

- **PASS** Stays up: balanced for the whole run
- **PASS** Settles: lean within 0.67° during the last second
- **PASS** Motors keep a reserve: at full power 0.0 % of the time

### Assumptions and notes

- Copy these gains to the Balance tuner or to the Arduino code.
- Linear quadratic regulator, solved with SciPy, for the same model as the simulator. The integral part is a rule of thumb.
- Rigid body, no wheel slip, no gear backlash. Use the gains as a starting point and tune the real robot with the wheels lifted first.

Reference: Linear quadratic regulator on a wheeled inverted pendulum.

## Cruise tuner

![Cruise tuner](cruise-tuner.png)

Change the target speed, drive over a hill and tune the controller.

### Inputs

| Input | Value |
|---|---|
| Kp | 0.06 1/(km/h) |
| Ki | 0.012 1/(km/h·s) |
| Starting speed | 80 km/h |
| Target speed | 100 km/h |
| Hill grade | 5 % |
| Mass | 1400 kg |
| Drag area C_d·A | 0.65 m² |
| Rolling resistance | 0.011  |
| Engine power | 85 kW |
| Duration | 120 s |

### Calculation

| Quantity | Formula | Result |
|---|---|---|
| Power to hold the target, flat road | (½ρC_dA·v² + C_rr·m·g)·v | 12.554 kW |
| Power to hold the target, on the hill | add m·g·sin θ | 31.594 kW |
| Largest overshoot | max(v) − max(start, target) | 2.6953 km/h |
| Largest error on the hill | \|target − v\| | 2.6041 km/h |
| Final speed |  | 100 km/h |

### Checks

- **PASS** Enough power for the hill: 32 kW needed, 85 kW available
- **PASS** Hill error below 5 km/h: 2.6 km/h
- **PASS** Returns to the target: 100.0 km/h against 100 km/h

### Assumptions and notes

- No gears and no braking: on a steep descent the car can run faster than the target, as a basic cruise control would.

Reference: Longitudinal vehicle dynamics with a PI controller.
