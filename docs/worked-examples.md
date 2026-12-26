# Worked examples

Each calculator run with its starting values. The app's **Export report** button writes the same kind of sheet for your own numbers.

## Balance tuner

![Balance tuner](../assets/balance-tuner.png)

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

![Find the gains](../assets/find-the-gains.png)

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

## Robot against simulator

![Robot against simulator](../assets/robot-against-simulator.png)

Paste the log of your real robot. See how fast it came back after a push, and how close the simulator was.

### Inputs

| Input | Value |
|---|---|
| Text of the serial monitor | ms,angle_deg,pwm,running<br>0,2.00,57,1<br>40,1.06,14,1<br>80,0.35,9,1<br>120,-0.04,6,1<br>160,-0.24,4,1<br>200,-0.33,3,1<br>240,-0.35,2,1<br>280,-0.35,1,1<br>320,-0.35,-0,1<br>360,-0.32,-0,1<br>400,-0.30,-1,1<br>440,-0.25,-1,1<br>480,-0.21,-1,1<br>520,-0.17,-1,1<br>560,-0.15,-1,1<br>600,-0.14,-1,1<br>640,-0.09,-1,1<br>680,-0.09,-1,1<br>720,-0.07,-1,1<br>760,-0.02,0,1<br>800,-0.02,-0,1<br>840,0.02,1,1<br>880,0.02,1,1<br>920,0.07,2,1<br>960,0.05,2,1<br>1000,0.04,2,1<br>1040,0.01,2,1<br>1080,0.08,4,1<br>1120,0.07,4,1<br>1160,0.07,4,1<br>1200,0.04,3,1<br>1240,0.04,3,1<br>1280,-0.03,3,1<br>1320,-0.03,2,1<br>1360,-0.05,3,1<br>1400,-0.05,3,1<br>1440,-0.06,2,1<br>1480,-0.11,1,1<br>1520,-0.09,2,1<br>1560,-0.04,2,1<br>1600,-0.03,3,1<br>1640,-0.09,2,1<br>1680,-0.07,2,1<br>1720,-0.06,2,1<br>1760,-0.11,1,1<br>1800,-0.06,3,1<br>1840,-0.01,3,1<br>1880,0.01,4,1<br>1920,0.00,3,1<br>1960,-0.00,4,1<br>2000,0.00,4,1<br>2040,-0.01,4,1<br>2080,0.01,5,1<br>2120,0.03,5,1<br>2160,0.07,6,1<br>2200,0.02,6,1<br>2240,0.01,6,1<br>2280,-0.04,5,1<br>2320,-0.06,5,1<br>2360,-0.06,6,1<br>2400,-0.08,5,1<br>2440,-0.07,6,1<br>2480,-0.06,6,1<br>2520,-0.10,5,1<br>2560,-0.09,5,1<br>2600,-0.06,5,1<br>2640,-0.08,6,1<br>2680,-0.09,5,1<br>2720,-0.07,6,1<br>2760,-0.08,6,1<br>2800,-0.07,6,1<br>2840,-0.08,5,1<br>2880,-0.12,4,1<br>2920,-0.13,4,1<br>2960,-0.13,4,1<br>3000,-0.14,3,1<br>3040,1.03,81,1<br>3080,2.43,132,1<br>3120,3.12,134,1<br>3160,2.75,136,1<br>3200,2.19,139,1<br>3240,1.58,140,1<br>3280,0.99,140,1<br>3320,0.39,138,1<br>3360,-0.15,136,1<br>3400,-0.60,134,1<br>3440,-0.95,131,1<br>3480,-1.34,126,1<br>3520,-1.55,125,1<br>3560,-1.84,119,1<br>3600,-2.05,115,1<br>3640,-2.20,112,1<br>3680,-2.34,107,1<br>3720,-2.45,103,1<br>3760,-2.48,99,1<br>3800,-2.48,95,1<br>3840,-2.53,91,1<br>3880,-2.56,87,1<br>3920,-2.55,82,1<br>3960,-2.55,78,1<br>4000,-2.54,74,1<br>4040,-2.56,69,1<br>4080,-2.46,66,1<br>4120,-2.39,63,1<br>4160,-2.34,59,1<br>4200,-2.28,56,1<br>4240,-2.21,52,1<br>4280,-2.14,49,1<br>4320,-2.05,46,1<br>4360,-1.97,43,1<br>4400,-1.93,40,1<br>4440,-1.84,38,1<br>4480,-1.75,35,1<br>4520,-1.66,33,1<br>4560,-1.60,30,1<br>4600,-1.52,28,1<br>4640,-1.45,26,1<br>4680,-1.36,24,1<br>4720,-1.29,23,1<br>4760,-1.22,21,1<br>4800,-1.20,19,1<br>4840,-1.12,17,1<br>4880,-1.07,15,1<br>4920,-0.97,15,1<br>4960,-0.90,13,1<br>5000,-0.87,11,1<br>5040,-0.84,11,1<br>5080,-0.79,9,1<br>5120,-0.75,8,1<br>5160,-0.70,6,1<br>5200,-0.66,5,1<br>5240,-0.62,4,1<br>5280,-0.52,4,1<br>5320,-0.52,2,1<br>5360,-0.53,1,1<br>5400,-0.45,1,1<br>5440,-0.43,-0,1<br>5480,-0.38,-1,1<br>5520,-0.37,-2,1<br>5560,-0.32,-1,1<br>5600,-0.28,-2,1<br>5640,-0.25,-3,1<br>5680,-0.19,-2,1<br>5720,-0.15,-2,1<br>5760,-0.11,-3,1<br>5800,-0.12,-3,1<br>5840,-0.09,-3,1<br>5880,-0.09,-3,1<br>5920,-0.06,-3,1<br>5960,-0.01,-2,1  |
| Time of the push in the log | 3 s |
| Push for 0.1 s | 4 N |
| Kp | 28 PWM/deg |
| Ki | 120 PWM/(deg·s) |
| Kd | 1.1 PWM/(deg/s) |
| Kv, lean per average drive | 0.018 deg/PWM |
| Body mass | 0.75 kg |
| Centre of mass above axle | 90 mm |
| Wheel diameter | 65 mm |
| Stall torque per motor | 0.45 N·m |
| No-load speed | 344 rpm |

### Calculation

| Quantity | Formula | Result |
|---|---|---|
| Length of the log | lines while it balances | 6.0 s, 150 |
| Time between two lines | middle value | 40 ms |
| Average lean before the push | the trim should make this 0 | -0.023867 deg |
| Largest lean after the push: robot | max \|θ\| | 3.12 deg |
| Largest lean after the push: simulator | max \|θ\| | 3.6203 deg |
| Back within 2°: robot | and it stays there | 1.36 s |
| Back within 2°: simulator | and it stays there | 1.51 s |
| Average difference | root mean square | 0.17169 deg |

### Checks

- **PASS** Robot comes back after the push: within 2° after 1.36 s
- **PASS** Simulator is close to the robot: average difference 0.17°; the limit is 1.5°
- **PASS** Motors keep a reserve: at full power 0.0 % of the time
- **PASS** No lines are missing: the longest pause is 40 ms

### Assumptions and notes

- This log is an example made with the simulator for a slightly heavier robot. It is not from a real robot. Paste your own.
- When both lines are far apart, measure the mass, the height and the motors again before you change the gains.

Reference: Lagrangian model of a wheeled inverted pendulum.

## Cruise tuner

![Cruise tuner](../assets/cruise-tuner.png)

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
