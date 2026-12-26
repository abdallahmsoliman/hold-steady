# Arduino setup

How to connect the robot and the cruise control model, and how to start the robot for the first time.

[Back to the main page](../README.md)

## Robot wiring

| Arduino Uno or Nano | Connects to |
|---|---|
| A4, A5 | MPU6050 SDA, SCL |
| D5, D7, D8 | L298N ENA, IN1, IN2 (left motor) |
| D6, D9, D10 | L298N ENB, IN3, IN4 (right motor) |
| GND | Common ground of battery, driver and sensor |

## Robot first start

1. Lift the wheels off the ground.
2. Open the serial monitor at 115200 baud and keep the robot still while it measures the gyro bias.
3. Lean the robot forward by hand. The angle must become positive. If not, turn the sensor or change the signs in `readImu`.
4. Hold it upright for half a second. When you lean it forward, both wheels must turn forward. If one does not, swap its motor wires.
5. Measure the PWM at which the wheels start to turn and set `DEADBAND`.
6. Put it on the ground and tune over serial: `p28`, `i120`, `d1.1`, `v0.018`, and `t-0.5` for the balance angle.

## Compare the robot with the simulator

1. Let the robot stand for a few seconds, and give it one small push.
2. Copy the lines of the serial monitor. They are the time in ms, the lean, the motor command, and 1 while it balances.
3. Paste them into **Robot against simulator** in the app, and write when the push came.

When the two lines are far apart, measure the mass, the height and the motors again before you change the gains.

## Cruise bench wiring

| Arduino Uno | Connects to |
|---|---|
| D2 | Encoder channel A |
| D5, D7, D8 | Motor driver enable, IN1, IN2 |
| A0 | Potentiometer, the driver's pedal |
| D4 | Main switch to ground |
| D3 | Brake button to ground |
| D9, D10, D11, D12, A1 | SET, RESUME, CANCEL, FASTER, SLOWER, to ground |

Set `PULSES_PER_REV` for your encoder.
