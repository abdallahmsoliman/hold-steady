// Two-wheel balancing robot: Arduino Uno or Nano, MPU6050, L298N, two DC gear motors.
// Wiring and first-start steps are in the README. Lift the wheels for the first test.
#include <Arduino.h>
#include <Wire.h>
#include "balance.hpp"

const uint8_t MPU = 0x68;
const uint8_t ENA = 5, IN1 = 7, IN2 = 8;    // left motor
const uint8_t ENB = 6, IN3 = 9, IN4 = 10;   // right motor
const uint32_t LOOP_US = 5000;              // 200 Hz
const int DEADBAND = 18;                    // PWM where the motors just start to turn. Measure yours.
const float GYRO_LSB = 65.5f;               // counts per deg/s at +-500 deg/s

balance::Balancer robot;
float gyroBias = 0.0f;
uint32_t lastUs = 0;
uint8_t failures = 0;

bool writeReg(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(MPU);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

int16_t readWord() {
  const uint8_t high = Wire.read();
  const uint8_t low = Wire.read();
  return (int16_t)((uint16_t)high << 8 | low);
}

// Sensor X points forward, Z points up. Forward lean is positive.
bool readImu(float& accelAngle, float& rate) {
  Wire.beginTransmission(MPU);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU, (uint8_t)14) != 14) return false;
  const int16_t ax = readWord();
  readWord();                               // ay
  const int16_t az = readWord();
  readWord();                               // temperature
  readWord();                               // gx
  const int16_t gy = readWord();
  readWord();                               // gz
  accelAngle = atan2(-(float)ax, (float)az) * 57.2958f;
  rate = gy / GYRO_LSB - gyroBias;
  return true;
}

void motor(uint8_t en, uint8_t a, uint8_t b, float command) {
  int pwm = (int)fabs(command);
  if (pwm > 0) pwm = min(255, DEADBAND + (int)((long)pwm * (255 - DEADBAND) / 255));
  digitalWrite(a, command > 0);
  digitalWrite(b, command < 0);
  analogWrite(en, pwm);
}

void drive(float command) {
  motor(ENA, IN1, IN2, command);
  motor(ENB, IN3, IN4, command);
}

// Tuning over serial, for example "p28", "i120", "d1.1", "v0.018" or "t-0.5".
void readTuning() {
  static char line[16];
  static uint8_t n = 0;
  while (Serial.available()) {
    const char c = Serial.read();
    if (c != '\n' && c != '\r') {
      if (n < sizeof(line) - 1) line[n++] = c;
      continue;
    }
    line[n] = '\0';
    if (n > 1) {
      const float value = atof(line + 1);
      balance::Settings& s = robot.settings();
      switch (line[0]) {
        case 'p': s.kp = value; break;
        case 'i': s.ki = value; break;
        case 'd': s.kd = value; break;
        case 'v': s.kv = value; break;
        case 't': s.trim = value; break;
      }
    }
    n = 0;
  }
}

void setup() {
  const uint8_t outputs[] = {ENA, IN1, IN2, ENB, IN3, IN4, LED_BUILTIN};
  for (uint8_t pin : outputs) pinMode(pin, OUTPUT);
  drive(0);
  Serial.begin(115200);
  Wire.begin();
  Wire.setClock(400000);
  Wire.setWireTimeout(3000, true);
  // Wake up, 44 Hz low-pass, gyro +-500 deg/s, accelerometer +-2 g.
  while (!(writeReg(0x6B, 0x01) && writeReg(0x1A, 0x03) && writeReg(0x1B, 0x08) && writeReg(0x1C, 0x00))) {
    Serial.println(F("MPU6050 not found. Check SDA, SCL and power."));
    delay(1000);
  }
  Serial.println(F("Keep the robot still: measuring gyro bias"));
  delay(500);
  float sum = 0.0f, angle = 0.0f, rate = 0.0f;
  int good = 0;
  while (good < 500) {
    if (readImu(angle, rate)) {
      sum += rate;
      good++;
    }
    delay(2);
  }
  gyroBias = sum / good;
  robot.begin(angle);
  Serial.println(F("ms,angle_deg,pwm,running"));
  lastUs = micros();
}

void loop() {
  const uint32_t now = micros();
  if (now - lastUs < LOOP_US) return;
  const float dt = (now - lastUs) * 1e-6f;
  lastUs = now;

  float accelAngle, rate, command = 0.0f;
  if (readImu(accelAngle, rate)) {
    failures = 0;
    command = robot.update(accelAngle, rate, dt);
  } else if (++failures >= 3) {
    robot.stop();
  }
  if (failures == 0 || failures >= 3) drive(command);   // hold the last command for one or two missed reads
  digitalWrite(LED_BUILTIN, robot.running());

  readTuning();
  static uint8_t tick = 0;
  if (++tick >= 8 && Serial.availableForWrite() > 30) {   // 25 lines per second. Paste them into "Robot against simulator".
    tick = 0;
    Serial.print(millis());
    Serial.print(',');
    Serial.print(robot.angle(), 2);
    Serial.print(',');
    Serial.print((int)command);
    Serial.print(',');
    Serial.println(robot.running());
  }
}
