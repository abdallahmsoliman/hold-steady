// Bench model of a cruise control: a DC motor with an encoder plays the car.
// Demonstrator only. Never connect this to a real vehicle.
#include <Arduino.h>
#include <util/atomic.h>
#include "cruise.hpp"

const uint8_t ENCODER = 2;                  // interrupt pin
const uint8_t MOTOR_PWM = 5, MOTOR_A = 7, MOTOR_B = 8;
const uint8_t PEDAL = A0;                   // potentiometer, the driver's throttle
const uint8_t PIN_POWER = 4, PIN_BRAKE = 3; // switch and button to ground
const uint8_t BUTTONS[] = {9, 10, 11, 12, A1};   // SET, RESUME, CANCEL, FASTER, SLOWER, to ground
const uint8_t COUNT = sizeof(BUTTONS);

const float PULSES_PER_REV = 220.0f;        // encoder pulses per output turn. Check your motor.
const float KMH_PER_RPM = 0.40f;            // scale so that full speed looks like about 130 km/h
const uint32_t LOOP_MS = 50;
const float DRIVE_CHECK = 0.35f;            // above this throttle the motor must be turning

volatile uint32_t pulses = 0;
void onPulse() { pulses++; }

cruise::Controller controller;
uint32_t lastMs = 0, lastPulses = 0, stillSince = 0;
float speed = 0.0f, throttle = 0.0f;
bool stable[COUNT], previous[COUNT];

// True once per press. A level must repeat in two 50 ms samples, which removes contact bounce.
bool pressed(uint8_t i) {
  const bool now = digitalRead(BUTTONS[i]) == LOW;
  const bool level = now == previous[i] ? now : stable[i];
  const bool edge = level && !stable[i];
  previous[i] = now;
  stable[i] = level;
  return edge;
}

void setup() {
  pinMode(MOTOR_PWM, OUTPUT);
  pinMode(MOTOR_A, OUTPUT);
  pinMode(MOTOR_B, OUTPUT);
  digitalWrite(MOTOR_A, HIGH);
  digitalWrite(MOTOR_B, LOW);
  analogWrite(MOTOR_PWM, 0);
  pinMode(ENCODER, INPUT_PULLUP);
  pinMode(PIN_POWER, INPUT_PULLUP);
  pinMode(PIN_BRAKE, INPUT_PULLUP);
  for (uint8_t pin : BUTTONS) pinMode(pin, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENCODER), onPulse, RISING);
  Serial.begin(115200);
  Serial.println(F("speed_kmh,target_kmh,throttle,state"));
  lastMs = millis();
}

void loop() {
  const uint32_t now = millis();
  if (now - lastMs < LOOP_MS) return;
  const float dt = (now - lastMs) * 1e-3f;
  lastMs = now;

  uint32_t count;
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { count = pulses; }
  const uint32_t delta = count - lastPulses;
  lastPulses = count;
  const float raw = delta / PULSES_PER_REV / dt * 60.0f * KMH_PER_RPM;
  speed += 0.4f * (raw - speed);
  if (delta > 0 || throttle < DRIVE_CHECK) stillSince = now;   // motor driven but no pulses: broken sensor

  cruise::Inputs in;
  in.speed = speed;
  in.speedValid = now - stillSince < 500;
  in.power = digitalRead(PIN_POWER) == LOW;
  in.brake = digitalRead(PIN_BRAKE) == LOW;
  in.set = pressed(0);
  in.resume = pressed(1);
  in.cancel = pressed(2);
  in.faster = pressed(3);
  in.slower = pressed(4);
  in.pedal = analogRead(PEDAL) / 1023.0f;
  throttle = controller.update(in, dt);
  analogWrite(MOTOR_PWM, (int)(throttle * 255.0f));

  static uint8_t tick = 0;
  if (++tick >= 4) {
    tick = 0;
    Serial.print(speed, 1);
    Serial.print(',');
    Serial.print(controller.target(), 1);
    Serial.print(',');
    Serial.print(throttle, 2);
    Serial.print(',');
    Serial.println((int)controller.state());
  }
}
