// rover_drive.ino: the rover's Arduino (Mega 2560, or the Uno: the same pins on both).
// Wheel encoders in, motor PWM out, a line protocol to the Jetson over USB (rover/PROTOCOL.md).
// All of the logic is in rover_core.h; this file is only the hardware glue. Pin maps and wiring: ../README.md.
// Settings come from config.h, generated from rover/robot.toml (python3 rover/bridge/gen_config.py).
#include "config.h"
#include "rover_core.h"

#if defined(__AVR_ATmega2560__)
#define BOARD_NAME "mega"
#elif defined(__AVR_ATmega328P__)
#define BOARD_NAME "uno"
#else
#define BOARD_NAME "other"
#endif

// Encoders: channel A on an interrupt pin (2, 3 on both boards), channel B read for the direction.
const uint8_t ENC_L_A = 2, ENC_R_A = 3, ENC_L_B = 4, ENC_R_B = 5;
const uint8_t STOP_BUTTON = A0;  // a button to GND = stop; INPUT_PULLUP, so an unwired pin reads "not pressed"
const uint8_t LED = 13;          // on while the motors are driven; blinks fast on a fault or the stop button

#if DRIVER_TYPE == DRIVER_PWM_DIR  // one PWM + one direction pin per motor (Cytron MDD10A, ...)
const uint8_t L_PWM = 9, L_DIR = 7, R_PWM = 10, R_DIR = 8;
const uint8_t MOTOR_PINS[] = {L_PWM, L_DIR, R_PWM, R_DIR};
#elif DRIVER_TYPE == DRIVER_IN1_IN2_EN  // two direction pins + a PWM enable per motor (TB6612, L298N)
const uint8_t L_EN = 9, L_IN1 = 7, L_IN2 = 8, R_EN = 10, R_IN1 = 11, R_IN2 = 12;
const uint8_t MOTOR_PINS[] = {L_EN, L_IN1, L_IN2, R_EN, R_IN1, R_IN2};
#elif DRIVER_TYPE == DRIVER_TWO_PWM  // a PWM pin per direction (BTS7960, DRV8871)
const uint8_t L_FWD = 9, L_REV = 10, R_FWD = 6, R_REV = 11;
const uint8_t MOTOR_PINS[] = {L_FWD, L_REV, R_FWD, R_REV};
#else
#error "config.h: unknown DRIVER_TYPE"
#endif

volatile int32_t enc_l = 0, enc_r = 0;

void isr_left() {
  if (digitalRead(ENC_L_A) != digitalRead(ENC_L_B)) enc_l++;
  else enc_l--;
}

void isr_right() {
  if (digitalRead(ENC_R_A) != digitalRead(ENC_R_B)) enc_r++;
  else enc_r--;
}

void motor(uint8_t side, int16_t pwm) {
  const uint8_t duty = (uint8_t)(pwm >= 0 ? pwm : -pwm);
#if DRIVER_TYPE == DRIVER_PWM_DIR
  digitalWrite(side ? R_DIR : L_DIR, pwm >= 0 ? HIGH : LOW);
  analogWrite(side ? R_PWM : L_PWM, duty);
#elif DRIVER_TYPE == DRIVER_IN1_IN2_EN
  digitalWrite(side ? R_IN1 : L_IN1, pwm > 0 ? HIGH : LOW);
  digitalWrite(side ? R_IN2 : L_IN2, pwm < 0 ? HIGH : LOW);
  analogWrite(side ? R_EN : L_EN, duty);
#else
  analogWrite(side ? R_FWD : L_FWD, pwm > 0 ? duty : 0);
  analogWrite(side ? R_REV : L_REV, pwm < 0 ? duty : 0);
#endif
}

RoverCore core;

void emit(const char *text, uint8_t len) { Serial.write((const uint8_t *)text, len); }

void setup() {
  for (uint8_t i = 0; i < sizeof MOTOR_PINS; i++) {  // motors off before anything else
    digitalWrite(MOTOR_PINS[i], LOW);
    pinMode(MOTOR_PINS[i], OUTPUT);
  }
  pinMode(ENC_L_A, INPUT_PULLUP);
  pinMode(ENC_L_B, INPUT_PULLUP);
  pinMode(ENC_R_A, INPUT_PULLUP);
  pinMode(ENC_R_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENC_L_A), isr_left, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_R_A), isr_right, CHANGE);
  pinMode(STOP_BUTTON, INPUT_PULLUP);
  pinMode(LED, OUTPUT);
  Serial.begin(BAUD);
  core.begin(emit, BOARD_NAME, millis(), 0, 0);
}

const uint32_t PERIOD_US = 1000000UL / CONTROL_HZ;
uint32_t next_us = 0;

void loop() {
  while (Serial.available() > 0) core.feed((char)Serial.read(), millis());
  const uint32_t now = micros();
  if ((int32_t)(now - next_us) < 0) return;
  next_us += PERIOD_US;
  if ((int32_t)(now - next_us) > 0) next_us = now + PERIOD_US;  // fell behind: don't try to catch up
  noInterrupts();
  const int32_t l = enc_l, r = enc_r;
  interrupts();
  core.control(millis(), l, r, digitalRead(STOP_BUTTON) == LOW);
  motor(0, core.pwm(0));
  motor(1, core.pwm(1));
  digitalWrite(LED, (core.fault || core.stop_pressed) ? (millis() / 100) % 2 : core.moving());
}
