#include <Arduino.h>
#include <Wire.h>

#include "config.h"

enum State { STOPPED, RUNNING };

IntervalTimer stepTimer;
volatile float stepRate = 0;
volatile int32_t stepCount = 0;
float stepPhase = 0;
bool stepHigh = false;
int stepDir = 0;

State state = STOPPED;
bool encodersOk = false;
float offset1 = 0, offset2 = 0;
float th1 = PI, th2 = PI, w1 = 0, w2 = 0;
float x = 0, v = 0, accel = 0;
char line[32];
size_t lineLen = 0;
elapsedMicros sinceTick;
elapsedMillis sinceCommand;

void stepISR() {
  stepPhase += stepRate;
  if (stepHigh) {
    digitalWriteFast(PIN_STEP, LOW);
    stepHigh = false;
    return;
  }
  int dir = (stepPhase >= 1.0f) - (stepPhase <= -1.0f);
  if (dir == 0) return;
  if (dir != stepDir) {
    stepDir = dir;
    digitalWriteFast(PIN_DIR, dir * MOTOR_DIR > 0 ? HIGH : LOW);
    return;
  }
  stepPhase -= dir;
  stepCount += dir;
  digitalWriteFast(PIN_STEP, HIGH);
  stepHigh = true;
}

float wrap(float angle) {
  return remainderf(angle, TWO_PI);
}

bool setupEncoder(TwoWire &wire) {
  wire.begin();
  wire.setClock(I2C_HZ);
  wire.beginTransmission(AS5600_ADDR);
  wire.write(0x07);
  wire.write(0x03);
  wire.write(0x00);
  return wire.endTransmission() == 0;
}

bool readAngle(TwoWire &wire, float &angle) {
  wire.beginTransmission(AS5600_ADDR);
  wire.write(0x0C);
  if (wire.endTransmission(false) != 0) return false;
  if (wire.requestFrom(AS5600_ADDR, (uint8_t)2) != 2) return false;
  int high = wire.read();
  int low = wire.read();
  angle = (((high & 0x0F) << 8) | low) * COUNTS_TO_RAD;
  return true;
}

bool calibrate() {
  float first1, first2, r1, r2, sum1 = 0, sum2 = 0;
  if (!readAngle(Wire, first1) || !readAngle(Wire1, first2)) return false;
  for (int i = 0; i < CALIBRATION_SAMPLES; i++) {
    if (!readAngle(Wire, r1) || !readAngle(Wire1, r2)) return false;
    sum1 += wrap(r1 - first1);
    sum2 += wrap(r2 - first2);
    delay(2);
  }
  offset1 = first1 + sum1 / CALIBRATION_SAMPLES;
  offset2 = first2 + sum2 / CALIBRATION_SAMPLES;
  th1 = th2 = PI;
  w1 = w2 = 0;
  return true;
}

bool readPendulum() {
  float r1, r2;
  if (!readAngle(Wire, r1) || !readAngle(Wire1, r2)) return false;
  float a1 = ENC1_DIR * (r1 - offset1) + PI;
  float a2 = a1 + ENC2_DIR * (r2 - offset2);
  float d1 = wrap(a1 - th1);
  float d2 = wrap(a2 - th2);
  th1 += d1;
  th2 += d2;
  w1 += VEL_FILTER * (d1 / DT - w1);
  w2 += VEL_FILTER * (d2 / DT - w2);
  return true;
}

void setSpeed(float speed) {
  v = speed;
  stepRate = speed * STEPS_PER_M / STEP_TICK_HZ;
}

void stop(bool release) {
  setSpeed(0);
  accel = 0;
  state = STOPPED;
  if (release) digitalWriteFast(PIN_EN, HIGH);
}

void start() {
  if (state != STOPPED || !encodersOk || !calibrate()) return;
  noInterrupts();
  stepCount = 0;
  stepPhase = 0;
  interrupts();
  setSpeed(0);
  accel = 0;
  sinceCommand = 0;
  digitalWriteFast(PIN_EN, LOW);
  state = RUNNING;
}

void handleLine() {
  line[lineLen] = 0;
  lineLen = 0;
  if (line[0] == 'r') {
    start();
  } else if (line[0] == 's') {
    stop(true);
  } else if (line[0] != 0) {
    accel = constrain(atof(line), -MAX_ACCEL, MAX_ACCEL);
    sinceCommand = 0;
  }
}

void readSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') {
      handleLine();
    } else if (lineLen < sizeof(line) - 1) {
      line[lineLen++] = c;
    }
  }
}

void control() {
  bool ok = readPendulum();
  x = stepCount / STEPS_PER_M;
  if (state != RUNNING) return;
  if (!ok || fabsf(x) > TRACK_LIMIT_M || sinceCommand > COMMAND_TIMEOUT_MS) {
    stop(false);
    return;
  }
  setSpeed(constrain(v + accel * DT, -MAX_SPEED, MAX_SPEED));
}

void sendState() {
  if (Serial.availableForWrite() < 80) return;
  Serial.printf("%d,%.5f,%.5f,%.5f,%.4f,%.4f,%.4f\n", state, x, th1, th2, v, w1, w2);
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_STEP, OUTPUT);
  pinMode(PIN_DIR, OUTPUT);
  pinMode(PIN_EN, OUTPUT);
  digitalWriteFast(PIN_EN, HIGH);
  encodersOk = setupEncoder(Wire) && setupEncoder(Wire1);
  stepTimer.begin(stepISR, 1e6f / STEP_TICK_HZ);
  sinceTick = 0;
}

void loop() {
  readSerial();
  if (sinceTick < LOOP_US) return;
  sinceTick -= LOOP_US;
  control();
  sendState();
}
