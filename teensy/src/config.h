#pragma once

#include <Arduino.h>

constexpr int PIN_STEP = 2;
constexpr int PIN_DIR = 3;
constexpr int PIN_EN = 4;
constexpr int MOTOR_DIR = 1;
constexpr float ENC1_DIR = 1.0f;
constexpr float ENC2_DIR = 1.0f;

constexpr float STEPS_PER_M = 200.0f * 8.0f / (30 * 0.002f);
constexpr float STEP_TICK_HZ = 100000.0f;
constexpr uint32_t LOOP_US = 1000;
constexpr float DT = LOOP_US * 1e-6f;
constexpr float VEL_FILTER = 0.2f;
constexpr int CALIBRATION_SAMPLES = 200;

constexpr float MAX_ACCEL = 30.0f;
constexpr float MAX_SPEED = 1.5f;
constexpr float TRACK_LIMIT_M = 0.45f;
constexpr uint32_t COMMAND_TIMEOUT_MS = 100;

constexpr uint8_t AS5600_ADDR = 0x36;
constexpr uint32_t I2C_HZ = 400000;
constexpr float COUNTS_TO_RAD = TWO_PI / 4096.0f;
