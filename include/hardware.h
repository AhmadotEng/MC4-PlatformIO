#pragma once

#include <Arduino.h>

namespace mc4 {
constexpr int portASda = 32;
constexpr int portAScl = 33;
constexpr int stackSda = 21;
constexpr int stackScl = 22;

constexpr int portBSignal = 26;
constexpr int portCSignal = 14;
constexpr int portCSecondSignal = 13;
// Port D is GPIO35/GPIO34. Both are input-only on this ESP32.

constexpr int leftMotor = 4;
constexpr int rightMotor = 3;
// After an individual wheel test, set each to 1 or -1 for chassis-forward.
constexpr int leftForward = 0;
constexpr int rightForward = 0;

constexpr uint8_t grayAddress = 0x6F;
constexpr size_t grayChannels = 6;

// Verified 6-way IR grayscale calibration (mode 2, B>W, after sensor onboard `ir learn gray`).
constexpr uint8_t irCalMode = 2;
constexpr uint8_t irWhiteRef[grayChannels] = {2, 0, 0, 1, 0, 2};
constexpr uint8_t irBlackRef[grayChannels] = {249, 252, 253, 251, 253, 249};
constexpr uint8_t irThreshold[grayChannels] = {125, 126, 126, 126, 126, 125};
constexpr uint8_t irDebounce[grayChannels] = {1, 1, 1, 1, 1, 1};

constexpr int servoTestMinUs = 1400;
constexpr int servoTestMaxUs = 1600;
constexpr int servo1Pin = portBSignal;  // Lower arm.
constexpr int servo2Pin = portCSignal;  // Upper gripper.
}  // namespace mc4
