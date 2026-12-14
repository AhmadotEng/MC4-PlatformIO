#include <Arduino.h>
#include <Preferences.h>
#include <Wire.h>
#include <stdio.h>
#include <stdlib.h>

#include "hardware.h"

namespace {
constexpr uint8_t motorAddress = 0x24;
constexpr uint8_t pwmBase = 0x20;
constexpr uint8_t encoderBase = 0x30;
constexpr uint8_t motorModeBase = 0x50;
constexpr uint8_t motorVinRegister = 0xA0;
constexpr int testDutyLimit = 35;
constexpr uint32_t driveTestMs = 300;
constexpr uint32_t servoTestMs = 350;
constexpr uint32_t armWindowMs = 10000;
constexpr size_t channelCount = 4;
constexpr int servoPins[] = {mc4::servo1Pin, mc4::servo2Pin};

enum class Test { idle, drive, servo };
Test active = Test::idle;
uint32_t testEnds = 0;
uint32_t armEnds = 0;
uint32_t nextSample = 0;
bool armed = false;
bool streaming = false;
bool irStreaming = false;
bool calStreaming = false;
uint8_t motorStopMask = 0;
int servoChannel = -1;

struct IrCalibration {
    bool valid = false;
    uint8_t mode = 2;  // 2 = grayscale, 15 = photosensitive raw
    uint8_t whiteRef[mc4::grayChannels] = {};
    uint8_t blackRef[mc4::grayChannels] = {};
    uint8_t threshold[mc4::grayChannels] = {};
    bool blackHigher[mc4::grayChannels] = {};
    uint8_t debounce[mc4::grayChannels] = {1, 1, 1, 1, 1, 1};
};

Preferences prefs;
IrCalibration irCal;
bool hasWhiteCapture = false;
bool whiteGrayOk = false;
bool whiteRawOk = false;
uint8_t whiteGrayTmp[mc4::grayChannels] = {};
uint8_t whiteRawTmp[mc4::grayChannels] = {};
bool calStateInit = false;
bool calStableBlack[mc4::grayChannels] = {};
uint8_t calFlipStreak[mc4::grayChannels] = {};

void resetCalFilter() {
    calStateInit = false;
    memset(calStableBlack, 0, sizeof(calStableBlack));
    memset(calFlipStreak, 0, sizeof(calFlipStreak));
}

bool reached(uint32_t deadline) {
    return static_cast<int32_t>(millis() - deadline) >= 0;
}

bool present(TwoWire& bus, uint8_t address) {
    bus.beginTransmission(address);
    return bus.endTransmission() == 0;
}

bool readRegisters(TwoWire& bus, uint8_t address, uint8_t reg,
                   uint8_t* data, size_t length) {
    bus.beginTransmission(address);
    bus.write(reg);
    if (bus.endTransmission(false) != 0) return false;
    const size_t received = bus.requestFrom(address, length);
    for (size_t i = 0; i < received; ++i) data[i] = bus.read();
    return received == length;
}

bool writeRegister(uint8_t reg, uint8_t value) {
    Wire1.beginTransmission(motorAddress);
    Wire1.write(reg);
    Wire1.write(value);
    return Wire1.endTransmission() == 0;
}

bool readEncoder(size_t slot, int32_t& count) {
    uint8_t bytes[4];
    if (!readRegisters(Wire1, motorAddress, encoderBase + 4 * slot,
                       bytes, sizeof(bytes))) return false;
    const uint32_t raw = (uint32_t(bytes[0]) << 24) | (uint32_t(bytes[1]) << 16) |
                         (uint32_t(bytes[2]) << 8) | bytes[3];
    memcpy(&count, &raw, sizeof(count));
    return true;
}

void scanBus(TwoWire& bus, const char* label) {
    Serial.print(label);
    for (uint8_t address = 0x08; address <= 0x77; ++address) {
        if (present(bus, address)) Serial.printf(" 0x%02X", unsigned(address));
    }
    Serial.println();
}

int readMotorVinMv() {
    uint8_t raw;
    if (!readRegisters(Wire1, motorAddress, motorVinRegister, &raw, 1)) return -1;
    // 8-bit ADC with a 3.3 V reference and a 0.16 input divider.
    return (int(raw) * 20625 + 127) / 255;
}

bool readIrFrame(uint8_t (&channels)[mc4::grayChannels], uint8_t& activeMode) {
    // The sensor returns six samples followed by its active mode byte.
    const size_t responseSize = mc4::grayChannels + 1;
    if (Wire.requestFrom(mc4::grayAddress, responseSize) != responseSize) {
        return false;
    }
    for (size_t i = 0; i < mc4::grayChannels; ++i) {
        channels[i] = static_cast<uint8_t>(Wire.read());
    }
    activeMode = static_cast<uint8_t>(Wire.read());
    return true;
}

void printIrReading() {
    uint8_t channels[mc4::grayChannels] = {};
    uint8_t activeMode = 0;
    const unsigned long now = static_cast<unsigned long>(millis());
    if (!readIrFrame(channels, activeMode)) {
        Serial.printf("ir ms=%lu I2C-error\n", now);
        return;
    }
    Serial.printf("ir ms=%lu mode=%u S1=%u S2=%u S3=%u S4=%u S5=%u S6=%u\n",
                  now, unsigned(activeMode), unsigned(channels[0]), unsigned(channels[1]),
                  unsigned(channels[2]), unsigned(channels[3]), unsigned(channels[4]),
                  unsigned(channels[5]));
}

void setLineMode(uint8_t targetMode, const char* label, uint32_t initialWaitMs = 150,
                 bool verifyMode = true) {
    constexpr uint32_t modeSwitchTimeoutMs = 1200;
    const uint32_t started = millis();
    Wire.beginTransmission(mc4::grayAddress);
    Wire.write(targetMode);
    if (Wire.endTransmission() != 0) {
        Serial.printf("ERROR grayscale sensor did not acknowledge mode %u (%s).\n",
                      unsigned(targetMode), label);
        return;
    }
    delay(initialWaitMs);

    uint8_t channels[mc4::grayChannels] = {};
    uint8_t activeMode = 0;
    bool ok = readIrFrame(channels, activeMode);
    while (verifyMode && ok && activeMode != targetMode &&
           !reached(started + modeSwitchTimeoutMs)) {
        delay(150);
        ok = readIrFrame(channels, activeMode);
    }
    if (!ok) {
        Serial.printf("ERROR grayscale sensor mode %u (%s) read failed.\n",
                      unsigned(targetMode), label);
        return;
    }
    Serial.printf("IR mode req=%u (%s) actual=%u S1=%u S2=%u S3=%u S4=%u S5=%u S6=%u\n",
                  unsigned(targetMode), label, unsigned(activeMode),
                  unsigned(channels[0]), unsigned(channels[1]), unsigned(channels[2]),
                  unsigned(channels[3]), unsigned(channels[4]), unsigned(channels[5]));
}

void setLineBinaryMode() { setLineMode(3, "binary: 0=white 1=black"); }

bool switchLineModeSilent(uint8_t targetMode, uint32_t initialWaitMs = 150) {
    constexpr uint32_t modeSwitchTimeoutMs = 1200;
    const uint32_t started = millis();
    Wire.beginTransmission(mc4::grayAddress);
    Wire.write(targetMode);
    if (Wire.endTransmission() != 0) return false;
    delay(initialWaitMs);

    uint8_t channels[mc4::grayChannels] = {};
    uint8_t activeMode = 0;
    bool ok = readIrFrame(channels, activeMode);
    while (ok && activeMode != targetMode && !reached(started + modeSwitchTimeoutMs)) {
        delay(150);
        ok = readIrFrame(channels, activeMode);
    }
    return ok && activeMode == targetMode;
}

bool captureIrAverage(uint8_t targetMode, uint8_t (&avgOut)[mc4::grayChannels],
                      size_t samples = 8) {
    if (!switchLineModeSilent(targetMode)) return false;
    uint32_t sums[mc4::grayChannels] = {};
    for (size_t s = 0; s < samples; ++s) {
        uint8_t channels[mc4::grayChannels] = {};
        uint8_t activeMode = 0;
        if (!readIrFrame(channels, activeMode)) return false;
        for (size_t i = 0; i < mc4::grayChannels; ++i) sums[i] += channels[i];
        if (s + 1 < samples) delay(25);
    }
    for (size_t i = 0; i < mc4::grayChannels; ++i) {
        avgOut[i] = static_cast<uint8_t>((sums[i] + samples / 2) / samples);
    }
    return true;
}

void computeThresholds() {
    for (size_t i = 0; i < mc4::grayChannels; ++i) {
        irCal.threshold[i] =
            static_cast<uint8_t>((uint16_t(irCal.whiteRef[i]) + uint16_t(irCal.blackRef[i])) / 2);
        irCal.blackHigher[i] = (irCal.blackRef[i] > irCal.whiteRef[i]);
    }
}

void saveIrCalibration() {
    if (!prefs.begin("mc4_ir", false)) {
        Serial.println("WARN could not open NVS to save calibration.");
        return;
    }
    prefs.putBool("valid", irCal.valid);
    prefs.putUChar("mode", irCal.mode);
    prefs.putBytes("white", irCal.whiteRef, mc4::grayChannels);
    prefs.putBytes("black", irCal.blackRef, mc4::grayChannels);
    prefs.putBytes("thresh", irCal.threshold, mc4::grayChannels);
    prefs.putBytes("deb", irCal.debounce, mc4::grayChannels);
    prefs.end();
}

void loadDefaultIrCalibration() {
    irCal = IrCalibration{};
    irCal.valid = true;
    irCal.mode = mc4::irCalMode;
    memcpy(irCal.whiteRef, mc4::irWhiteRef, mc4::grayChannels);
    memcpy(irCal.blackRef, mc4::irBlackRef, mc4::grayChannels);
    computeThresholds();
    memcpy(irCal.threshold, mc4::irThreshold, mc4::grayChannels);
    memcpy(irCal.debounce, mc4::irDebounce, mc4::grayChannels);
    resetCalFilter();
}

void loadIrCalibration() {
    loadDefaultIrCalibration();
    if (!prefs.begin("mc4_ir", true)) return;
    const bool valid = prefs.getBool("valid", false);
    const uint8_t mode = prefs.getUChar("mode", 2);
    uint8_t nvsWhite[mc4::grayChannels] = {};
    uint8_t nvsBlack[mc4::grayChannels] = {};
    uint8_t savedThresh[mc4::grayChannels] = {};
    uint8_t savedDeb[mc4::grayChannels] = {};
    const size_t wLen = prefs.getBytes("white", nvsWhite, mc4::grayChannels);
    const size_t bLen = prefs.getBytes("black", nvsBlack, mc4::grayChannels);
    const size_t tLen = prefs.getBytes("thresh", savedThresh, mc4::grayChannels);
    const size_t dLen = prefs.getBytes("deb", savedDeb, mc4::grayChannels);
    prefs.end();
    if (valid && wLen == mc4::grayChannels && bLen == mc4::grayChannels &&
        (mode == 2 || mode == 15)) {
        irCal.valid = true;
        irCal.mode = mode;
        memcpy(irCal.whiteRef, nvsWhite, mc4::grayChannels);
        memcpy(irCal.blackRef, nvsBlack, mc4::grayChannels);
        computeThresholds();
        if (tLen == mc4::grayChannels) {
            memcpy(irCal.threshold, savedThresh, mc4::grayChannels);
        }
        for (size_t i = 0; i < mc4::grayChannels; ++i) {
            if (dLen == mc4::grayChannels && savedDeb[i] >= 1 && savedDeb[i] <= 5) {
                irCal.debounce[i] = savedDeb[i];
            } else {
                irCal.debounce[i] = 1;
            }
        }
    }
    resetCalFilter();
}

void clearIrCalibration() {
    if (prefs.begin("mc4_ir", false)) {
        prefs.clear();
        prefs.end();
    }
    loadDefaultIrCalibration();
    hasWhiteCapture = false;
    whiteGrayOk = false;
    whiteRawOk = false;
    Serial.println("Cleared NVS override; restored built-in firmware IR calibration.");
}

void printIrCalibration() {
    if (!irCal.valid) {
        Serial.println("No saved IR calibration. Place on white -> 'cal white', then on black -> 'cal black'.");
        return;
    }
    Serial.printf("Saved IR calibration (mode=%u %s):\n", unsigned(irCal.mode),
                  irCal.mode == 15 ? "raw" : "grayscale");
    for (size_t i = 0; i < mc4::grayChannels; ++i) {
        const int gap = abs(int(irCal.blackRef[i]) - int(irCal.whiteRef[i]));
        Serial.printf("  S%u: white=%u black=%u thresh=%u deb=%u gap=%d pol=%s\n",
                      unsigned(i + 1), unsigned(irCal.whiteRef[i]),
                      unsigned(irCal.blackRef[i]), unsigned(irCal.threshold[i]),
                      unsigned(irCal.debounce[i]), gap,
                      irCal.blackHigher[i] ? "B>W" : "B<W");
    }
}

void printChannelArray(const char* prefix, const uint8_t (&vals)[mc4::grayChannels]) {
    Serial.printf("%s S1=%u S2=%u S3=%u S4=%u S5=%u S6=%u\n", prefix,
                  unsigned(vals[0]), unsigned(vals[1]), unsigned(vals[2]),
                  unsigned(vals[3]), unsigned(vals[4]), unsigned(vals[5]));
}

void runCalWhite() {
    whiteGrayOk = captureIrAverage(2, whiteGrayTmp);
    whiteRawOk = captureIrAverage(15, whiteRawTmp);
    if (!whiteGrayOk && !whiteRawOk) {
        hasWhiteCapture = false;
        Serial.println("ERROR failed to read IR sensor on white. Check Port A connection.");
        return;
    }
    hasWhiteCapture = true;
    if (whiteGrayOk) printChannelArray("WHITE mode=2 (grayscale):", whiteGrayTmp);
    if (whiteRawOk) printChannelArray("WHITE mode=15 (raw):     ", whiteRawTmp);
    Serial.println("White learned. Now place all 6 sensors on BLACK and run: cal black");
}

void computeModeGaps(const uint8_t (&w)[mc4::grayChannels],
                     const uint8_t (&b)[mc4::grayChannels],
                     int& minGapOut, int& sumGapOut) {
    minGapOut = 255;
    sumGapOut = 0;
    for (size_t i = 0; i < mc4::grayChannels; ++i) {
        const int g = abs(int(b[i]) - int(w[i]));
        if (g < minGapOut) minGapOut = g;
        sumGapOut += g;
    }
}

void runCalBlack() {
    if (!hasWhiteCapture) {
        Serial.println("ERROR run 'cal white' on white first, then move to black and run 'cal black'.");
        return;
    }
    uint8_t blackGrayTmp[mc4::grayChannels] = {};
    uint8_t blackRawTmp[mc4::grayChannels] = {};
    const bool blackGrayOk = whiteGrayOk && captureIrAverage(2, blackGrayTmp);
    const bool blackRawOk = whiteRawOk && captureIrAverage(15, blackRawTmp);
    if (!blackGrayOk && !blackRawOk) {
        Serial.println("ERROR failed to read IR sensor on black. Check Port A connection.");
        return;
    }
    if (blackGrayOk) printChannelArray("BLACK mode=2 (grayscale):", blackGrayTmp);
    if (blackRawOk) printChannelArray("BLACK mode=15 (raw):     ", blackRawTmp);

    int grayMin = -1, graySum = -1;
    int rawMin = -1, rawSum = -1;
    if (blackGrayOk) computeModeGaps(whiteGrayTmp, blackGrayTmp, grayMin, graySum);
    if (blackRawOk) computeModeGaps(whiteRawTmp, blackRawTmp, rawMin, rawSum);

    bool useRaw = false;
    if (!blackGrayOk) useRaw = true;
    else if (blackRawOk && (rawMin > grayMin || (rawMin == grayMin && rawSum > graySum))) {
        useRaw = true;
    }

    irCal.valid = true;
    irCal.mode = useRaw ? 15 : 2;
    const uint8_t (&chosenW)[mc4::grayChannels] = useRaw ? whiteRawTmp : whiteGrayTmp;
    const uint8_t (&chosenB)[mc4::grayChannels] = useRaw ? blackRawTmp : blackGrayTmp;
    for (size_t i = 0; i < mc4::grayChannels; ++i) {
        irCal.whiteRef[i] = chosenW[i];
        irCal.blackRef[i] = chosenB[i];
        if (irCal.debounce[i] < 1 || irCal.debounce[i] > 5) {
            irCal.debounce[i] = 1;
        }
    }
    computeThresholds();
    saveIrCalibration();
    resetCalFilter();
    switchLineModeSilent(irCal.mode);
    printIrCalibration();

    for (size_t i = 0; i < mc4::grayChannels; ++i) {
        const int gap = abs(int(irCal.blackRef[i]) - int(irCal.whiteRef[i]));
        if (gap < 15) {
            Serial.printf("WARN S%u contrast gap is small (%d). Check height/alignment over black & white.\n",
                          unsigned(i + 1), gap);
        }
    }
    Serial.println("Calibration saved! Run 'cal test' or 'cal stream on' to verify W/B.");
}

void runCalSingleWhite(int chNum) {
    if (!irCal.valid) {
        Serial.println("ERROR run 'cal white' and 'cal black' first before tuning one channel.");
        return;
    }
    const size_t idx = size_t(chNum - 1);
    if (!switchLineModeSilent(irCal.mode)) {
        Serial.println("ERROR failed to switch IR sensor mode for single-channel calibration.");
        return;
    }

    Serial.printf("Sampling S%d on WHITE for 2 seconds (gently move/rock on white)...\n", chNum);
    constexpr size_t samples = 40;
    uint8_t minVal = 255;
    uint8_t maxVal = 0;
    uint32_t sumVal = 0;
    for (size_t s = 0; s < samples; ++s) {
        uint8_t channels[mc4::grayChannels] = {};
        uint8_t activeMode = 0;
        if (!readIrFrame(channels, activeMode)) {
            Serial.println("ERROR I2C read failed during single-channel white calibration.");
            return;
        }
        const uint8_t v = channels[idx];
        if (v < minVal) minVal = v;
        if (v > maxVal) maxVal = v;
        sumVal += v;
        if (s + 1 < samples) delay(50);
    }
    const uint8_t avgVal = static_cast<uint8_t>((sumVal + samples / 2) / samples);
    bool spikedToEdge = false;
    if (irCal.blackHigher[idx]) {
        irCal.whiteRef[idx] = maxVal;
        if (maxVal < irCal.blackRef[idx]) {
            irCal.threshold[idx] =
                static_cast<uint8_t>((uint16_t(maxVal) + uint16_t(irCal.blackRef[idx])) / 2);
        } else {
            spikedToEdge = true;
            irCal.threshold[idx] =
                (irCal.blackRef[idx] > 20) ? uint8_t(irCal.blackRef[idx] - 10) : irCal.blackRef[idx];
        }
    } else {
        irCal.whiteRef[idx] = minVal;
        if (minVal > irCal.blackRef[idx]) {
            irCal.threshold[idx] =
                static_cast<uint8_t>((uint16_t(minVal) + uint16_t(irCal.blackRef[idx])) / 2);
        } else {
            spikedToEdge = true;
            irCal.threshold[idx] =
                (irCal.blackRef[idx] < 235) ? uint8_t(irCal.blackRef[idx] + 10) : irCal.blackRef[idx];
        }
    }
    saveIrCalibration();
    resetCalFilter();
    Serial.printf("S%d WHITE samples: min=%u avg=%u max=%u -> new thresh=%u\n",
                  chNum, unsigned(minVal), unsigned(avgVal), unsigned(maxVal),
                  unsigned(irCal.threshold[idx]));
    if (spikedToEdge) {
        Serial.printf("NOTE S%d spiked all the way to %u on white; run 'cal debounce %d 3' to filter brief motion spikes.\n",
                      chNum, unsigned(irCal.blackRef[idx]), chNum);
    }
    printIrCalibration();
}

void setSingleThreshold(int chNum, int val) {
    if (!irCal.valid) {
        Serial.println("ERROR run 'cal white' and 'cal black' first before setting threshold.");
        return;
    }
    const size_t idx = size_t(chNum - 1);
    irCal.threshold[idx] = static_cast<uint8_t>(val);
    saveIrCalibration();
    resetCalFilter();
    Serial.printf("Updated S%d threshold to %d.\n", chNum, val);
    printIrCalibration();
}

void setSingleDebounce(int chNum, int count) {
    if (!irCal.valid) {
        Serial.println("ERROR run 'cal white' and 'cal black' first before setting debounce.");
        return;
    }
    const size_t idx = size_t(chNum - 1);
    irCal.debounce[idx] = static_cast<uint8_t>(count);
    saveIrCalibration();
    resetCalFilter();
    Serial.printf("Updated S%d debounce to %d consecutive samples.\n", chNum, count);
    printIrCalibration();
}

void printCalibratedReading() {
    if (!irCal.valid) {
        Serial.println("ERROR no IR calibration yet. Run 'cal white' then 'cal black'.");
        return;
    }
    uint8_t channels[mc4::grayChannels] = {};
    uint8_t activeMode = 0;
    if (!readIrFrame(channels, activeMode)) {
        Serial.println("cal I2C-error");
        return;
    }
    if (activeMode != irCal.mode) {
        if (!switchLineModeSilent(irCal.mode) || !readIrFrame(channels, activeMode)) {
            Serial.println("cal mode-switch-error");
            return;
        }
    }
    char bits[mc4::grayChannels + 1] = {};
    char wb[mc4::grayChannels] = {};
    for (size_t i = 0; i < mc4::grayChannels; ++i) {
        bool rawBlack = false;
        if (irCal.blackRef[i] != irCal.whiteRef[i]) {
            rawBlack = irCal.blackHigher[i] ? (channels[i] >= irCal.threshold[i])
                                            : (channels[i] <= irCal.threshold[i]);
        }
        if (!calStateInit) {
            calStableBlack[i] = rawBlack;
            calFlipStreak[i] = 0;
        } else if (irCal.debounce[i] <= 1) {
            calStableBlack[i] = rawBlack;
            calFlipStreak[i] = 0;
        } else if (rawBlack == calStableBlack[i]) {
            calFlipStreak[i] = 0;
        } else {
            ++calFlipStreak[i];
            if (calFlipStreak[i] >= irCal.debounce[i]) {
                calStableBlack[i] = rawBlack;
                calFlipStreak[i] = 0;
            }
        }
        bits[i] = calStableBlack[i] ? '1' : '0';
        wb[i] = calStableBlack[i] ? 'B' : 'W';
    }
    calStateInit = true;
    bits[mc4::grayChannels] = '\0';
    Serial.printf(
        "cal mode=%u bits=%s S1=%c(%u) S2=%c(%u) S3=%c(%u) S4=%c(%u) S5=%c(%u) S6=%c(%u)\n",
        unsigned(activeMode), bits, wb[0], unsigned(channels[0]), wb[1],
        unsigned(channels[1]), wb[2], unsigned(channels[2]), wb[3],
        unsigned(channels[3]), wb[4], unsigned(channels[4]), wb[5],
        unsigned(channels[5]));
}

void readSensors() {
    Serial.printf("sample ms=%lu ir_gray[S1,S2,S3,S4,S5,S6]=",
                  static_cast<unsigned long>(millis()));
    uint8_t channels[mc4::grayChannels] = {};
    uint8_t activeMode = 0;
    if (readIrFrame(channels, activeMode)) {
        for (size_t i = 0; i < mc4::grayChannels; ++i) {
            Serial.printf("%s%u", i == 0 ? "" : ",", unsigned(channels[i]));
        }
        Serial.printf(" gray_mode=%u", unsigned(activeMode));
    } else {
        Serial.print("I2C-error");
    }

    Serial.print(" enc[M1,M2,M3,M4]=");
    for (size_t slot = 0; slot < channelCount; ++slot) {
        if (slot != 0) Serial.print(',');
        int32_t count;
        if (readEncoder(slot, count)) Serial.printf("%ld", static_cast<long>(count));
        else Serial.print("I2C-error");
    }
    const int vinMv = readMotorVinMv();
    if (vinMv < 0) Serial.println(" drive_vin=I2C-error");
    else Serial.printf(" drive_vin=%dmV\n", vinMv);
}

void stopTest() {
    armed = false;
    irStreaming = false;
    calStreaming = false;
    if (active == Test::servo) {
        ledcWrite(servoChannel, 0);
        ledcDetachPin(servoPins[servoChannel]);
        pinMode(servoPins[servoChannel], INPUT);
        servoChannel = -1;
    }
    for (size_t slot = 0; slot < channelCount; ++slot) {
        if ((motorStopMask & (1U << slot)) &&
            writeRegister(pwmBase + slot, 0)) {
            motorStopMask &= ~(1U << slot);
        }
    }
    if (motorStopMask != 0) {
        Serial.println("ERROR drive stop not acknowledged. Switch motor-driver power off.");
        testEnds = millis() + 150;
        return;
    }
    active = Test::idle;
    Serial.println("Stopped. Outputs disarmed.");
}

bool validMotor(int motor) { return motor >= 1 && motor <= int(channelCount); }
bool validServoPin(int pin) {
    return pin == mc4::portBSignal || pin == mc4::portCSignal ||
           pin == mc4::portCSecondSignal;
}

void startDrive(const int (&duty)[channelCount]) {
    uint8_t firmware;
    if (!readRegisters(Wire1, motorAddress, 0xFE, &firmware, 1)) {
        Serial.println("ERROR motor driver firmware register did not respond.");
        return;
    }
    const int vinMv = readMotorVinMv();
    if (vinMv < 500) {
        Serial.printf("ERROR drive VIN is %d mV (negative means unavailable). Check the motor supply.\n", vinMv);
        return;
    }
    // Only write to the channels selected by this command.
    for (size_t slot = 0; slot < channelCount; ++slot) {
        if (duty[slot] == 0) continue;
        if (!writeRegister(pwmBase + slot, 0) ||
            !writeRegister(motorModeBase + 0x10 * slot, 0)) {
            Serial.println("ERROR motor channel setup failed.");
            return;
        }
    }
    active = Test::drive;
    testEnds = millis() + driveTestMs;
    for (size_t slot = 0; slot < channelCount; ++slot) {
        if (duty[slot] == 0) continue;
        motorStopMask |= 1U << slot;
        if (!writeRegister(pwmBase + slot, uint8_t(int8_t(duty[slot])))) {
            Serial.println("ERROR motor pulse not acknowledged.");
            stopTest();
            return;
        }
    }
    Serial.printf("Drive pulse %lu ms; raw PWM M1=%d M2=%d M3=%d M4=%d\n",
                  static_cast<unsigned long>(driveTestMs), duty[0], duty[1], duty[2], duty[3]);
}

void startServo(int number, int pulse) {
    const int channel = number - 1;
    const int pin = servoPins[channel];
    if (!validServoPin(pin) || servoPins[1 - channel] == pin) {
        Serial.println("ERROR servo signal pin is unconfigured or conflicts with another device.");
        return;
    }
    constexpr uint32_t periodUs = 20000;
    constexpr uint32_t pwmSteps = 1U << 16;
    if (ledcSetup(channel, 50, 16) == 0) {
        Serial.println("ERROR PWM timer did not initialize.");
        return;
    }
    ledcWrite(channel, 0);
    ledcAttachPin(pin, channel);
    servoChannel = channel;
    active = Test::servo;
    testEnds = millis() + servoTestMs;
    ledcWrite(channel, (pulse * pwmSteps + periodUs / 2) / periodUs);
    Serial.printf("Servo %d on GPIO%d at %d us for %lu ms\n", number, pin, pulse,
                  static_cast<unsigned long>(servoTestMs));
}

void printHelp() {
    Serial.println("MC4.0 bench | help | scan | read | line binary | stream on/off | arm | stop");
    Serial.println("IR: ir read | ir gray | ir binary | ir raw | ir stream on/off | ir learn binary | ir learn gray | ir reset");
    Serial.println("CAL: cal white | cal black | cal show | cal test | cal stream on/off | cal clear");
    Serial.println("CAL1: cal ch <1-6> white | cal thresh <1-6> <0-255> | cal debounce <1-6> <1-5>");
    Serial.println("After arm: motor <1-4> <-35..35> | drive <f|b> <1..35> | servo <1|2> <us>");
    Serial.printf("Config: left=M%d (%d) right=M%d (%d) servo1=GPIO%d servo2=GPIO%d\n",
                  mc4::leftMotor, mc4::leftForward, mc4::rightMotor, mc4::rightForward,
                  servoPins[0], servoPins[1]);
}

bool takeArm() {
    if (active != Test::idle || !armed || reached(armEnds)) {
        Serial.println("ERROR use arm, then send one test command within 10 seconds.");
        return false;
    }
    armed = false;
    streaming = false;
    irStreaming = false;
    calStreaming = false;
    return true;
}

void handleCommand(const char* line) {
    if (strcmp(line, "stop") == 0) {
        stopTest();
        return;
    }
    if (active != Test::idle) {
        Serial.println("Test in progress. Use stop for an early stop.");
        return;
    }
    if (strcmp(line, "arm") == 0) {
        armed = true;
        armEnds = millis() + armWindowMs;
        Serial.println("Armed for one pulse within 10 seconds.");
        return;
    }
    if (strcmp(line, "scan") == 0) {
        scanBus(Wire, "PORT A");
        scanBus(Wire1, "STACK");
        return;
    }
    if (strcmp(line, "read") == 0) {
        readSensors();
        return;
    }
    if (strcmp(line, "line binary") == 0) {
        setLineBinaryMode();
        return;
    }
    if (strcmp(line, "ir read") == 0) {
        printIrReading();
        return;
    }
    if (strcmp(line, "ir gray") == 0) {
        setLineMode(2, "grayscale: 0-255, higher=white");
        return;
    }
    if (strcmp(line, "ir binary") == 0) {
        setLineMode(3, "binary: 0=white 1=black");
        return;
    }
    if (strcmp(line, "ir raw") == 0) {
        setLineMode(15, "photosensitive");
        return;
    }
    if (strcmp(line, "ir learn gray") == 0) {
        setLineMode(4, "learn gray threshold", 1000, false);
        return;
    }
    if (strcmp(line, "ir learn binary") == 0) {
        setLineMode(5, "learn binary threshold", 1000, false);
        return;
    }
    if (strcmp(line, "ir reset") == 0) {
        setLineMode(6, "reset", 1000, false);
        return;
    }
    if (strcmp(line, "ir stream on") == 0 || strcmp(line, "ir stream off") == 0) {
        irStreaming = strcmp(line, "ir stream on") == 0;
        if (irStreaming) {
            streaming = false;
            calStreaming = false;
        }
        Serial.println(irStreaming ? "IR streaming at 5 Hz." : "IR streaming off.");
        return;
    }
    if (strcmp(line, "cal white") == 0) {
        runCalWhite();
        return;
    }
    if (strcmp(line, "cal black") == 0) {
        runCalBlack();
        return;
    }
    if (strcmp(line, "cal show") == 0) {
        printIrCalibration();
        return;
    }
    if (strcmp(line, "cal test") == 0) {
        printCalibratedReading();
        return;
    }
    if (strcmp(line, "cal clear") == 0) {
        clearIrCalibration();
        return;
    }
    if (strcmp(line, "cal stream on") == 0 || strcmp(line, "cal stream off") == 0) {
        calStreaming = strcmp(line, "cal stream on") == 0;
        if (calStreaming) {
            streaming = false;
            irStreaming = false;
            resetCalFilter();
        }
        Serial.println(calStreaming ? "Calibrated IR streaming at 5 Hz." : "Calibrated IR streaming off.");
        return;
    }
    if (strcmp(line, "stream on") == 0 || strcmp(line, "stream off") == 0) {
        streaming = strcmp(line, "stream on") == 0;
        if (streaming) {
            irStreaming = false;
            calStreaming = false;
        }
        Serial.println(streaming ? "Streaming at 5 Hz." : "Streaming off.");
        return;
    }

    int slot, level;
    int consumed = 0;
    char direction, extra;
    int duty[channelCount] = {};
    if (sscanf(line, "cal ch %d white%n", &slot, &consumed) == 1 &&
        line[consumed] == '\0' && slot >= 1 && slot <= int(mc4::grayChannels)) {
        runCalSingleWhite(slot);
    } else if (sscanf(line, "cal thresh %d %d %c", &slot, &level, &extra) == 2 &&
               slot >= 1 && slot <= int(mc4::grayChannels) && level >= 0 && level <= 255) {
        setSingleThreshold(slot, level);
    } else if (sscanf(line, "cal debounce %d %d %c", &slot, &level, &extra) == 2 &&
               slot >= 1 && slot <= int(mc4::grayChannels) && level >= 1 && level <= 5) {
        setSingleDebounce(slot, level);
    } else if (sscanf(line, "motor %d %d %c", &slot, &level, &extra) == 2 &&
        validMotor(slot) && level != 0 && level >= -testDutyLimit && level <= testDutyLimit) {
        duty[slot - 1] = level;
        if (takeArm()) startDrive(duty);
    } else if (sscanf(line, "drive %c %d %c", &direction, &level, &extra) == 2 &&
               (direction == 'f' || direction == 'b') && level >= 1 && level <= testDutyLimit) {
        if (!validMotor(mc4::leftMotor) || !validMotor(mc4::rightMotor) ||
            mc4::leftMotor == mc4::rightMotor) {
            Serial.println("ERROR configure left and right sockets in include/hardware.h.");
            return;
        }
        if (abs(mc4::leftForward) != 1 || abs(mc4::rightForward) != 1) {
            Serial.println("ERROR verify which sign moves each side forward and set both signs in hardware.h.");
            return;
        }
        if (direction == 'b') level = -level;
        duty[mc4::leftMotor - 1] = level * mc4::leftForward;
        duty[mc4::rightMotor - 1] = level * mc4::rightForward;
        if (takeArm()) startDrive(duty);
    } else if (sscanf(line, "servo %d %d %c", &slot, &level, &extra) == 2 &&
               slot >= 1 && slot <= 2 && level >= mc4::servoTestMinUs &&
               level <= mc4::servoTestMaxUs) {
        if (takeArm()) startServo(slot, level);
    } else {
        printHelp();
    }
}
}  // namespace

void setup() {
    Serial.begin(115200);
    Wire.begin(mc4::portASda, mc4::portAScl, 100000);
    Wire1.begin(mc4::stackSda, mc4::stackScl, 100000);
    Wire.setTimeOut(20);
    Wire1.setTimeOut(20);
    loadIrCalibration();
    if (irCal.valid) {
        switchLineModeSilent(irCal.mode);
        Serial.printf("Loaded saved IR calibration (mode=%u).\n", unsigned(irCal.mode));
    } else {
        setLineBinaryMode();
    }
    printHelp();
}

void loop() {
    if (active != Test::idle && reached(testEnds)) stopTest();

    static char line[128];
    static size_t length = 0;
    static bool overflow = false;
    // Yield to the output deadline even if the serial input is flooded.
    for (int i = 0; i < 32 && Serial.available(); ++i) {
        const int c = Serial.read();
        if (c == '\r' || c == '\n') {
            if (overflow) {
                Serial.println("ERROR command too long.");
            } else if (length != 0) {
                line[length] = '\0';
                char* trimmed = line;
                while (*trimmed == ' ') ++trimmed;
                size_t trimmedLen = strlen(trimmed);
                while (trimmedLen > 0 && trimmed[trimmedLen - 1] == ' ') {
                    trimmed[--trimmedLen] = '\0';
                }
                if (trimmedLen != 0) handleCommand(trimmed);
            }
            length = 0;
            overflow = false;
        } else if (c == '\b' || c == 0x7F) {
            if (length > 0 && !overflow) --length;
        } else if (c >= ' ' && c <= '~') {
            if (!overflow && length < sizeof(line) - 1) {
                line[length++] = static_cast<char>(c);
            } else {
                overflow = true;
            }
        }
        // Ignore other control bytes (e.g., ESC) so terminal editing keys do not trigger overflow.
    }

    if (active == Test::idle && streaming && reached(nextSample)) {
        nextSample = millis() + 200;
        readSensors();
    } else if (active == Test::idle && irStreaming && reached(nextSample)) {
        nextSample = millis() + 200;
        printIrReading();
    } else if (active == Test::idle && calStreaming && reached(nextSample)) {
        nextSample = millis() + 200;
        printCalibratedReading();
    }
    delay(1);
}
