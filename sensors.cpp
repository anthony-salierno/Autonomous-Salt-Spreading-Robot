#include <Arduino.h>
#include <Wire.h>
#include "config.h"
#include "sensors.h"

double  leftUltraSonicDistance  = 0.0;
double  rightUltraSonicDistance = 0.0;
bool    leftReflector  = false;
bool    rightReflector = false;
float   batteryVoltage = 0.0f;
uint8_t batteryPercent = 0;
bool    saltHopperFull = false;

// ── LiFePO4 4S discharge lookup table ────────────────────────────────────────
// ADC values are pre-calculated for BATTERY_DIVIDER_SCALE = 14.4/2.92,
// 12-bit ADC (0–4095), 3.3V reference.
// Formula: adc = packVolts * (2.92/14.4) / 3.3 * 4095
struct BatteryPoint { uint16_t adc; uint8_t pct; };
static const BatteryPoint BATTERY_TABLE[] = {
    { 3660, 100 }, // 14.6 V — full charge (4 × 3.65 V)
    { 3610,  95 }, // 14.4 V
    { 3510,  85 }, // 14.0 V
    { 3410,  70 }, // 13.6 V
    { 3309,  50 }, // 13.2 V — flat nominal zone
    { 3209,  25 }, // 12.8 V
    { 3109,  15 }, // 12.4 V
    { 3008,   5 }, // 12.0 V
    { 2507,   0 }, // 10.0 V — cutoff (4 × 2.5 V)
};
static const int BATTERY_TABLE_SIZE = sizeof(BATTERY_TABLE) / sizeof(BATTERY_TABLE[0]);

static uint8_t adcToPercent(uint16_t adc) {
    if (adc >= BATTERY_TABLE[0].adc)                    return 100;
    if (adc <= BATTERY_TABLE[BATTERY_TABLE_SIZE-1].adc) return 0;
    for (int i = 0; i < BATTERY_TABLE_SIZE - 1; i++) {
        if (adc <= BATTERY_TABLE[i].adc && adc >= BATTERY_TABLE[i+1].adc) {
            float t = (float)(adc - BATTERY_TABLE[i+1].adc) /
                      (float)(BATTERY_TABLE[i].adc - BATTERY_TABLE[i+1].adc);
            return (uint8_t)(BATTERY_TABLE[i+1].pct + t * (BATTERY_TABLE[i].pct - BATTERY_TABLE[i+1].pct));
        }
    }
    return 0;
}

static void updateBattery() {
    // Average 8 samples to reduce ESP32 ADC noise.
    long sum = 0;
    for (int i = 0; i < 8; i++) sum += analogRead(BATTERY_PIN);
    uint16_t adc = (uint16_t)(sum / 8);
    batteryVoltage = (adc / 4095.0f) * 3.3f * BATTERY_DIVIDER_SCALE;
    batteryPercent = adcToPercent(adc);
}

// ── Ultrasonic / reflector ────────────────────────────────────────────────────

// Forward declaration — defined below, called by updateSensors().
double getDistanceToObstacle(int trigPin, int echoPin);

void updateSensors() {
    leftReflector  = digitalRead(LEFT_REFLECTOR_PIN);
    rightReflector = digitalRead(RIGHT_REFLECTOR_PIN);

    leftUltraSonicDistance  = getDistanceToObstacle(LEFT_ULTRASONIC_TRIG_PIN, LEFT_ULTRASONIC_ECHO_PIN);
    rightUltraSonicDistance = getDistanceToObstacle(RIGHT_ULTRASONIC_TRIG_PIN, RIGHT_ULTRASONIC_ECHO_PIN);

    saltHopperFull = digitalRead(DOCK_SALT_SWITCH_PIN);
    updateBattery();
}

double getDistanceToObstacle(int trigPin, int echoPin) {
    // Send a 10 microsecond pulse to trigger the ultrasonic sensor
    digitalWrite(trigPin, LOW);
    delayMicroseconds(2);
    digitalWrite(trigPin, HIGH);
    delayMicroseconds(10);
    digitalWrite(trigPin, LOW);

    // Read the duration of the echo pulse
    long duration = pulseIn(echoPin, HIGH, ULTRASONIC_TIMEOUT_US);

    if (duration == 0) {
        return ULTRASONIC_MAX_DIST_FT; // No echo received (out of range)
    }

    // Calculate distance in feet (speed of sound is approximately 1130 feet per second)
    return (duration / MICROSECONDS_PER_FOOT) / 12;
}

bool checkForObstacles() {
    return (leftUltraSonicDistance < OBSTACLE_DISTANCE_FT ||
            rightUltraSonicDistance < OBSTACLE_DISTANCE_FT ||
            leftReflector == HIGH ||
            rightReflector == HIGH);
}

// ── HC-020K encoders ──────────────────────────────────────────────────────────

volatile long leftEncoderCount  = 0;
volatile long rightEncoderCount = 0;

// ISRs run every time the encoder disc passes a slot (RISING edge of the pulse).
// IRAM_ATTR places them in fast IRAM so they execute even during flash reads.
void IRAM_ATTR leftEncoderISR()  { leftEncoderCount++;  }
void IRAM_ATTR rightEncoderISR() { rightEncoderCount++; }

void initEncoders() {
    // INPUT_PULLUP keeps the line stable between pulses.
    // Note: verify LEFT_ENCODER_PIN and RIGHT_ENCODER_PIN support interrupts
    // on your board — GPIO36/39 (VP/VN) on some ESP32 variants do NOT.
    pinMode(LEFT_ENCODER_PIN,  INPUT_PULLUP);
    pinMode(RIGHT_ENCODER_PIN, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(LEFT_ENCODER_PIN),  leftEncoderISR,  RISING);
    attachInterrupt(digitalPinToInterrupt(RIGHT_ENCODER_PIN), rightEncoderISR, RISING);
}

double getEncoderDistanceFt() {
    // Average the two wheels so minor left/right discrepancies cancel out.
    long avgPulses = (leftEncoderCount + rightEncoderCount) / 2;
    return avgPulses * FEET_PER_PULSE;
}

void resetEncoders() {
    // Disable interrupts briefly so neither ISR fires mid-reset and leaves
    // one counter at zero while the other is already counting.
    noInterrupts();
    leftEncoderCount  = 0;
    rightEncoderCount = 0;
    interrupts();
}

// ── MPU6050 gyroscope ─────────────────────────────────────────────────────────

bool initGyro() {
    Wire.begin(GYRO_SDA_PIN, GYRO_SCL_PIN);

    // Wake the MPU6050 — it boots in sleep mode (PWR_MGMT_1 register = 0x6B).
    Wire.beginTransmission(MPU6050_ADDRESS);
    Wire.write(0x6B); // PWR_MGMT_1
    Wire.write(0x00); // clear sleep bit
    bool ok = (Wire.endTransmission() == 0);

    if (ok) {
        Serial.println("MPU6050 initialised");
    } else {
        Serial.println("MPU6050 not found — check wiring and GYRO_SDA_PIN in config.h");
    }
    return ok;
}

// Reads the Z-axis gyro output registers (GYRO_ZOUT_H/L = 0x47/0x48).
// The default full-scale range is ±250 deg/s with a sensitivity of 131 LSB/(deg/s).
float getGyroYawRate() {
    Wire.beginTransmission(MPU6050_ADDRESS);
    Wire.write(0x47); // GYRO_ZOUT_H
    Wire.endTransmission(false);
    Wire.requestFrom(MPU6050_ADDRESS, 2, true);

    int16_t raw = ((int16_t)Wire.read() << 8) | Wire.read();
    return raw / 131.0f; // convert raw value to degrees per second
}

// Initialised to the static fallback so the robot is protected before the first
// calibration window completes. The driving state machine overwrites this once it
// has collected enough samples.
float calibratedMaxYawRate = SLIP_THRESHOLD_DPS;

bool isSlipping() {
    // A yaw rate above the calibrated baseline plus the excess margin while driving
    // straight means the wheels are spinning on ice without intentional turning.
    return fabsf(getGyroYawRate()) > (calibratedMaxYawRate + YAW_CALIBRATION_EXCESS_DPS);
}
