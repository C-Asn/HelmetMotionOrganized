#pragma once
#include <Arduino.h>

#define CANCEL_PIN 25
#define ALARM_PIN 26
#define MODEM_RECEIVE_PIN 16
#define MODEM_TRANSMIT_PIN 17
#define IMU_DATA_PIN 21
#define IMU_CLOCK_PIN 22

#ifndef MODEM_BAUD
#define MODEM_BAUD 9600
#endif

#ifndef SIMULATION_MODE
#define SIMULATION_MODE false
#endif
#ifndef REAL_SMS_ENABLE
#define REAL_SMS_ENABLE true
#endif
#ifndef PHYSICAL_BENCH_TEST
#define PHYSICAL_BENCH_TEST false
#endif
#ifndef NORMAL_REAL_MODE_ENABLE
#define NORMAL_REAL_MODE_ENABLE true
#endif

constexpr bool MODEM_ENABLED = !SIMULATION_MODE && REAL_SMS_ENABLE &&
    (PHYSICAL_BENCH_TEST || NORMAL_REAL_MODE_ENABLE);

#ifndef SOS_CONTACT
#define SOS_CONTACT ""
#endif

// Enable detailed IMU readings only while calibrating the mounted sensor.
#ifndef MOTION_DEBUG_LOGS
#define MOTION_DEBUG_LOGS false
#endif

// Starting values for testing with the sensor mounted on an unworn helmet.
#ifndef IMPACT_PAIR_G_DEFAULT
#define IMPACT_PAIR_G_DEFAULT 4.5f
#endif
#ifndef IMPACT_SINGLE_G_DEFAULT
#define IMPACT_SINGLE_G_DEFAULT 6.0f
#endif
constexpr uint8_t IMPACT_SENSOR_ADDR = 0x68;
// Magnitude of the accelerometer vector, including gravity.
constexpr float IMPACT_PAIR_G = IMPACT_PAIR_G_DEFAULT;
constexpr float IMPACT_SINGLE_G = IMPACT_SINGLE_G_DEFAULT;
// Rotation needs both rapid spin-up and sustained high angular speed.
constexpr float ROTATION_TRIGGER_DPS = 360.0f;
constexpr float ROTATION_ACCEL_TRIGGER_DPS2 = 2500.0f;
constexpr uint32_t ROTATION_HOLD_MS = 50;
constexpr uint32_t ROTATION_SPINUP_WINDOW_MS = 120;
constexpr float ROTATION_FILTER_MS = 20.0f;
constexpr uint32_t WARNING_MS = 30000;
constexpr uint32_t BENCH_ARM_MS = 30000;
constexpr uint32_t FIX_FRESHNESS_MS = 30000;
constexpr double FIX_MAX_ACCURACY_M = 50.0;
constexpr uint32_t SAMPLE_INTERVAL_MS = 5;

#define HELMET_SERVICE_UUID "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
#define HELMET_RX_UUID "6e400002-b5a3-f393-e0a9-e50e24dcca9e"
#define HELMET_TX_UUID "6e400003-b5a3-f393-e0a9-e50e24dcca9e"

static_assert(IMPACT_PAIR_G > 0 && IMPACT_SINGLE_G >= IMPACT_PAIR_G &&
             IMPACT_SINGLE_G <= 16, "Invalid impact thresholds");
static_assert(ROTATION_TRIGGER_DPS > 0 && ROTATION_ACCEL_TRIGGER_DPS2 > 0 &&
              ROTATION_HOLD_MS >= SAMPLE_INTERVAL_MS &&
              ROTATION_SPINUP_WINDOW_MS >= ROTATION_HOLD_MS &&
              ROTATION_FILTER_MS > 0, "Invalid rotation thresholds");
static_assert(!(PHYSICAL_BENCH_TEST && NORMAL_REAL_MODE_ENABLE),
              "Choose bench testing or normal operation");
