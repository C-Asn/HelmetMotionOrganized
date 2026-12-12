#include "MotionSensor.h"
#include "config.h"

#include <Wire.h>
#include <math.h>
#include <stdio.h>

namespace motion {
namespace {

bool sensorHealthy = false, timedSensorReads = false, firstSensorSample = false;
uint8_t sensorStartup = 0;
uint32_t sensorStepAt = 0, settledAt = 0, sampleAt = 0, freshSampleAt = 0;
uint32_t sensorAuditAt = 0, missedSlots = 0;
int16_t rawMotion[6] = {};

struct MotionDetector {
  bool hasSample = false;
  bool previousImpactHigh = false;
  bool trackingRotation = false;
  bool recentSpinUp = false;
  uint32_t lastSampleAt = 0;
  uint32_t rotationStartedAt = 0;
  uint32_t spinUpAt = 0;
  float rotationDps = 0;
  float spinUpDps2 = 0;
  bool impactTriggered = false;
  bool rotationTriggered = false;

  void sample(uint32_t now, float accelG, float rawRotationDps) {
    const uint32_t elapsed = now - lastSampleAt;
    // Base continuity on successful sample times. Never join motions across a gap.
    const bool continuous = hasSample && elapsed > 0 && elapsed <= 3 * SAMPLE_INTERVAL_MS;
    if (!continuous) {
      *this = MotionDetector{};
      rotationDps = rawRotationDps;
    } else {
      const float previousSpeed = rotationDps;
      rotationDps += (rawRotationDps - rotationDps) * (elapsed / (ROTATION_FILTER_MS + elapsed));
      spinUpDps2 = (rotationDps - previousSpeed) * 1000.0f / elapsed;
    }
    hasSample = true;
    lastSampleAt = now;

    const bool impactHigh = accelG >= IMPACT_PAIR_G;
    impactTriggered = accelG >= IMPACT_SINGLE_G || (impactHigh && previousImpactHigh);
    previousImpactHigh = impactHigh;

    if (spinUpDps2 >= ROTATION_ACCEL_TRIGGER_DPS2) {
      recentSpinUp = true;
      spinUpAt = now;
    } else if (recentSpinUp && now - spinUpAt > ROTATION_SPINUP_WINDOW_MS) {
      recentSpinUp = false;
    }

    if (rotationDps < ROTATION_TRIGGER_DPS) {
      trackingRotation = false;
    } else if (!trackingRotation) {
      trackingRotation = true;
      rotationStartedAt = now;
    }
    rotationTriggered = recentSpinUp && trackingRotation && now - rotationStartedAt >= ROTATION_HOLD_MS;
  }
};
MotionDetector detector;
#if MOTION_DEBUG_LOGS
uint32_t accelerationReportAt = 0, motionReportAt = 0;
float peakAccelG = 0, peakRotationDps = 0, peakSpinUpDps2 = 0;
#endif

bool sensorRead(uint8_t reg, uint8_t *bytes, uint8_t count) {
  Wire.beginTransmission(IMPACT_SENSOR_ADDR);
  Wire.write(reg);
  // Keep the sensor's standard repeated-START register read on both targets.
  uint8_t busResult = Wire.endTransmission(false);
  if (busResult != 0) {
    Serial.printf("IMU read reg=0x%02X address phase rc=%u\n", reg, busResult);
    return false;
  }
  size_t received = Wire.requestFrom(uint8_t(IMPACT_SENSOR_ADDR), size_t(count), true);
  if (received != count || Wire.available() != count) {
    Serial.printf("IMU read reg=0x%02X requested=%u received=%u available=%d\n",
                  reg, count, unsigned(received), Wire.available());
    while (Wire.available()) Wire.read();
    return false;
  }
  for (uint8_t i = 0; i < count; ++i) bytes[i] = Wire.read();
  return true;
}

bool sensorWrite(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(IMPACT_SENSOR_ADDR);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool verifySensor() {
  uint8_t identity, settings[4], power[2];
  return sensorRead(0x75, &identity, 1) &&
        (identity == 0x68 || identity == 0x72) &&
        sensorRead(0x19, settings, 4) && sensorRead(0x6B, power, 2) &&
        settings[0] == 4 && settings[1] == 1 &&
        settings[2] == 0x18 && settings[3] == 0x18 &&
        power[0] == 1 && power[1] == 0;
}

void sensorFault(const char *stage) {
  Serial.printf("IMU FAULT: %s; detection disabled. Existing event remains latched.\n", stage);
  sensorHealthy = false;
  sensorStartup = 0;
  detector = MotionDetector{};
  helmet::onSensorFault();
}

}  // namespace

void begin() {
  Wire.begin(IMU_DATA_PIN, IMU_CLOCK_PIN);
  Wire.setClock(100000);
  // ESP32 Wire timeout is milliseconds (not AVR setWireTimeout microseconds).
  // Simulator transport may be slower; real hardware keeps the 2ms bound.
  Wire.setTimeOut(SIMULATION_MODE ? 50 : 2);
}

void start() {
  sensorHealthy = timedSensorReads = firstSensorSample = false;
  sensorStartup = 1;
  sensorStepAt = millis();
  detector = MotionDetector{};
#if MOTION_DEBUG_LOGS
  accelerationReportAt = motionReportAt = sensorStepAt;
  peakAccelG = peakRotationDps = peakSpinUpDps2 = 0;
#endif
}

bool healthy() {
  return sensorHealthy;
}

bool starting() {
  return sensorStartup != 0;
}

bool modeledReads() {
  return timedSensorReads;
}

bool hasFreshSample(uint32_t now) {
  return sensorHealthy && firstSensorSample && now - freshSampleAt <= 100;
}

uint32_t missedSamples() {
  return missedSlots;
}

void service(uint32_t now, bool settling, bool ready) {
  if (sensorStartup == 1 && now - sensorStepAt >= 10) {
    uint8_t identity = 0;
    if (!sensorRead(0x75, &identity, 1)) {
      sensorFault("identity bus read failed");
      return;
    }
    Serial.printf("IMU WHO_AM_I=0x%02X (accepted: 0x68 or 0x72)\n", identity);
    if (identity == 0x72) {
      Serial.println("WARNING: 0x72 is an unverified device; MPU6050 register/scale "
                    "compatibility is assumed, not established.");
    }
    if ((identity != 0x68 && identity != 0x72) || !sensorWrite(0x6B, 1)) {
      sensorFault("identity/wake failed");
      return;
    }
    sensorStartup = 2;
    sensorStepAt = now;
    return;
  }
  if (sensorStartup == 2 && now - sensorStepAt >= 100) {
    if (!sensorWrite(0x6C, 0) || !sensorWrite(0x1A, 1) ||
        !sensorWrite(0x19, 4) || !sensorWrite(0x1B, 0x18) ||
        !sensorWrite(0x1C, 0x18) || !verifySensor()) {
      sensorFault("range/filter/rate configuration or readback failed");
      return;
    }
    sensorStartup = 0;
    sensorHealthy = true;
    settledAt = freshSampleAt = sampleAt = sensorAuditAt = now;
    Serial.println("IMU verified: 200Hz, +/-16g; fresh data then 3s settling.");
  }
  if (!sensorHealthy) return;
  if (now - sensorAuditAt >= 1000) {
    sensorAuditAt = now;
    if (!verifySensor()) {
      sensorFault("periodic identity/configuration audit failed");
      return;
    }
  }
  if (now - sampleAt < SAMPLE_INTERVAL_MS) return;
  uint32_t elapsed = now - sampleAt;
  sampleAt = now;
  if (elapsed >= 2 * SAMPLE_INTERVAL_MS) {
    missedSlots += elapsed / SAMPLE_INTERVAL_MS - 1;
  }
  uint8_t dataReady;
  if (!sensorRead(0x3A, &dataReady, 1)) {
    sensorFault("data-ready bus read/timeout failed");
    return;
  }
  if (!(dataReady & 1) && !timedSensorReads) {
    if (now - freshSampleAt <= 100) return;
    if (SIMULATION_MODE) {
      timedSensorReads = true;
      detector = MotionDetector{};
      Serial.println("DEMO ONLY: timed modeled samples; freshness NOT verified.");
    } else {
      sensorFault("no fresh data-ready for >100ms; real mode fails closed");
      return;
    }
  }
  uint8_t bytes[14];
  if (!sensorRead(0x3B, bytes, sizeof(bytes))) {
    sensorFault("motion bus read/timeout failed");
    return;
  }
  freshSampleAt = now;
  firstSensorSample = true;
  for (uint8_t i = 0; i < 6; ++i) {
    uint8_t offset = i < 3 ? 2 * i : 2 * i + 2;
    rawMotion[i] = int16_t((uint16_t(bytes[offset]) << 8) | bytes[offset + 1]);
  }
  if (settling && now - settledAt >= 3000) {
    detector = MotionDetector{};
    ready = true;
    helmet::onSensorReady();
  }
  float x = rawMotion[0] / 2048.0f, y = rawMotion[1] / 2048.0f;
  float z = rawMotion[2] / 2048.0f;
#if MOTION_DEBUG_LOGS
  // Report only this successfully read sample, never a cached sample from
  // another loop. Values are sensor counts / 2048, including gravity.
  // Skip output if the UART cannot accept the whole line without waiting.
  uint32_t reportNow = millis();
  if (reportNow - accelerationReportAt >= 200) {
    accelerationReportAt = reportNow;
    char line[160];
    int length = snprintf(
        line, sizeof(line),
        "%s t_ms=%lu raw_ax=%d raw_ay=%d raw_az=%d "
        "ax_g=%.4f ay_g=%.4f az_g=%.4f\n",
        timedSensorReads ? "MODELED_TIMED" : "RAW_FRESH",
        (unsigned long)reportNow,
        int(rawMotion[0]), int(rawMotion[1]), int(rawMotion[2]),
        double(x), double(y), double(z));
    if (length > 0 && size_t(length) < sizeof(line) &&
        Serial.availableForWrite() >= length) {
      Serial.write(reinterpret_cast<const uint8_t *>(line), size_t(length));
    }
  }
#endif
  const float accelG = sqrtf(x * x + y * y + z * z);
  // GYRO_CONFIG is set to +/-2000 degrees/second (16.4 counts per dps).
  const float gxDps = rawMotion[3] / 16.4f;
  const float gyDps = rawMotion[4] / 16.4f;
  const float gzDps = rawMotion[5] / 16.4f;
  detector.sample(now, accelG, sqrtf(gxDps * gxDps + gyDps * gyDps + gzDps * gzDps));

  bool automaticTriggersEnabled =
      ready &&
      !PHYSICAL_BENCH_TEST &&
      (SIMULATION_MODE || NORMAL_REAL_MODE_ENABLE);

  if (automaticTriggersEnabled && (detector.impactTriggered || detector.rotationTriggered)) {
    const char *reason =
        (detector.impactTriggered && detector.rotationTriggered) ? "IMPACT+ROTATION" :
        detector.rotationTriggered ? "ROTATION" : "IMPACT";

    helmet::onMotionDetected(now, reason, accelG, detector.rotationDps);
  }

#if MOTION_DEBUG_LOGS
  peakAccelG = fmaxf(peakAccelG, accelG);
  peakRotationDps = fmaxf(peakRotationDps, detector.rotationDps);
  peakSpinUpDps2 = fmaxf(peakSpinUpDps2, detector.spinUpDps2);
  if (reportNow - motionReportAt >= 500) {
    // Retain peaks if the serial buffer is full. A short slap can fall between logs.
    char line[112];
    int length = snprintf(line, sizeof(line),
                          "MOTION_PEAK impact=%.2fg rotation=%.0fdeg/s spinup=%.0fdeg/s^2\n",
                          double(peakAccelG), double(peakRotationDps), double(peakSpinUpDps2));
    if (length > 0 && size_t(length) < sizeof(line) && Serial.availableForWrite() >= length) {
      Serial.write(reinterpret_cast<const uint8_t *>(line), size_t(length));
      motionReportAt = reportNow;
      peakAccelG = peakRotationDps = peakSpinUpDps2 = 0;
    }
  }
#endif
}

}  // namespace motion
