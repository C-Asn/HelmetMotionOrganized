#include "config.h"
#include "MotionSensor.h"
#include "PhoneLink.h"
#include "SmsModem.h"

#include <stdio.h>
#include <string.h>

namespace {

enum AppState : uint8_t { SETTLING, READY, WARNING, CANCELLED, SOS, FAULT };
AppState app = SETTLING;
bool eventLatched = false, eventTest = false, operatorStopped = false;
uint32_t warningAt = 0;

constexpr uint32_t CANCEL_TAP_MAX_MS = 1500;
constexpr uint32_t CANCEL_GAP_MAX_MS = 2000;
bool rawPressed = false, buttonPressed = false, requireRelease = false;
uint32_t rawChangedAt = 0, pressAt = 0, releaseAt = 0;
uint8_t taps = 0, warningSecondsReported = 255;
bool testReleaseSeen = false, testHoldActive = false;
uint32_t testHoldAt = 0;
bool benchArmed = false;
uint32_t benchArmAt = 0;

bool readySensor(uint32_t now) {
  return app == READY && motion::hasFreshSample(now) && !eventLatched;
}

bool realModemAllowed() {
  return !SIMULATION_MODE && REAL_SMS_ENABLE && phone::validContact() &&
        !operatorStopped &&
        ((PHYSICAL_BENCH_TEST && eventTest) ||
          (NORMAL_REAL_MODE_ENABLE && !PHYSICAL_BENCH_TEST));
}

const char *stateName() {
  switch (app) {
    case SETTLING: return "SETTLING";
    case READY: return "READY";
    case WARNING: return "WARNING";
    case CANCELLED: return "CANCELLED";
    case SOS: return "SOS";
    default: return "FAULT";
  }
}

void status() {
  Serial.printf("BUTTON pin=%d level=%s\n", int(CANCEL_PIN),
                digitalRead(CANCEL_PIN) == LOW ? "LOW (pressed)" : "HIGH (released)");
  uint32_t now = millis();
  bool location = phone::hasFreshLocation(now);
  Serial.printf("State=%s sensor=%s BLE=%s location=%s latch=%u phase=%u "
                "SMS=%u missed=%lu contact=%u realAllowed=%u\n",
                stateName(), motion::healthy() ? (motion::modeledReads() ? "MODELED" : "OK") : "FAULT",
                phone::connected() ? "CONNECTED" : "ADVERTISING",
                location ? "FRESH" : "UNAVAILABLE", eventLatched, unsigned(sms::phase()),
                sms::outcome(), (unsigned long)motion::missedSamples(), phone::validContact(),
                realModemAllowed());
  sms::reportDiagnostic();
  // <=20 bytes, including newline, even for the longest state name.
  char notification[21];
  snprintf(notification, sizeof(notification), "%s I%c B%c L%c\n", stateName(),
          motion::healthy() ? (motion::modeledReads() ? 'M' : '1') : '0',
          phone::connected() ? '1' : '0', location ? '1' : '0');
  phone::notifyStatus(notification);
}

void commandHelp() {
  Serial.println("Exact Serial lines: s, t, r, STOP, ARM TEST, START TEST.");
  Serial.printf("Cancellation: release, two taps up to %lu ms each, with gaps up to %lu ms.\n",
                (unsigned long)CANCEL_TAP_MAX_MS, (unsigned long)CANCEL_GAP_MAX_MS);
  Serial.println("Then hold the third press for 2s before the 30s deadline.");
  Serial.println("BLE accepts GPS and contact setup. Contact changes require a physical two-second hold.");
}

void readyHelp() {
  if (SIMULATION_MODE)
    Serial.println("DEMO READY: auto impact/rotation, Serial t, or 5s button hold.");
  else if (PHYSICAL_BENCH_TEST)
    Serial.println("BENCH READY: real-enabled build/contact required; ARM TEST then START TEST.");
  else if (NORMAL_REAL_MODE_ENABLE)
    Serial.println("NORMAL REAL profile explicitly enabled.");
  else
    Serial.println("Real operation disabled: explicitly configure NORMAL_REAL_MODE_ENABLE.");
}

void startSensor() {
  motion::start();
  benchArmed = false;
  app = SETTLING;
  testReleaseSeen = testHoldActive = false;
}

void startWarning(uint32_t now) {
  if (!readySensor(now)) return;
  eventLatched = true;
  operatorStopped = false;
  sms::prepareAlert(now, eventTest);
  app = WARNING;
  warningAt = now;
  warningSecondsReported = 255;
  taps = 0;
  requireRelease = true;
  pressAt = releaseAt = now;
  benchArmed = false;
  testHoldActive = testReleaseSeen = false;
  if (eventTest) Serial.println("TEST NO EMERGENCY");
  Serial.println("WARNING: 30s; release, tap, tap, distinct third 2s hold.");
}

void startSOS() {
  app = SOS;
  noTone(ALARM_PIN);
  sms::sendAlert(realModemAllowed());
}

void resetPattern(bool down) {
  taps = 0;
  requireRelease = down;
}

void cancelWarning() {
  app = CANCELLED;
  sms::cancelEvent();
  benchArmed = false;
  noTone(ALARM_PIN);
  Serial.println("CANCELLED; latch retained. Pattern is NOT proof of consciousness.");
}

void serviceButton(uint32_t now) {
  bool raw = digitalRead(CANCEL_PIN) == LOW;
  if (raw != rawPressed) {
    rawPressed = raw;
    Serial.println(rawPressed ? "BUTTON LOW (pressed)" : "BUTTON HIGH (released)");
    rawChangedAt = now;
  }
  bool changed = false;
  if (now - rawChangedAt >= 35) {
    changed = buttonPressed != rawPressed;
    buttonPressed = rawPressed;
  }
  const bool contactChangeAllowed = app != WARNING && !sms::active() && !benchArmed;
  if (phone::serviceContact(now, contactChangeAllowed, rawPressed, buttonPressed, rawChangedAt)) {
    testReleaseSeen = testHoldActive = false;
    return;
  }
  if (SIMULATION_MODE) {
    if (!readySensor(now)) {
      testReleaseSeen = testHoldActive = false;
    } else if (!rawPressed || !buttonPressed) {
      testHoldActive = false;
      if (!rawPressed && !buttonPressed && now - rawChangedAt >= 35)
        testReleaseSeen = true;
    } else if (testReleaseSeen) {
      if (!testHoldActive) {
        testHoldActive = true;
        testHoldAt = now;
      } else if (now - testHoldAt >= 5000) {
        eventTest = true;
        startWarning(now);
        Serial.println("DEMO button test; release before cancellation pattern.");
        return;
      }
    }
  }
  if (app != WARNING || now - warningAt >= WARNING_MS) return;
  if (requireRelease) {
    if (!buttonPressed && !rawPressed && now - rawChangedAt >= 35) {
      requireRelease = false;
      taps = 0;
    }
    return;
  }
  if (!buttonPressed && taps && now - releaseAt > CANCEL_GAP_MAX_MS) resetPattern(false);
  if (changed && buttonPressed) {
    if (taps && now - releaseAt > CANCEL_GAP_MAX_MS) taps = 0;
    pressAt = now;
  }
  if (changed && !buttonPressed) {
    uint32_t duration = now - pressAt;
    if (taps < 2 && duration <= CANCEL_TAP_MAX_MS) {
      ++taps;
      releaseAt = now;
    } else resetPattern(false);
  }
  if (buttonPressed && taps < 2 && now - pressAt > CANCEL_TAP_MAX_MS) resetPattern(true);
  if (buttonPressed && rawPressed && taps == 2 && now - pressAt >= 2000)
    cancelWarning();
}

void stopEvent() {
  benchArmed = false;
  operatorStopped = true;
  eventLatched = true;
  app = CANCELLED;
  noTone(ALARM_PIN);
  Serial.println("STOP latched: no further SMS starts.");
  sms::stop();
}

void handleCommand(const char *command) {
  uint32_t now = millis();
  if (!strcmp(command, "s")) {
    status();
  } else if (!strcmp(command, "STOP")) {
    stopEvent();
  } else if (!strcmp(command, "t")) {
    benchArmed = false;
    if (SIMULATION_MODE && readySensor(now)) {
      eventTest = true;
      startWarning(now);
    } else Serial.println("t denied: simulation READY only.");
  } else if (!strcmp(command, "ARM TEST")) {
    benchArmed = false;
    if (!SIMULATION_MODE && PHYSICAL_BENCH_TEST && REAL_SMS_ENABLE &&
        readySensor(now) && phone::validContact() && !sms::active()) {
      benchArmed = true;
      benchArmAt = now;
      Serial.println("ARM TEST accepted once; START TEST within 30s. No traffic yet.");
    } else {
      Serial.println("ARM TEST denied: physical bench, real-enabled, READY/contact required.");
    }
  } else if (!strcmp(command, "START TEST")) {
    bool allowed = benchArmed && now - benchArmAt < BENCH_ARM_MS &&
                  !SIMULATION_MODE && PHYSICAL_BENCH_TEST && REAL_SMS_ENABLE &&
                  readySensor(now) && phone::validContact() && !sms::active();
    benchArmed = false;
    if (allowed) {
      eventTest = true;
      startWarning(now);
    } else Serial.println("START TEST denied: invalid/expired one-shot arm.");
  } else if (!strcmp(command, "r")) {
    benchArmed = false;
    if (app == WARNING || sms::active() ||
        (sms::phase() != sms::EVENT_NONE && sms::phase() != sms::EVENT_DONE)) {
      Serial.println("Rearm refused: active warning or SMS; use STOP.");
    } else if (rawPressed || buttonPressed || millis() - rawChangedAt < 35) {
      Serial.println("Release button stably before rearm.");
    } else {
      eventLatched = operatorStopped = eventTest = false;
      sms::clearEvent();
      resetPattern(false);
      startSensor();
      Serial.println("Explicit rearm: IMU reverify/settle; no SMS at boot/rearm.");
    }
  } else {
    benchArmed = false;
    Serial.println("Unknown exact line; no action. Cancellation is physical only.");
  }
}

void serviceConsole() {
  static char line[32];
  static uint8_t length = 0;
  static bool overflow = false;
  for (unsigned i = 0; i < 64 && Serial.available(); ++i) {
    char c = Serial.read();
    if (c == '\r' || c == '\n') {
      if (length || overflow) {
        line[length] = '\0';
        if (!overflow) handleCommand(line);
        else {
          benchArmed = false;
          Serial.println("Command overflow; ignored.");
        }
      }
      length = 0;
      overflow = false;
    } else if (c >= 32 && c <= 126 && length < sizeof(line) - 1) {
      line[length++] = c;
    } else overflow = true;
  }
  if (benchArmed && millis() - benchArmAt >= BENCH_ARM_MS) {
    benchArmed = false;
    Serial.println("ARM TEST expired.");
  }
}

void serviceCountdown(uint32_t now) {
  if (app != WARNING || now - warningAt >= WARNING_MS) return;
  uint8_t remaining = uint8_t((WARNING_MS - (now - warningAt) + 999) / 1000);
  if (remaining != warningSecondsReported) {
    warningSecondsReported = remaining;
    Serial.printf("WARNING seconds=%u\n", remaining);
  }
}

void serviceSound(uint32_t now) {
  uint16_t frequency = 0;
  if (app == WARNING) {
    uint32_t elapsed = now - warningAt;
    uint16_t period = elapsed < 10000 ? 1000 : elapsed < 20000 ? 500 : 250;
    if (elapsed % period < period / 2) frequency = elapsed < 20000 ? 1800 : 2600;
    if (!motion::healthy() && !frequency && now % 1000 < 700) frequency = 700;
  } else if (!motion::healthy() && !motion::starting()) {
    uint16_t phase = now % 2000;
    if (phase < 100 || (phase >= 200 && phase < 300) ||
        (phase >= 400 && phase < 500)) frequency = 700;
  }
  static uint16_t previousFrequency = 0;
  if (frequency != previousFrequency) {
    if (frequency) tone(ALARM_PIN, frequency);
    else noTone(ALARM_PIN);
    previousFrequency = frequency;
  }
}

}  // namespace

namespace helmet {

void onSensorReady() {
  app = READY;
  testReleaseSeen = testHoldActive = false;
  Serial.println("READY");
  readyHelp();
}

void onSensorFault() {
  benchArmed = false;
  if (!eventLatched) app = FAULT;
}

void onMotionDetected(uint32_t now, const char *reason, float accelG, float rotationDps) {
  eventTest = false;
  Serial.printf("AUTO WARNING trigger=%s accel=%.2fg gyro=%.0fdeg/s\n",
                reason, double(accelG), double(rotationDps));
  startWarning(now);
}

}  // namespace helmet


void setup() {
  Serial.begin(115200);
  pinMode(CANCEL_PIN, INPUT_PULLUP);
  pinMode(ALARM_PIN, OUTPUT);
  digitalWrite(ALARM_PIN, LOW);
  rawPressed = buttonPressed = digitalRead(CANCEL_PIN) == LOW;
  rawChangedAt = millis();

  motion::begin();

  phone::loadContact();
  sms::begin();

  commandHelp();
  Serial.printf("SIMULATION=%u REAL_SMS=%u BENCH=%u NORMAL_REAL=%u contactValid=%u\n",
                bool(SIMULATION_MODE), bool(REAL_SMS_ENABLE), bool(PHYSICAL_BENCH_TEST),
                bool(NORMAL_REAL_MODE_ENABLE), phone::validContact());
  Serial.printf("UNVALIDATED adjustable thresholds: %.1fg paired / %.1fg single.\n",
                double(IMPACT_PAIR_G), double(IMPACT_SINGLE_G));
  Serial.printf("Rotation: >=%.0f deg/s for %lu ms with spin-up >=%.0f deg/s^2 in the last %lu ms.\n",
                double(ROTATION_TRIGGER_DPS),
                (unsigned long)ROTATION_HOLD_MS,
                double(ROTATION_ACCEL_TRIGGER_DPS2),
                (unsigned long)ROTATION_SPINUP_WINDOW_MS);
  Serial.println("NOT a validated safety device; filtering/saturation/polling can miss impacts.");
  Serial.println("The carrier may fail to deliver SMS; brownout loses the RAM latch.");
  Serial.println("Phone BLE only: LOC,<lat6>,<lon6>,<ageMs>,<accuracyMeters> or NOFIX + newline.");
  Serial.println("Fix requires source age + receipt elapsed <=30s and accuracy <=50m.");
  phone::begin();
  startSensor();
}

void loop() {
  phone::service();
  // Expiry wins over a hold, console command or pattern at/after the deadline.
  uint32_t now = millis();
  if (app == WARNING && now - warningAt >= WARNING_MS) startSOS();
  serviceButton(millis());
  motion::service(millis(), app == SETTLING, app == READY);
  serviceConsole();
  sms::service(millis());
  serviceSound(millis());
  serviceCountdown(millis());

  static uint32_t reportAt = 0;
  now = millis();
  if (now - reportAt >= 2000) {
    reportAt = now;
    status();
  }
}
