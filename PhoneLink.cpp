#include "PhoneLink.h"
#include "config.h"

#include <BLE2902.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <Preferences.h>
#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

namespace phone {
namespace {

BLECharacteristic *statusCharacteristic = nullptr;
BLECharacteristic *contactStatusCharacteristic = nullptr;
constexpr char CONTACT_WRITE_UUID[] = "6e400004-b5a3-f393-e0a9-e50e24dcca9e";
constexpr char CONTACT_STATUS_UUID[] = "6e400005-b5a3-f393-e0a9-e50e24dcca9e";
constexpr uint32_t CONTACT_WINDOW_MS = 30000;
constexpr uint32_t CONTACT_HOLD_MS = 2000;
Preferences contactStore;
bool contactStorageReady = false;
char activeContact[CONTACT_BYTES] = {};

// Callbacks only copy/reassemble bounded ASCII and enqueue. Parsing, logging,
// notifications and application decisions occur in loop(). Epochs ensure a
// disconnect/overflow immediately makes even an already-parsed fix unusable.
struct PhoneLine {
  char text[129];
  uint32_t receipt;
  uint32_t epoch;
};
constexpr uint8_t PHONE_QUEUE_CAPACITY = 8;
PhoneLine phoneQueue[PHONE_QUEUE_CAPACITY];
uint8_t phoneHead = 0, phoneTail = 0, phoneCount = 0;
char phonePartial[129];
uint8_t phoneLength = 0;
bool phoneDiscard = false;
bool sharedConnected = false, advertiseAgain = false;
uint32_t sharedEpoch = 1;
portMUX_TYPE phoneMux = portMUX_INITIALIZER_UNLOCKED;
char queuedContact[CONTACT_BYTES] = {};
uint32_t queuedContactAt = 0;
bool contactQueued = false;

struct FixSnapshot {
  bool valid;
  double lat, lon, accuracy;
  uint32_t sourceAge, receipt, epoch;
};
FixSnapshot receiverFix = {};
uint32_t observedEpoch = 0;
bool bleConnected = false;

void resetPhoneLocked() {
  phoneHead = phoneTail = phoneCount = phoneLength = 0;
  phoneDiscard = false;
  contactQueued = false;
  ++sharedEpoch;
}

void enqueuePhoneLocked(const char *text, uint32_t receipt) {
  if (phoneCount == PHONE_QUEUE_CAPACITY) {
    // Fail closed rather than silently losing NOFIX or an invalid input.
    resetPhoneLocked();
    phoneDiscard = true;
    return;
  }
  PhoneLine &item = phoneQueue[phoneTail];
  strncpy(item.text, text, sizeof(item.text) - 1);
  item.text[sizeof(item.text) - 1] = '\0';
  item.receipt = receipt;
  item.epoch = sharedEpoch;
  phoneTail = (phoneTail + 1) % PHONE_QUEUE_CAPACITY;
  ++phoneCount;
}

class HelmetServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer *) override {
    portENTER_CRITICAL(&phoneMux);
    resetPhoneLocked();
    sharedConnected = true;
    portEXIT_CRITICAL(&phoneMux);
  }
  void onDisconnect(BLEServer *) override {
    portENTER_CRITICAL(&phoneMux);
    resetPhoneLocked();
    sharedConnected = false;
    advertiseAgain = true;
    portEXIT_CRITICAL(&phoneMux);
  }
};

class HelmetWriteCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *characteristic) override {
    auto chunk = characteristic->getValue();
    uint32_t receipt = millis();
    portENTER_CRITICAL(&phoneMux);
    if (sharedConnected) {
      for (size_t i = 0; i < chunk.length(); ++i) {
        const auto c = static_cast<unsigned char>(chunk[i]);
        if (phoneDiscard) {
          if (c == '\n') phoneDiscard = false;
          continue;
        }
        if (c == '\n') {
          // Accept LF or CRLF only; embedded CR remains invalid ASCII grammar.
          if (phoneLength && phonePartial[phoneLength - 1] == '\r')
            --phoneLength;
          phonePartial[phoneLength] = '\0';
          enqueuePhoneLocked(phonePartial, receipt);
          phoneLength = 0;
        } else if ((c < 32 && c != '\r') || c > 126 || phoneLength >= 128) {
          // Invalidate immediately and discard the rest through newline.
          resetPhoneLocked();
          phoneDiscard = true;
        } else {
          phonePartial[phoneLength++] = char(c);
        }
      }
    }
    portEXIT_CRITICAL(&phoneMux);
  }
};

class ContactWriteCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *characteristic) override {
    auto data = characteristic->getValue();
    char number[CONTACT_BYTES] = {};
    if (data.length() > 0 && data.length() < sizeof(number)) {
      for (size_t i = 0; i < data.length(); ++i) {
        const char c = data[i];
        if (c != '+' && (c < '0' || c > '9')) {
          number[0] = '\0';
          break;
        }
        number[i] = c;
      }
    }
    const uint32_t at = millis();
    portENTER_CRITICAL(&phoneMux);
    if (sharedConnected && !contactQueued) {
      memcpy(queuedContact, number, sizeof(queuedContact));
      queuedContactAt = at;
      contactQueued = true;
    }
    portEXIT_CRITICAL(&phoneMux);
  }
};

// Exact ordinary decimal syntax, no spaces, exponents, NaN, hex or infinity.
// Coordinates must have exactly six decimal places.
bool parseDecimal(const char *text, bool coordinate, double &value) {
  const char *p = text;
  if (*p == '-') ++p;
  const char *integer = p;
  while (*p >= '0' && *p <= '9') ++p;
  if (p == integer) return false;
  unsigned fractional = 0;
  if (*p == '.') {
    ++p;
    while (*p >= '0' && *p <= '9') {
      ++fractional;
      ++p;
    }
    if (!fractional) return false;
  }
  if (*p || (coordinate && fractional != 6)) return false;
  errno = 0;
  char *end = nullptr;
  value = strtod(text, &end);
  return errno == 0 && end && !*end && isfinite(value);
}

bool parseAge(const char *text, uint32_t &value) {
  if (!*text) return false;
  uint32_t result = 0;
  for (const char *p = text; *p; ++p) {
    if (*p < '0' || *p > '9') return false;
    unsigned digit = *p - '0';
    if (result > (UINT32_MAX - digit) / 10) return false;
    result = result * 10 + digit;
  }
  value = result;
  return true;
}

void parsePhoneLine(PhoneLine &line) {
  receiverFix.valid = false;
  if (!strcmp(line.text, "NOFIX")) return;
  char *fields[5] = {line.text};
  unsigned count = 1;
  for (char *p = line.text; *p; ++p) {
    if (*p == ',') {
      if (count == 5) return;
      *p = '\0';
      fields[count++] = p + 1;
    }
  }
  if (count != 5 || strcmp(fields[0], "LOC")) return;
  FixSnapshot candidate = {};
  if (!parseDecimal(fields[1], true, candidate.lat) ||
      !parseDecimal(fields[2], true, candidate.lon) ||
      !parseAge(fields[3], candidate.sourceAge) ||
      !parseDecimal(fields[4], false, candidate.accuracy) ||
      fabs(candidate.lat) > 90 || fabs(candidate.lon) > 180 ||
      candidate.accuracy < 0 || candidate.accuracy > FIX_MAX_ACCURACY_M ||
      candidate.sourceAge > FIX_FRESHNESS_MS) return;
  candidate.valid = true;
  candidate.receipt = line.receipt;
  candidate.epoch = line.epoch;
  receiverFix = candidate;
}

bool freshFix(const FixSnapshot &fix, uint32_t now) {
  bool connected;
  uint32_t epoch;
  portENTER_CRITICAL(&phoneMux);
  connected = sharedConnected;
  epoch = sharedEpoch;
  portEXIT_CRITICAL(&phoneMux);
  return connected && fix.valid && fix.epoch == epoch &&
        fix.accuracy >= 0 && fix.accuracy <= FIX_MAX_ACCURACY_M &&
        fix.sourceAge <= FIX_FRESHNESS_MS &&
        now - fix.receipt <= FIX_FRESHNESS_MS - fix.sourceAge;
}

void contactStatus(const char *state, bool notify) {
  if (!contactStatusCharacteristic) return;
  char payload[21];
  snprintf(payload, sizeof(payload), "%s %u %u", state, unsigned(validContact()), unsigned(MODEM_ENABLED));
  contactStatusCharacteristic->setValue(payload);
  if (notify) contactStatusCharacteristic->notify();
}

}  // namespace

bool isValidNumber(const char *p) {
  size_t n = strlen(p);
  if (n < 9 || n > 16 || p[0] != '+' || p[1] < '1' || p[1] > '9')
    return false;
  for (size_t i = 2; i < n; ++i)
    if (p[i] < '0' || p[i] > '9') return false;
  return true;
}

bool validContact() {
  return isValidNumber(activeContact);
}

void loadContact() {
  if (isValidNumber(SOS_CONTACT)) strcpy(activeContact, SOS_CONTACT);
  contactStorageReady = contactStore.begin("helmet-alert", false);
  if (!contactStorageReady || !contactStore.isKey("contact")) return;
  char stored[CONTACT_BYTES] = {};
  if (contactStore.getString("contact", stored, sizeof(stored)) && isValidNumber(stored))
    strcpy(activeContact, stored);
}

void service() {
  // Bounded work per loop, including when a client floods writes.
  for (uint8_t i = 0; i < PHONE_QUEUE_CAPACITY; ++i) {
    PhoneLine line;
    bool haveLine = false, restart = false;
    uint32_t epoch;
    portENTER_CRITICAL(&phoneMux);
    epoch = sharedEpoch;
    bleConnected = sharedConnected;
    restart = advertiseAgain;
    advertiseAgain = false;
    if (phoneCount) {
      line = phoneQueue[phoneHead];
      phoneHead = (phoneHead + 1) % PHONE_QUEUE_CAPACITY;
      --phoneCount;
      haveLine = true;
    }
    portEXIT_CRITICAL(&phoneMux);
    if (observedEpoch != epoch) {
      observedEpoch = epoch;
      receiverFix.valid = false;
    }
    if (!bleConnected) receiverFix.valid = false;
    if (restart) BLEDevice::startAdvertising();
    if (!haveLine) break;
    if (bleConnected && line.epoch == epoch) parsePhoneLine(line);
  }
}

bool serviceContact(uint32_t now, bool idle, bool rawPressed, bool buttonPressed,
                    uint32_t rawChangedAt) {
  static uint32_t linkEpoch = 0, requestedAt = 0, holdAt = 0;
  static bool pending = false, released = false, holding = false, releaseAfter = false;
  static char candidate[CONTACT_BYTES] = {};
  bool connected, gotRequest;
  uint32_t epoch, requestAt = 0;
  char requested[CONTACT_BYTES] = {};
  portENTER_CRITICAL(&phoneMux);
  epoch = sharedEpoch;
  connected = sharedConnected;
  gotRequest = connected && contactQueued;
  if (gotRequest) {
    memcpy(requested, queuedContact, sizeof(requested));
    requestAt = queuedContactAt;
    contactQueued = false;
  }
  portEXIT_CRITICAL(&phoneMux);

  if (linkEpoch != epoch) {
    linkEpoch = epoch;
    pending = false;
    contactStatus("IDLE", connected);
  }
  if (pending && (!idle || !connected || now - requestedAt >= CONTACT_WINDOW_MS)) {
    pending = false;
    contactStatus(idle ? "EXPIRED" : "BUSY", connected);
  }
  if (gotRequest && !pending) {
    if (!idle) contactStatus("BUSY", connected);
    else if (now - requestAt >= CONTACT_WINDOW_MS) contactStatus("EXPIRED", connected);
    else if (!isValidNumber(requested)) contactStatus("INVALID", connected);
    else {
      memcpy(candidate, requested, sizeof(candidate));
      requestedAt = requestAt;
      pending = true;
      released = holding = false;
      contactStatus("CONFIRM", connected);
    }
  }
  if (!idle) return false;  // A warning always owns the physical button.

  const bool stableRelease = !rawPressed && !buttonPressed && now - rawChangedAt >= 35;
  if (releaseAfter && stableRelease) releaseAfter = false;
  if (!pending) return releaseAfter;

  if (stableRelease) {
    released = true;
    holding = false;
  } else if (!rawPressed || !buttonPressed) {
    holding = false;
  } else if (released) {
    if (!holding) {
      holdAt = now;
      holding = true;
    } else if (now - holdAt >= CONTACT_HOLD_MS) {
      pending = false;
      releaseAfter = true;
      bool sameLink;
      portENTER_CRITICAL(&phoneMux);
      sameLink = sharedConnected && sharedEpoch == linkEpoch;
      portEXIT_CRITICAL(&phoneMux);
      if (sameLink) {
        bool saved = false;
        if (contactStorageReady) {
          char stored[CONTACT_BYTES] = {};
          saved = (contactStore.isKey("contact") &&
                   contactStore.getString("contact", stored, sizeof(stored)) &&
                   !strcmp(stored, candidate)) ||
                   contactStore.putString("contact", candidate) == strlen(candidate);
        }
        if (saved) strcpy(activeContact, candidate);
        contactStatus(saved ? "SAVED" : "STORE_ERR", true);
        Serial.println(saved ? "Emergency contact saved." : "Emergency contact could not be saved.");
      }
    }
  }
  return true;
}

bool connected() {
  return bleConnected;
}

bool hasFreshLocation(uint32_t now) {
  return freshFix(receiverFix, now);
}

Location freshLocation(uint32_t now) {
  return hasFreshLocation(now) ? Location{true, receiverFix.lat, receiverFix.lon} : Location{};
}

void copyContact(char (&destination)[CONTACT_BYTES]) {
  memcpy(destination, activeContact, sizeof(activeContact));
}

void notifyStatus(const char *value) {
  if (statusCharacteristic) {
    statusCharacteristic->setValue(value);
    if (bleConnected) statusCharacteristic->notify();
  }
}

void begin() {
  BLEDevice::init("Helmet-ESP32");
  BLEServer *server = BLEDevice::createServer();
  server->setCallbacks(new HelmetServerCallbacks());
  BLEService *service = server->createService(HELMET_SERVICE_UUID);
  statusCharacteristic = service->createCharacteristic(
      HELMET_TX_UUID, BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY);
  statusCharacteristic->addDescriptor(new BLE2902());
  statusCharacteristic->setValue("SETTLING I0 B0 L0\n");
  BLECharacteristic *input = service->createCharacteristic(
      HELMET_RX_UUID, BLECharacteristic::PROPERTY_WRITE);
  input->setCallbacks(new HelmetWriteCallbacks());
  BLECharacteristic *contactWriter = service->createCharacteristic(
      CONTACT_WRITE_UUID, BLECharacteristic::PROPERTY_WRITE);
  contactWriter->setCallbacks(new ContactWriteCallbacks());
  contactStatusCharacteristic = service->createCharacteristic(
      CONTACT_STATUS_UUID, BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY);
  contactStatusCharacteristic->addDescriptor(new BLE2902());
  contactStatus("IDLE", false);
  service->start();
  BLEAdvertising *advertising = BLEDevice::getAdvertising();
  advertising->addServiceUUID(HELMET_SERVICE_UUID);
  advertising->setScanResponse(true);
  BLEDevice::startAdvertising();
}

}  // namespace phone
