#pragma once

#include <stddef.h>
#include <stdint.h>

namespace phone {
constexpr size_t CONTACT_BYTES = 17;

struct Location {
  bool valid;
  double lat, lon;
};

void loadContact();
void begin();
void service();
bool connected();
bool hasFreshLocation(uint32_t now);
Location freshLocation(uint32_t now);
bool isValidNumber(const char *number);
bool validContact();
void copyContact(char (&destination)[CONTACT_BYTES]);
bool serviceContact(uint32_t now, bool idle, bool rawPressed, bool buttonPressed,
                    uint32_t rawChangedAt);
void notifyStatus(const char *value);
}  // namespace phone
