#pragma once

#include <stdint.h>

namespace sms {
enum EventPhase : uint8_t { EVENT_NONE, INITIAL_SMS, EVENT_DONE };

void begin();
void prepareAlert(uint32_t now, bool isTest);
void sendAlert(bool allowed);
void service(uint32_t now);
void stop();
void clearEvent();
void cancelEvent();
bool active();
EventPhase phase();
unsigned outcome();
void reportDiagnostic();
}  // namespace sms
