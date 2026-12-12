#pragma once

#include <stdint.h>

namespace motion {
void begin();
void start();
void service(uint32_t now, bool settling, bool ready);
bool healthy();
bool starting();
bool modeledReads();
bool hasFreshSample(uint32_t now);
uint32_t missedSamples();
}  // namespace motion

// Synchronous notifications to the helmet controller while servicing the sensor.
namespace helmet {
void onSensorReady();
void onSensorFault();
void onMotionDetected(uint32_t now, const char *reason, float accelG, float rotationDps);
}  // namespace helmet
