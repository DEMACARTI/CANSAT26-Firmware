#pragma once
#include "sensor_manager.h"
#include <stdint.h>

const char* formatTelemetryCSV(const SensorData& s, uint8_t state,
							   bool simMode, const char* lastCmd);

#ifdef NATIVE_TEST
#include <string>
using std::string;

// Legacy native signature kept for existing tests.
string formatTelemetryCSV(uint32_t timestampSec, uint32_t pktNo, float effectiveAltitude);
#else
#include <Arduino.h>
#endif
