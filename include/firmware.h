#pragma once
#include <stdint.h>

// Shared flight state for tests and modules.
enum class FlightState : uint8_t {
    BOOT = 0,
    TEST_MODE = 1,
    LAUNCH_PAD = 2,
    ASCENT = 3,
    ROCKET_DEPLOY = 4,
    DESCENT = 5,
    AEROBREAK_RELEASE = 6,
    IMPACT = 7
};

// Expose key globals for unit tests (defined in src/main.cpp)
extern uint32_t packetCount;
extern uint32_t missionTimeSec;
extern FlightState currentState;
extern float altitudeGroundOffset;

// Functions used by tests
void evaluateStateMachine(float effectiveAltitude);

// Expose ADC and telemetry globals for tests
extern float batteryVoltage;
extern float uvIndexLocal;
extern float gyro_spin_rate_degs;

// Telemetry formatter is declared in telemetry.h (use NATIVE_TEST variant)
