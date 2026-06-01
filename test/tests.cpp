#include <unity.h>
#include "../include/config.h"
#include "../include/sensor_manager.h"
#include "../include/firmware.h"
#include "../include/telemetry.h"
#include <string>

void setUp(void) { sensorManagerInit(); }
void tearDown(void) {}

void test_launch_pad_to_ascent(void) {
    currentState = FlightState::LAUNCH_PAD;
    g_sensors.accelZ = ACCEL_LAUNCH_THRESH + 10.0f;
    evaluateStateMachine(0.0f);
    evaluateStateMachine(0.0f);
    evaluateStateMachine(0.0f);
    TEST_ASSERT_EQUAL_INT((int)FlightState::ASCENT, (int)currentState);
}

void test_descent_to_aerobreak(void) {
    currentState = FlightState::DESCENT;
    for (int i=0;i<ALT_MOVING_AVG_N+1;i++) evaluateStateMachine(ALTITUDE_MAIN_DEPLOY - 10.0f);
    TEST_ASSERT_EQUAL_INT((int)FlightState::AEROBREAK_RELEASE, (int)currentState);
}

void test_aerobreak_to_impact(void) {
    currentState = FlightState::AEROBREAK_RELEASE;
    for (int i=0;i<6;i++) evaluateStateMachine(ALTITUDE_IMPACT - 1.0f);
    TEST_ASSERT_EQUAL_INT((int)FlightState::IMPACT, (int)currentState);
}

void test_csv_contains_expected_fields(void) {
    g_sensors.pressurePa = 101000.0f;
    g_sensors.tempC = 20.5f;
    g_sensors.gpsLat = 12.345678f;
    g_sensors.gpsLon = 98.765432f;
    g_sensors.gpsAltM = 50.0f;
    g_sensors.gpsSats = 7;
    g_sensors.accelX = 0.1f; g_sensors.accelY = 0.2f; g_sensors.accelZ = 9.8f;
    batteryVoltage = 3.7f;
    uvIndexLocal = 2.5f;
    gyro_spin_rate_degs = 0.0f;
    currentState = FlightState::LAUNCH_PAD;

    std::string csv = formatTelemetryCSV(10, 1, 123.4f);
    TEST_ASSERT_NOT_NULL(strstr(csv.c_str(), TEAM_ID));
    TEST_ASSERT_NOT_NULL(strstr(csv.c_str(), "123.4"));
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_launch_pad_to_ascent);
    RUN_TEST(test_descent_to_aerobreak);
    RUN_TEST(test_aerobreak_to_impact);
    RUN_TEST(test_csv_contains_expected_fields);
    return UNITY_END();
}
