#ifdef NATIVE_TEST
#include "../include/config.h"
#include "../include/sensor_manager.h"
#include "../include/telemetry.h"
#include "../include/firmware.h"

#include <string>
#include <cstdio>

// Minimal native implementations / globals used by tests
uint32_t packetCount = 0;
uint32_t missionTimeSec = 0;
FlightState currentState = FlightState::BOOT;
FlightState prevState = FlightState::BOOT;
float altitudeGroundOffset = 0.0f;

float batteryVoltage = 0.0f;
float uvIndexLocal = 0.0f;
float gyro_spin_rate_degs = 0.0f;

// Use the same evaluateStateMachine logic as the embedded one but simplified
void evaluateStateMachine(float effectiveAltitude) {
    prevState = currentState;
    float accelZ = g_sensors.accel_z;
    static bool seenHighAccel = false;
    static int launchDetectCount = 0;
    static int impactAltCount = 0;

    switch (currentState) {
        case FlightState::BOOT: break;
        case FlightState::TEST_MODE: break;
        case FlightState::LAUNCH_PAD:
            if (accelZ > ACCEL_LAUNCH_THRESH) {
                launchDetectCount++;
                if (launchDetectCount >= 3) { currentState = FlightState::ASCENT; launchDetectCount = 0; }
            } else launchDetectCount = 0;
            break;
        case FlightState::ASCENT:
            if (accelZ > ACCEL_LAUNCH_THRESH) seenHighAccel = true;
            if (seenHighAccel && accelZ < ACCEL_EJECTION_THRESH) { currentState = FlightState::ROCKET_DEPLOY; seenHighAccel = false; }
            break;
        case FlightState::ROCKET_DEPLOY:
            if (effectiveAltitude < 980.0f) currentState = FlightState::DESCENT;
            break;
        case FlightState::DESCENT: {
            static float altBuf[ALT_MOVING_AVG_N] = {0}; static uint8_t altIdx = 0; static uint8_t altCount = 0;
            altBuf[altIdx++] = effectiveAltitude; if (altIdx >= ALT_MOVING_AVG_N) altIdx = 0; if (altCount < ALT_MOVING_AVG_N) altCount++;
            float avg = 0; for (uint8_t i=0;i<altCount;i++) avg += altBuf[i]; avg = (altCount>0)?(avg/altCount):effectiveAltitude;
            if (avg <= ALTITUDE_MAIN_DEPLOY && avg <= 600.0f) currentState = FlightState::AEROBREAK_RELEASE;
            break; }
        case FlightState::AEROBREAK_RELEASE:
            if (effectiveAltitude < ALTITUDE_IMPACT) { impactAltCount++; if (impactAltCount >=5) currentState = FlightState::IMPACT; }
            break;
        case FlightState::IMPACT: break;
        default: break;
    }
}

// Native telemetry formatter returning std::string
std::string formatTelemetryCSV(uint32_t timestampSec, uint32_t pktNo, float effectiveAltitude) {
    char buf[512];
    float pressure = g_sensors.pressure_pa; float temp = g_sensors.temp_c;
    uint8_t gnss_sats = g_sensors.gnss_sats; uint32_t gnss_time = g_sensors.gnss_time_s;
    float gnss_lat = g_sensors.gnss_lat; float gnss_lon = g_sensors.gnss_lon; float gnss_alt = g_sensors.gnss_alt_m;
    float ax = g_sensors.accel_x, ay = g_sensors.accel_y, az = g_sensors.accel_z;
    float pitch = g_sensors.pitch_deg, roll = g_sensors.roll_deg;
    float pm25 = g_sensors.pm2_5, co2 = g_sensors.co2_ppm, aqi = g_sensors.aqi_raw;

    char accelField[64];
    snprintf(accelField, sizeof(accelField), "%.2f/%.2f/%.2f/%.2f/%.2f", ax, ay, az, pitch, roll);
    char optionalField[128];
    snprintf(optionalField, sizeof(optionalField), "UV=%.2f/PM2.5=%.1f/CO2=%.0f/AQI=%.2f", uvIndexLocal, pm25, co2, aqi);

    snprintf(buf, sizeof(buf), "%s,%u,%u,%.1f,%u,%.1f,%.2f,%u,%.4f,%.4f,%.1f,%u,%s,%.1f,%u,%s\r\n",
             TEAM_ID,
             (unsigned)timestampSec,
             (unsigned)pktNo,
             effectiveAltitude,
             (unsigned)pressure,
             temp,
             batteryVoltage,
             (unsigned)gnss_time,
             gnss_lat,
             gnss_lon,
             gnss_alt,
             (unsigned)gnss_sats,
             accelField,
             gyro_spin_rate_degs,
             (unsigned)currentState,
             optionalField);
    return std::string(buf);
}

#endif
