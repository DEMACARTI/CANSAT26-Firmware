#pragma once

#include <stdint.h>

#ifdef NATIVE_TEST
typedef void* SemaphoreHandle_t;
#else
#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#endif

struct SensorData {
    // BNO055
    float pitch;          // degrees, −180 to +180
    float roll;           // degrees, −180 to +180
    float yaw;            // degrees, 0 to 360
    float accelX;         // m/s²
    float accelY;
    float accelZ;
    bool  imuCalibrated;  // true when BNO055 sys calib status == 3

    // BMP390
    float pressurePa;     // Pascals
    float tempC;          // °C (BMP390 temperature)
    float altitudeM;      // metres AGL, computed from pressure + sea-level ref
    bool  bmpReady;

    // A3144 momentum wheel
    float gyroSpinDegPerSec;  // degrees/second
    float gyroSpinRpm;         // RPM

    // SPS30 particulate matter
    float pm1_0;   // µg/m³
    float pm2_5;
    float pm4_0;
    float pm10;
    bool  spsReady;

    // SCD41
    uint16_t co2Ppm;        // ppm
    float    scdTempC;      // °C (SCD41 internal temp)
    float    scdHumidPct;   // %RH
    bool     scdReady;

    // MiCS-4514
    float no2Resistance;   // Ohms (Rs), or -1.0f if preheating
    float coResistance;    // Ohms (Rs), or -1.0f if preheating
    bool  micsPreheated;

    // MQ-135
    float aqiProxy;        // 0–500 estimated AQI
    float mq135Resistance; // Ohms (Rs)

    // GPS
    float  gpsLat;         // decimal degrees
    float  gpsLon;
    float  gpsAltM;        // metres
    uint8_t gpsSats;
    uint8_t gpsFixQuality; // 0=none, 1=GPS, 2=DGPS

    // FreeRTOS mutex — MUST be created before any task reads/writes
    SemaphoreHandle_t mutex;
};

// Defined in sensor_manager.cpp — shared across all translation units
extern SensorData g_sensors;

// Initialise and update sensor manager
void sensorManagerInit();
void sensorManagerUpdate();
