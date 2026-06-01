#include "../include/sensor_manager.h"
#include "../include/config.h"

#ifndef NATIVE_TEST
#include <math.h>
#include <Wire.h>
#include <Adafruit_BNO055.h>
#include <Adafruit_BMP3XX.h>
#if __has_include(<SparkFun_SPS30.h>)
#include <SparkFun_SPS30.h>
#define HAVE_SPS30 1
#else
#define HAVE_SPS30 0
struct sps_values { float MassPM1; float MassPM2; float MassPM4; float MassPM10; };
class SPS30 { public: int begin(){return -1;} int start(){return -1;} int GetValues(sps_values*){return -1;} };
#endif
#if __has_include(<SparkFun_SCD4x_Arduino_Library.h>)
#include <SparkFun_SCD4x_Arduino_Library.h>
#define HAVE_SCD4X 1
#else
#define HAVE_SCD4X 0
class SCD4x { public: bool begin(TwoWire&){return false;} void stopPeriodicMeasurement(){}; bool startLowPowerPeriodicMeasurement(){return false;} bool getDataReadyStatus(uint16_t&){return false;} bool readMeasurement(uint16_t&, float&, float&){return false;} };
#endif
#if __has_include(<TinyGPSPlus.h>)
#include <TinyGPSPlus.h>
#else
class TinyGPSPlus { public: bool encode(char){return false;} struct Location { bool isValid() const { return false; } double lat() const { return 0; } double lng() const { return 0; } } location; struct Altitude { double meters() const { return 0; } } altitude; struct Satellites { int value() const { return 0; } } satellites; struct Time { bool isValid() const { return false; } unsigned long value() const { return 0; } } time; };
#endif

SensorData g_sensors;

static Adafruit_BNO055 bno(55, ADDR_BNO055);
static Adafruit_BMP3XX bmp;
static SPS30 sps30;
static SCD4x scd41;
static TinyGPSPlus gps;

static volatile uint32_t s_hallPulses = 0;
static uint32_t s_lastRpmMs = 0;
static uint32_t s_lastPulseSnapshot = 0;
static uint32_t s_micsStartMs = 0;

void IRAM_ATTR hallISR() { s_hallPulses++; }

static float adcToResistanceOhm(int raw) {
    float v = (raw / 4095.0f) * 3.3f;
    if (v <= 0.001f || v >= 3.299f) {
        return 1e9f;
    }
    return ((3.3f - v) / v) * 10000.0f;
}

void sensorManagerInit() {
    g_sensors.mutex = xSemaphoreCreateMutex();

    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);

    if (!bno.begin()) {
        Serial.println("[WARN] BNO055 not found");
    } else {
        bno.setExtCrystalUse(true);
    }

    if (!bmp.begin_I2C(ADDR_BMP390)) {
        Serial.println("[WARN] BMP390 not found");
        g_sensors.bmpReady = false;
    } else {
        bmp.setTemperatureOversampling(BMP3_OVERSAMPLING_8X);
        bmp.setPressureOversampling(BMP3_OVERSAMPLING_4X);
        bmp.setIIRFilterCoeff(BMP3_IIR_FILTER_COEFF_3);
        bmp.setOutputDataRate(BMP3_ODR_50_HZ);
        g_sensors.bmpReady = true;
    }

    pinMode(PIN_HALL, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(PIN_HALL), hallISR, RISING);
    s_lastRpmMs = millis();

    sps30.begin();
    if (sps30.start() != 0) {
        Serial.println("[WARN] SPS30 not found");
        g_sensors.spsReady = false;
    } else {
        g_sensors.spsReady = true;
    }

    if (!scd41.begin(Wire)) {
        Serial.println("[WARN] SCD41 not found");
        g_sensors.scdReady = false;
    } else {
        scd41.stopPeriodicMeasurement();
        scd41.startLowPowerPeriodicMeasurement();
        g_sensors.scdReady = true;
    }

    pinMode(PIN_MICS_HEATER, OUTPUT);
    digitalWrite(PIN_MICS_HEATER, HIGH);
    s_micsStartMs = millis();
    g_sensors.no2Resistance = -1.0f;
    g_sensors.coResistance = -1.0f;

    pinMode(PIN_MICS_NO2, INPUT);
    pinMode(PIN_MICS_CO, INPUT);
    pinMode(PIN_MQ135, INPUT);

    Serial2.begin(9600, SERIAL_8N1, PIN_GPS_RX, PIN_GPS_TX);
}

void sensorManagerUpdate() {
    if (g_sensors.mutex) {
        xSemaphoreTake(g_sensors.mutex, portMAX_DELAY);
    }

    sensors_event_t orientEvent;
    bno.getEvent(&orientEvent, Adafruit_BNO055::VECTOR_EULER);
    g_sensors.yaw = orientEvent.orientation.x;
    g_sensors.pitch = orientEvent.orientation.y;
    g_sensors.roll = orientEvent.orientation.z;

    sensors_event_t accelEvent;
    bno.getEvent(&accelEvent, Adafruit_BNO055::VECTOR_LINEARACCEL);
    g_sensors.accelX = accelEvent.acceleration.x;
    g_sensors.accelY = accelEvent.acceleration.y;
    g_sensors.accelZ = accelEvent.acceleration.z;

    uint8_t sys = 0;
    uint8_t gyro = 0;
    uint8_t accel = 0;
    uint8_t mag = 0;
    bno.getCalibration(&sys, &gyro, &accel, &mag);
    g_sensors.imuCalibrated = (sys == 3);

    if (g_sensors.bmpReady && bmp.performReading()) {
        g_sensors.pressurePa = bmp.pressure;
        g_sensors.tempC = bmp.temperature;
        g_sensors.altitudeM = bmp.readAltitude(SEA_LEVEL_HPA);
    }

    uint32_t now = millis();
    if (now - s_lastRpmMs >= 1000UL) {
        uint32_t snap = s_hallPulses;
        uint32_t delta = snap - s_lastPulseSnapshot;
        g_sensors.gyroSpinRpm = delta * 60.0f;
        g_sensors.gyroSpinDegPerSec = g_sensors.gyroSpinRpm * 6.0f;
        s_lastPulseSnapshot = snap;
        s_lastRpmMs = now;
    }

    sps_values val;
    if (g_sensors.spsReady && sps30.GetValues(&val) == 0) {
        g_sensors.pm1_0 = val.MassPM1;
        g_sensors.pm2_5 = val.MassPM2;
        g_sensors.pm4_0 = val.MassPM4;
        g_sensors.pm10 = val.MassPM10;
    }

    if (g_sensors.scdReady) {
        uint16_t drStatus = 0;
        if (scd41.getDataReadyStatus(drStatus) && (drStatus & 0x07FF)) {
            uint16_t co2 = 0; float scdT = 0.0f; float scdH = 0.0f;
            if (scd41.readMeasurement(co2, scdT, scdH)) {
                g_sensors.co2Ppm = co2;
                g_sensors.scdTempC = scdT;
                g_sensors.scdHumidPct = scdH;
            }
        }
    }

    g_sensors.micsPreheated = (millis() - s_micsStartMs) >= MICS_PREHEAT_MS;
    if (g_sensors.micsPreheated) {
        g_sensors.no2Resistance = adcToResistanceOhm(analogRead(PIN_MICS_NO2));
        g_sensors.coResistance = adcToResistanceOhm(analogRead(PIN_MICS_CO));
        // store raw resistances in no2Resistance and coResistance
    } else {
        g_sensors.no2Resistance = -1.0f;
        g_sensors.coResistance = -1.0f;
        // preheat not complete; resistances remain -1
    }

    int mqRaw = analogRead(PIN_MQ135);
    float rs = adcToResistanceOhm(mqRaw);
    g_sensors.mq135Resistance = rs;
    float ratio = rs / MQ135_R0;
    float aqiRaw = 116.6020682f * powf(ratio, -2.769034857f);
    g_sensors.aqiProxy = constrain(aqiRaw, 0.0f, 500.0f);
    // aqiProxy already set

    while (Serial2.available()) {
        gps.encode(Serial2.read());
    }

    if (gps.location.isValid()) {
        g_sensors.gpsLat = (float)gps.location.lat();
        g_sensors.gpsLon = (float)gps.location.lng();
        g_sensors.gpsAltM = (float)gps.altitude.meters();
        g_sensors.gpsSats = (uint8_t)gps.satellites.value();
        g_sensors.gpsFixQuality = 1;
    } else {
        g_sensors.gpsLat = 0.0f; g_sensors.gpsLon = 0.0f; g_sensors.gpsAltM = 0.0f; g_sensors.gpsSats = 0; g_sensors.gpsFixQuality = 0;
    }

    if (g_sensors.mutex) {
        xSemaphoreGive(g_sensors.mutex);
    }
}

#else

SensorData g_sensors;

void sensorManagerInit() {
    g_sensors.mutex = nullptr;
}

void sensorManagerUpdate() {
}

#endif
