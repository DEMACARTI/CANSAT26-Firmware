#include "../include/config.h"
#include "../include/sensor_manager.h"
#include "../include/telemetry.h"
#include "../include/firmware.h"

#ifndef NATIVE_TEST
#include <Arduino.h>
#else
#include <stdint.h>
#include <string>
using std::string;
#endif

// Persistent state
uint32_t packetCount = 0;
uint32_t missionTimeSec = 0;
FlightState currentState = FlightState::LAUNCH_PAD;
float altitudeGroundOffset = 0.0f;

// Transmit control
bool txEnabled = false;

// ADC/telemetry
float batteryVoltage = 0.0f;
float uvIndexLocal = 0.0f;
float gyro_spin_rate_degs = 0.0f;

// Simulation
bool simMode = false;
bool simActive = false;
float simAlt = 0.0f;

static uint32_t lastTelemetryMs = 0;
static const char* lastCmd = "";

// Forward declarations
FlightState updateStateMachine(FlightState current, const SensorData& s);
void parseCommand(String line);

void evaluateStateMachine(float effectiveAltitude) {
  currentState = updateStateMachine(currentState, g_sensors);
}

FlightState updateStateMachine(FlightState current, const SensorData& s) {
  static int accelCount = 0;
  static int ascentDebounce = 0;
  static float prevAlt = 0.0f;
  static uint32_t stateEntryMs = 0;
  static float altBuffer[5] = {0};
  static int altBufIdx = 0;
  static uint32_t altBufMs = 0;

  float accelMag = sqrtf(s.accelX*s.accelX + s.accelY*s.accelY + s.accelZ*s.accelZ);
  float alt = s.altitudeM;
  FlightState next = current;

  switch (current) {
    case FlightState::LAUNCH_PAD:
      if (accelMag > LAUNCH_ACCEL_THRESHOLD) {
        accelCount++;
        if (accelCount >= 3) next = FlightState::ASCENT;
      } else {
        accelCount = 0;
      }
      break;
    case FlightState::ASCENT:
      if (alt > ALT_LAUNCH_DETECT_M) {
        ascentDebounce++;
        if (ascentDebounce >= 2) { /* remain */ }
      } else ascentDebounce = 0;
      if (alt < prevAlt && prevAlt > ALT_CHUTE_DEPLOY_M && alt <= ALT_CHUTE_DEPLOY_M) {
        next = FlightState::AEROBREAK_RELEASE;
        stateEntryMs = millis();
      }
      break;
    case FlightState::AEROBREAK_RELEASE:
      if ((millis() - stateEntryMs) >= 3000) next = FlightState::DESCENT;
      break;
    case FlightState::DESCENT:
      if (millis() - altBufMs >= 1000) { altBuffer[altBufIdx]=alt; altBufIdx=(altBufIdx+1)%5; altBufMs=millis(); }
      {
        float avg=0; for(int i=0;i<5;i++) avg+=altBuffer[i]; avg/=5.0f;
        if (avg < ALT_LANDED_M) {
          bool stable=true; for(int i=0;i<4;i++) if (fabs(altBuffer[i]-altBuffer[i+1])>0.5f) stable=false;
          if (stable) next = FlightState::IMPACT;
        }
      }
      break;
    default: break;
  }

  prevAlt = alt;
  return next;
}

float readEffectiveAltitude() {
  if (simMode && simActive) return simAlt;
  float a = 0.0f;
  if (g_sensors.mutex) xSemaphoreTake(g_sensors.mutex, (TickType_t)10);
  a = g_sensors.altitudeM - altitudeGroundOffset;
  if (g_sensors.mutex) xSemaphoreGive(g_sensors.mutex);
  return a;
}

void parseCommand(String line) {
  line.trim(); line.toUpperCase();
  if (line == "CMD,ARM" || line == "CMD,START_TX") { txEnabled = true; lastCmd = "ARM"; }
  else if (line == "CMD,STOP_TX") { txEnabled = false; lastCmd = "STOP_TX"; }
  else if (line == "CMD,CAL") { if (g_sensors.mutex) xSemaphoreTake(g_sensors.mutex, (TickType_t)10); altitudeGroundOffset = g_sensors.altitudeM; if (g_sensors.mutex) xSemaphoreGive(g_sensors.mutex); lastCmd = "CAL"; Serial.println("[INFO] Altimeter zeroed"); }
  else if (line == "CMD,SIM_ENABLE") { simMode = true; simActive = false; lastCmd = "SIM_ENABLE"; Serial.println("[INFO] SIM mode enabled — awaiting SIM_ACTIVATE"); }
  else if (line == "CMD,SIM_ACTIVATE") { if (simMode) { simActive = true; lastCmd = "SIM_ACTIVATE"; Serial.println("[INFO] SIM activated"); } }
  else if (line.startsWith("CMD,SIMP,")) { float p = line.substring(9).toFloat(); if (simMode && simActive && p>0.0f) simAlt = 44330.0f * (1.0f - powf(p / (SEA_LEVEL_HPA*100.0f), 0.1903f)); }
}

#ifndef NATIVE_TEST
void setup() {
  Serial.begin(TELEMETRY_BAUD);
  sensorManagerInit();
  currentState = FlightState::LAUNCH_PAD;
  lastTelemetryMs = millis();
  Serial.println("[INFO] INSpace CanSat Firmware booted");
}

void loop() {
  sensorManagerUpdate();

  if (Serial.available()) {
    String line = Serial.readStringUntil('\n');
    parseCommand(line);
  }

  float effAlt = readEffectiveAltitude();
  currentState = updateStateMachine(currentState, g_sensors);

  if (millis() - lastTelemetryMs >= 1000UL / TELEMETRY_HZ) {
    lastTelemetryMs = millis();
    packetCount++;
    const char* csv = formatTelemetryCSV(g_sensors, (uint8_t)currentState, simMode, lastCmd);
    if (txEnabled) Serial.println(csv);
  }
}
#endif
