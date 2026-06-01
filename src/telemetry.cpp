#include <cstdio>
#include <cstring>
#include "../include/telemetry.h"
#include "../include/config.h"

static char s_csv_buf[512];

const char* formatTelemetryCSV(const SensorData& s, uint8_t state, bool simMode, const char* lastCmd) {
  // MODE
  char mode = simMode ? 'S' : 'F';

  // GPS time - not available here; leave empty
  const char* gps_time = "";

  // OPTIONAL_DATA packed
  char optional[256];
  snprintf(optional, sizeof(optional), "PM25:%.1f,CO2:%u,NO2:%.0f,CO:%.0f,AQI:%.0f,PM1:%.1f,PM4:%.1f,PM10:%.1f,HUMIDITY:%.1f,SCDTEMP:%.1f,IMU_P:%.1f,IMU_R:%.1f,IMU_Y:%.1f,CAL:%d,FIX:%d",
           s.pm2_5, (unsigned)s.co2Ppm, s.no2Resistance, s.coResistance, s.aqiProxy,
           s.pm1_0, s.pm4_0, s.pm10, s.scdHumidPct, s.scdTempC,
           s.pitch, s.roll, s.yaw, (s.imuCalibrated?1:0), (s.gpsFixQuality));

  // mission time placeholder
  const char* mission_time = "00:00:00.00";

  snprintf(s_csv_buf, sizeof(s_csv_buf), "%s,%s,0,%c,%u,%.2f,%.2f,%.2f,%.2f,%.1f,%s,%.6f,%.6f,%.2f,%u,%s,%s\r\n",
           TEAM_ID,
           mission_time,
           mode,
           (unsigned)state,
           s.altitudeM,
           s.tempC,
           s.pressurePa,
           0.0f,
           s.gyroSpinDegPerSec,
           gps_time,
           s.gpsLat,
           s.gpsLon,
           s.gpsAltM,
           (unsigned)s.gpsSats,
           lastCmd?lastCmd:"",
           optional);

  return s_csv_buf;
}
