# INSpace CanSat Firmware — INSP2025

## Hardware

Sensor | Interface | Library | Purpose
- BNO055 | I2C | Adafruit_BNO055 | Attitude (pitch/roll/yaw)
- BMP390 | I2C | Adafruit_BMP3XX | Pressure / altitude
- A3144  | Digital/IRQ | - | Hall RPM for momentum wheel
- SPS30  | I2C | SparkFun_SPS30 | Particulate matter (PM)
- SCD41  | I2C | SparkFun_SCD4x | CO2, temp, humidity
- MiCS-4514 | Analog | - | NO2/CO raw resistances
- MQ-135 | Analog | - | AQI proxy
- GPS (NavIC) | UART2 | TinyGPSPlus | Position / time

## Building

```bash
platformio run -e esp32dev       # compile
platformio run -e esp32dev -t upload  # flash
platformio test -e native        # unit tests
```

## Telemetry CSV Format

Index | Field | Unit | Example
1 | TEAM_ID | string | INSP2025
2 | MISSION_TIME | HH:MM:SS.ss | 00:01:23.45
3 | PACKET_COUNT | int | 123
4 | MODE | char (F/S) | F
5 | STATE | int | 2
6 | ALTITUDE_M | m | 123.45
7 | TEMP_C | °C | 20.5
8 | PRESSURE_PA | Pa | 101325
9 | VOLTAGE_V | V | 3.7
10 | GYRO_SPIN_DEG_S | deg/s | 360.0
11 | GPS_TIME | HHMMSS.ss | 123045.00
12 | GPS_LAT | deg | 12.345678
13 | GPS_LON | deg | 98.765432
14 | GPS_ALTITUDE_M | m | 50.0
15 | GPS_SATS | count | 7
16 | CMD_ECHO | string | ARM
17 | OPTIONAL_DATA | string | PM25:12.3,CO2:400,...

## State Machine

```mermaid
stateDiagram-v2
  [*] --> LAUNCH_WAIT
  LAUNCH_WAIT --> LAUNCH_DETECT: accel > 15 m/s² × 3
  LAUNCH_DETECT --> ASCENT: alt > 30m
  ASCENT --> AEROBREAK_RELEASE: alt ≤ 600m (descending)
  AEROBREAK_RELEASE --> DESCENT: +3 seconds
  DESCENT --> LANDED: alt < 5m, stable 5s
```

## SIM Mode

Enable simulation: send `CMD,SIM_ENABLE` via serial. Activate: `CMD,SIM_ACTIVATE`.
Inject pressure/altitude: `CMD,SIMP,<pressure_pa>` — device converts to altitude.

## Sensor Notes
- MiCS-4514 preheat: 3 minutes. NO2/CO report -1 until preheated.
- MQ-135 R0 = 76.63 Ω (recalibrate in clean air if needed).
- BNO055 calibration: `CAL` field in CSV reports sys calibration (0–3).
- GPS cold start: may take up to 60s for first fix; `gpsSats=0` until fix.

## Ground Station

WebSocket: `ws://localhost:8765`
Start backend:
```
source venv/bin/activate && python backend/main.py --port /dev/ttyUSB0
```
