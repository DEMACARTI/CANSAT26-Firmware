#pragma once

#ifndef NATIVE_TEST
#include <Arduino.h>
#endif

// I2C bus pins
#define PIN_I2C_SDA            21
#define PIN_I2C_SCL            22

// I2C addresses
#define ADDR_BNO055            0x28
#define ADDR_BMP390            0x77

// Pin assignments
#define PIN_HALL               34
#define PIN_MICS_HEATER        33
#define PIN_MICS_NO2           35
#define PIN_MICS_CO            32
#define PIN_MQ135              36
#define PIN_GPS_RX             16
#define PIN_GPS_TX             17

// Legacy pin aliases
#define PIN_GNSS_RX            PIN_GPS_RX
#define PIN_GNSS_TX            PIN_GPS_TX
#define PIN_XBEE_TX            1
#define PIN_XBEE_RX            3
#define PIN_SD_CS              5
#define PIN_SD_SCK             18
#define PIN_SD_MISO            19
#define PIN_SD_MOSI            23
#define PIN_SERVO              25
#define PIN_GYRO_PWM           26
#define PIN_UV                 39
#define PIN_VBAT               35
#define PIN_BEACON             4
#define PIN_STATUS_LED         2

// Telemetry
#define TELEMETRY_HZ           1
#define TELEMETRY_BAUD         115200

// Altitudes
#define ALT_CHUTE_DEPLOY_M     600.0f
#define ALT_LAUNCH_DETECT_M    30.0f
#define ALT_LANDED_M           5.0f
#define SEA_LEVEL_HPA          1013.25f

// Legacy altitude constants
#define ALTITUDE_MAIN_DEPLOY   ALT_CHUTE_DEPLOY_M
#define ALTITUDE_IMPACT        ALT_LANDED_M
#define ALT_MOVING_AVG_N       5

// IMU
#define LAUNCH_ACCEL_THRESHOLD 15.0f

// Legacy IMU constants
#define ACCEL_LAUNCH_THRESH    LAUNCH_ACCEL_THRESHOLD
#define ACCEL_EJECTION_THRESH  5.0f

// Gas sensors
#define MICS_PREHEAT_MS        180000UL
#define MQ135_R0               76.63f

// Team
#ifndef TEAM_ID
#define TEAM_ID                "INSP2025"
#endif

// SIM mode
#define SIM_BAUD               115200

// Legacy constants used elsewhere
#define GYRO_TARGET_PWM        180
#define SERVO_LOCKED_DEG       0
#define SERVO_RELEASE_DEG      90
#define NVS_PERSIST_INTERVAL   10
#define VBAT_DIVIDER_RATIO     2.0f
#define UV_MV_PER_INDEX        100.0f
#define SD_FILENAME            "/Flight_INSP2025.csv"
#define CSV_HEADER             "TEAM_ID,MISSION_TIME,PACKET_COUNT,MODE,STATE,ALTITUDE_M,TEMP_C,PRESSURE_PA,VOLTAGE_V,GYRO_SPIN_DEG_S,GPS_TIME,GPS_LAT,GPS_LON,GPS_ALTITUDE_M,GPS_SATS,CMD_ECHO,OPTIONAL_DATA\r\n"
