#pragma once
#include <Arduino.h>

// ============================================================================
// FEATURE TOGGLES (Roadmap Goals 1 -> 2 -> 3)
// ============================================================================
#define ENABLE_MAGNETOMETER   0   // Goal 2: Set to 1 once QMC5883L is wired & calibrated
#define ENABLE_POWER_SENSOR   0   // Goal 3: Set to 1 once voltage divider & Hall/shunt are wired
#define ENABLE_MAVLINK_TELEM  0   // Stream MAVLink v2 over mLRS UART to Python ground station

// ============================================================================
// HARDWARE PINS (Preserved from your wiring)
// ============================================================================
static constexpr int I2C_SDA       = 32;  // MPU6050 (+ optional QMC5883L)
static constexpr int I2C_SCL       = 33;
static constexpr uint32_t I2C_HZ   = 400000;

static constexpr int SD_SCK        = 18;
static constexpr int SD_MISO       = 19;
static constexpr int SD_MOSI       = 23;
static constexpr int SD_CS         = 5;

static constexpr int BTN_PIN       = 13;  // Active-LOW with internal pull-up
static constexpr int MPU_INT       = 4;   // MPU6050 Data Ready interrupt
static constexpr int BUZZER_PIN    = 2;

static constexpr int GPS_TX        = 17;  // ESP32 TX -> GNSS RX
static constexpr int GPS_RX        = 16;  // ESP32 RX <- GNSS TX
static constexpr uint32_t GPS_BAUD = 115200;

// mLRS 868 MHz Telemetry UART (Serial1)
static constexpr int MLRS_TX       = 25;  // ESP32 TX -> mR900-30 RX
static constexpr int MLRS_RX       = 26;  // ESP32 RX <- mR900-30 TX
static constexpr uint32_t MLRS_BAUD = 57600;

// Goal 3: Analog Voltage & Series Current Inputs (ESP32 ADC1 input-only pins)
static constexpr int VOLT_ADC_PIN  = 34;
static constexpr int CURR_ADC_PIN  = 35;

// ============================================================================
// TASK & SAMPLING RATES
// ============================================================================
static constexpr uint16_t IMU_SAMPLE_HZ   = 100;  // 1 kHz / (1 + 9) = 100 Hz
static constexpr uint8_t  GNSS_RATE_HZ    = 10;   // 10 Hz UBX PVT
static constexpr uint32_t TELEM_PERIOD_MS = 50;   // 20 Hz GNSS/ADC/MAVLink loop
static constexpr uint16_t SD_QUEUE_LEN    = 256;  // ~2.56 seconds buffer on Core 0
static constexpr uint16_t SD_FLUSH_EVERY  = 100;  // Flush every 1.0 s on Core 0

// ============================================================================
// SENSOR SCALES & CALIBRATION CONSTANTS
// ============================================================================
// MPU6050: +/-8g accel (4096 LSB/g), +/-500 deg/s gyro (65.5 LSB/(deg/s))
static constexpr float ACCEL_LSB_PER_G  = 4096.0f;
static constexpr float GYRO_LSB_PER_DPS = 65.5f;

// Goal 2: Magnetometer hard-iron offsets & soft-iron scales
static constexpr float MAG_OFFSET_X = 0.0f;
static constexpr float MAG_OFFSET_Y = 0.0f;
static constexpr float MAG_OFFSET_Z = 0.0f;
static constexpr float MAG_SCALE_X  = 1.0f;
static constexpr float MAG_SCALE_Y  = 1.0f;
static constexpr float MAG_SCALE_Z  = 1.0f;

// Goal 3: Series Power Calibration
// Example: 100k/10k divider => ratio 11.0; ACS758-100B Hall => 20.0 mV/A @ 1650 mV zero
static constexpr float VOLT_DIVIDER_RATIO = 11.0f;
static constexpr float CURR_ZERO_MV       = 1650.0f;
static constexpr float CURR_MV_PER_AMP    = 20.0f;

// ============================================================================
// MAVLINK IDS
// ============================================================================
static constexpr uint8_t MAV_SYS_ID  = 1;
static constexpr uint8_t MAV_COMP_ID = 1;