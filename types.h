#pragma once
#include <Arduino.h>

struct GnssData {
    bool     fix_ok;
    uint8_t  num_sv;
    uint32_t itow_ms;
    int32_t  latitude_deg7;     // deg * 1e7
    int32_t  longitude_deg7;    // deg * 1e7
    int32_t  altitude_msl_mm;   // mm above MSL
    int32_t  altitude_rel_mm;   // mm above launch point
    int32_t  ground_speed_mms;  // mm/s
    int32_t  vel_north_mms;     // mm/s
    int32_t  vel_east_mms;      // mm/s
    int32_t  vel_down_mms;      // mm/s
    float    course_deg;        // 0..360 deg
};

struct PowerData {
    uint16_t voltage_mv;
    int32_t  current_ma;
};

struct FlightState {
    uint32_t boot_ms;
    uint32_t timestamp_us;

    // Attitude (chassis-aligned, degrees & deg/s)
    float pitch_deg;
    float roll_deg;
    float yaw_deg;
    float roll_rate_dps;
    float pitch_rate_dps;
    float yaw_rate_dps;

    // Specific force (g)
    float ax_g;
    float ay_g;
    float az_g;
    float g_force_total;

    // Subsystems
    GnssData  gnss;
    PowerData power;

    // System health
    bool     logging_active;
    uint32_t sd_dropped_frames;
};

// 12-byte header written once at byte 0 of /flight_XXX.bin
struct __attribute__((packed)) LogHeader {
    char     magic[4];        // "ATLS"
    uint16_t version;         // 2
    uint16_t record_size;     // sizeof(LogRecord) = 52
    uint16_t sample_rate_hz;  // 100
    uint16_t flags;           // bit0: mag enabled, bit1: power enabled
};

// 52-byte binary record queued at 100 Hz to Core 0
struct __attribute__((packed)) LogRecord {
    uint32_t timestamp_us;
    uint32_t gps_itow_ms;
    float    pitch_deg;
    float    roll_deg;
    float    yaw_deg;
    float    g_force_total;
    int32_t  latitude_deg7;
    int32_t  longitude_deg7;
    int32_t  altitude_msl_mm;
    int32_t  ground_speed_mms;
    int32_t  vel_down_mms;
    uint16_t voltage_mv;
    int32_t  current_ma;
    uint8_t  num_sv;
    uint8_t  checksum;        // XOR checksum across bytes 0..50
};