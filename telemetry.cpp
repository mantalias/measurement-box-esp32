#include "telemetry.h"
#include "config.h"

#if ENABLE_MAVLINK_TELEM
#include <mavlink.h>

static void writeMavlinkMsg(const mavlink_message_t &msg) {
    uint8_t buf[MAVLINK_MAX_PACKET_LEN];
    uint16_t len = mavlink_msg_to_send_buffer(buf, &msg);
    Serial1.write(buf, len);
}
#endif

void initTelemetry() {
#if ENABLE_MAVLINK_TELEM
    Serial1.begin(MLRS_BAUD, SERIAL_8N1, MLRS_RX, MLRS_TX);
#endif
}

void sendTelemetry(const FlightState &state, bool newGnssPacket, bool forceHeartbeat) {
#if ENABLE_MAVLINK_TELEM
    static uint32_t lastHeartbeatMs = 0;
    static uint32_t lastAttitudeMs  = 0;
    static uint32_t lastBatteryMs   = 0;

    uint32_t now = millis();
    mavlink_message_t msg;

    // 1. HEARTBEAT at 1 Hz (or immediately on state transition)
    if (forceHeartbeat || (now - lastHeartbeatMs >= 1000)) {
        lastHeartbeatMs = now;
        uint8_t baseMode = state.logging_active ? MAV_MODE_FLAG_SAFETY_ARMED : 0;
        mavlink_msg_heartbeat_pack(
            MAV_SYS_ID, MAV_COMP_ID, &msg,
            MAV_TYPE_FIXED_WING,
            MAV_AUTOPILOT_GENERIC,
            baseMode,
            0,
            MAV_STATE_ACTIVE
        );
        writeMavlinkMsg(msg);
    }

    // 2. ATTITUDE at 20 Hz for artificial horizon & 3D IRIS STL preview
    if (now - lastAttitudeMs >= 50) {
        lastAttitudeMs = now;
        constexpr float DEG2RAD = 0.0174532925f;
        mavlink_msg_attitude_pack(
            MAV_SYS_ID, MAV_COMP_ID, &msg,
            now,
            state.roll_deg * DEG2RAD,
            state.pitch_deg * DEG2RAD,
            state.yaw_deg * DEG2RAD,
            state.roll_rate_dps * DEG2RAD,
            state.pitch_rate_dps * DEG2RAD,
            state.yaw_rate_dps * DEG2RAD
        );
        writeMavlinkMsg(msg);
    }

    // 3. GLOBAL_POSITION_INT + VFR_HUD whenever a 10 Hz GNSS fix arrives
    if (newGnssPacket && state.gnss.fix_ok) {
        uint16_t hdgCdeg = (uint16_t)(state.yaw_deg * 100.0f);
        mavlink_msg_global_position_int_pack(
            MAV_SYS_ID, MAV_COMP_ID, &msg,
            now,
            state.gnss.latitude_deg7,
            state.gnss.longitude_deg7,
            state.gnss.altitude_msl_mm,
            state.gnss.altitude_rel_mm,
            (int16_t)(state.gnss.vel_north_mms / 10),
            (int16_t)(state.gnss.vel_east_mms / 10),
            (int16_t)(state.gnss.vel_down_mms / 10),
            hdgCdeg
        );
        writeMavlinkMsg(msg);

        float groundSpeedMs = (float)state.gnss.ground_speed_mms * 0.001f;
        float altMslM       = (float)state.gnss.altitude_msl_mm * 0.001f;
        float climbMs       = -(float)state.gnss.vel_down_mms * 0.001f;

        mavlink_msg_vfr_hud_pack(
            MAV_SYS_ID, MAV_COMP_ID, &msg,
            0.0f,          // Airspeed = 0 (no Pitot tube)
            groundSpeedMs,
            (int16_t)state.yaw_deg,
            0,
            altMslM,
            climbMs
        );
        writeMavlinkMsg(msg);
    }

    // 4. SYS_STATUS at 2 Hz for pack voltage & 30 A current bar
    if (now - lastBatteryMs >= 500) {
        lastBatteryMs = now;
        mavlink_msg_sys_status_pack(
            MAV_SYS_ID, MAV_COMP_ID, &msg,
            0, 0, 0,
            0,
            state.power.voltage_mv,
            (int16_t)(state.power.current_ma / 10), // MAVLink units: 10 mA
            -1,
            0, 0, 0, 0, 0, 0
        );
        writeMavlinkMsg(msg);
    }
#endif
}