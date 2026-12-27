#include "gnss.h"
#include "config.h"
#include <SparkFun_u-blox_GNSS_v3.h>

static SFE_UBLOX_GNSS_SERIAL myGNSS;
static bool homeSet = false;
static int32_t homeAltMslMm = 0;

bool initGNSS() {
    const uint32_t bauds[] = { GPS_BAUD, 38400, 9600 };
    bool connected = false;
    bool firstAttempt = true;

    for (uint32_t b : bauds) {
        if (!firstAttempt) {
            Serial2.end();
        }
        firstAttempt = false;

        Serial2.begin(b, SERIAL_8N1, GPS_RX, GPS_TX);
        delay(50);
        if (myGNSS.begin(Serial2)) {
            if (b != GPS_BAUD) {
                myGNSS.setSerialRate(GPS_BAUD);
                delay(100);
                Serial2.end();
                Serial2.begin(GPS_BAUD, SERIAL_8N1, GPS_RX, GPS_TX);
                delay(50);
                connected = myGNSS.begin(Serial2);
            } else {
                connected = true;
            }
            if (connected) break;
        }
    }

    if (!connected) {
        return false;
    }

    myGNSS.setUART1Output(COM_TYPE_UBX);
    myGNSS.setNavigationFrequency(GNSS_RATE_HZ);
    myGNSS.setDynamicModel(DYN_MODEL_AIRBORNE4g);
    myGNSS.setAutoPVT(true);
    return true;
}

void waitFor3DFix(GnssData &gnss) {
    // Discard stale bytes buffered while waiting for button & gyro calibration
    while (Serial2.available()) {
        Serial2.read();
    }

    while (true) {
        if (pollGNSS(gnss) && gnss.fix_ok && gnss.num_sv >= 5) {
            const uint8_t fixType = myGNSS.getFixType();
            if (fixType == 3 || fixType == 4) {  // 3D fix or GNSS+DR
                break;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

bool pollGNSS(GnssData &gnss) {
    if (!myGNSS.getPVT()) {
        return false;
    }

    gnss.fix_ok  = myGNSS.getGnssFixOk();
    gnss.num_sv  = myGNSS.getSIV();
    // Αν το compile βγάλει error στο getGPSTOW(), άλλαξέ το σε myGNSS.getTimeOfWeek()
    gnss.itow_ms = myGNSS.getGPSTOW();

    if (gnss.fix_ok) {
        gnss.latitude_deg7    = myGNSS.getLatitude();
        gnss.longitude_deg7   = myGNSS.getLongitude();
        gnss.altitude_msl_mm  = myGNSS.getAltitudeMSL();
        gnss.ground_speed_mms = myGNSS.getGroundSpeed();
        gnss.vel_north_mms    = myGNSS.getNedNorthVel();
        gnss.vel_east_mms     = myGNSS.getNedEastVel();
        gnss.vel_down_mms     = myGNSS.getNedDownVel();
        // Course Over Ground (0..360 deg), valid in standard GNSS modules
        gnss.course_deg       = (float)myGNSS.getHeading() * 1e-5f;
        if (gnss.course_deg < 0.0f)    gnss.course_deg += 360.0f;
        if (gnss.course_deg >= 360.0f) gnss.course_deg -= 360.0f;

        if (!homeSet && gnss.num_sv >= 6) {
            homeAltMslMm = gnss.altitude_msl_mm;
            homeSet = true;
        }
        gnss.altitude_rel_mm = homeSet ? (gnss.altitude_msl_mm - homeAltMslMm) : 0;
    } else {
        // Clear stale fix values so logs never look like a frozen flight path
        gnss.latitude_deg7    = 0;
        gnss.longitude_deg7   = 0;
        gnss.altitude_msl_mm  = 0;
        gnss.altitude_rel_mm  = 0;
        gnss.ground_speed_mms = 0;
        gnss.vel_north_mms    = 0;
        gnss.vel_east_mms     = 0;
        gnss.vel_down_mms     = 0;
        gnss.course_deg       = 0.0f;
    }

    return true;
}