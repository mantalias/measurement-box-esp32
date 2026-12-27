#include "imu_ahrs.h"
#include "config.h"
#include <Wire.h>
#include <MPU6050.h>
#include <Fusion.h>

#if ENABLE_MAGNETOMETER
#include <QMC5883LCompass.h>
static QMC5883LCompass compass;
#endif

static MPU6050 mpu(0x68);
static FusionAhrs ahrs;
static FusionOffset gyroOffsetTracker;
static FusionQuaternion mountTare    = {1.0f, 0.0f, 0.0f, 0.0f};
static FusionQuaternion mountTareInv = {1.0f, 0.0f, 0.0f, 0.0f};

static TaskHandle_t imuNotifyTarget = nullptr;
static uint32_t lastSampleUs = 0;

static float gyroBiasX = 0.0f;
static float gyroBiasY = 0.0f;
static float gyroBiasZ = 0.0f;

// Rotate a 3D vector by quaternion q: v' = q * v * q^-1
static FusionVector rotateVector(const FusionQuaternion q, const FusionVector v) {
    const FusionQuaternion vq = {0.0f, v.axis.x, v.axis.y, v.axis.z};
    const FusionQuaternion qInv = FusionQuaternionConjugate(q);
    const FusionQuaternion res = FusionQuaternionMultiply(FusionQuaternionMultiply(q, vq), qInv);
    return {res.element.x, res.element.y, res.element.z};
}

static void IRAM_ATTR onMPUInterrupt() {
    if (imuNotifyTarget != nullptr) {
        BaseType_t higherPriorityTaskWoken = pdFALSE;
        vTaskNotifyGiveFromISR(imuNotifyTarget, &higherPriorityTaskWoken);
        portYIELD_FROM_ISR(higherPriorityTaskWoken);
    }
}

bool initIMU() {
    mpu.initialize();
    if (!mpu.testConnection()) {
        return false;
    }

    mpu.setFullScaleAccelRange(MPU6050_ACCEL_FS_8);   // +/-8g (4096 LSB/g)
    mpu.setFullScaleGyroRange(MPU6050_GYRO_FS_500);   // +/-500 deg/s (65.5 LSB/dps)
    mpu.setDLPFMode(MPU6050_DLPF_BW_42);              // 42 Hz low-pass filter
    mpu.setRate(9);                                   // 1000 Hz / (1 + 9) = 100 Hz
    mpu.setIntDataReadyEnabled(false);

#if ENABLE_MAGNETOMETER
    compass.init();
    compass.setSmoothing(5, true);
#endif

    FusionOffsetInitialise(&gyroOffsetTracker, IMU_SAMPLE_HZ);
    FusionAhrsInitialise(&ahrs);

    const FusionAhrsSettings settings = {
        .convention = FusionConventionNed,
        .gain = 0.5f,
        .gyroscopeRange = 500.0f,
        .accelerationRejection = 10.0f,
        .magneticRejection = 10.0f,
        .recoveryTriggerPeriod = 5 * IMU_SAMPLE_HZ,
    };
    FusionAhrsSetSettings(&ahrs, &settings);

    return true;
}

void calibrateGyroAndTareChassis() {
    // 1. Measure stationary gyroscope zero-rate bias (500 samples @ 100 Hz = 5 s)
    int64_t sumGx = 0, sumGy = 0, sumGz = 0;
    int16_t ax, ay, az, gx, gy, gz;
    const int samples = 500;
    uint32_t nextTick = micros();

    for (int i = 0; i < samples; i++) {
        mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);
        sumGx += gx;
        sumGy += gy;
        sumGz += gz;
        nextTick += 10000;
        while ((int32_t)(micros() - nextTick) < 0) {
            taskYIELD();
        }
    }

    gyroBiasX = (float)sumGx / samples;
    gyroBiasY = (float)sumGy / samples;
    gyroBiasZ = (float)sumGz / samples;

    // 2. Settle AHRS on gravity for 1.5 s while aircraft sits level on bench
    FusionAhrsReset(&ahrs);
    for (int i = 0; i < 150; i++) {
        mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);
        FusionVector gyro = {
            ((float)gx - gyroBiasX) / GYRO_LSB_PER_DPS,
            ((float)gy - gyroBiasY) / GYRO_LSB_PER_DPS,
            ((float)gz - gyroBiasZ) / GYRO_LSB_PER_DPS
        };
        FusionVector accel = {
            (float)ax / ACCEL_LSB_PER_G,
            (float)ay / ACCEL_LSB_PER_G,
            (float)az / ACCEL_LSB_PER_G
        };
        FusionAhrsUpdateNoMagnetometer(&ahrs, gyro, accel, 0.01f);
        vTaskDelay(pdMS_TO_TICKS(10));
    }

    FusionQuaternion qInitial = FusionAhrsGetQuaternion(&ahrs);

#if ENABLE_MAGNETOMETER
    // Tare only roll & pitch (keep magnetic north yaw intact)
    FusionEuler eInit = FusionQuaternionToEuler(qInitial);
    mountTare = FusionEulerToQuaternion({eInit.angle.roll, eInit.angle.pitch, 0.0f});
#else
    mountTare = qInitial;
#endif
    mountTareInv = FusionQuaternionConjugate(mountTare);
}

void startIMUInterrupts(TaskHandle_t taskToNotify) {
    imuNotifyTarget = taskToNotify;
    pinMode(MPU_INT, INPUT);
    attachInterrupt(digitalPinToInterrupt(MPU_INT), onMPUInterrupt, RISING);
    mpu.getIntStatus();
    lastSampleUs = micros();
    mpu.setIntDataReadyEnabled(true);
}

void stepIMUAndAHRS(FlightState &state) {
    uint32_t nowUs = micros();
    float dt = (nowUs - lastSampleUs) * 1e-6f;
    lastSampleUs = nowUs;
    if (dt <= 0.0f || dt > 0.1f) {
        dt = 1.0f / (float)IMU_SAMPLE_HZ;
    }

    int16_t ax, ay, az, gx, gy, gz;
    mpu.getIntStatus();
    mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);

    FusionVector gyro = {
        ((float)gx - gyroBiasX) / GYRO_LSB_PER_DPS,
        ((float)gy - gyroBiasY) / GYRO_LSB_PER_DPS,
        ((float)gz - gyroBiasZ) / GYRO_LSB_PER_DPS
    };
    FusionVector accel = {
        (float)ax / ACCEL_LSB_PER_G,
        (float)ay / ACCEL_LSB_PER_G,
        (float)az / ACCEL_LSB_PER_G
    };
    gyro = FusionOffsetUpdate(&gyroOffsetTracker, gyro);

#if ENABLE_MAGNETOMETER
    compass.read();
    FusionVector mag = {
        ((float)compass.getX() - MAG_OFFSET_X) * MAG_SCALE_X,
        ((float)compass.getY() - MAG_OFFSET_Y) * MAG_SCALE_Y,
        ((float)compass.getZ() - MAG_OFFSET_Z) * MAG_SCALE_Z
    };
    FusionAhrsUpdate(&ahrs, gyro, accel, mag, dt);
#else
    FusionAhrsUpdateNoMagnetometer(&ahrs, gyro, accel, dt);
#endif

    // Apply chassis mounting tare:
    //   qChassis     = qWorld * q_{C<-S}^-1
    //   v_chassis    = q_{C<-S} * v_sensor * q_{C<-S}^-1
    FusionQuaternion qWorld   = FusionAhrsGetQuaternion(&ahrs);
    FusionQuaternion qChassis = FusionQuaternionMultiply(qWorld, mountTareInv);
    FusionEuler euler         = FusionQuaternionToEuler(qChassis);

    FusionVector gyroChassis  = rotateVector(mountTare, gyro);
    FusionVector accelChassis = rotateVector(mountTare, accel);

    state.timestamp_us   = nowUs;
    state.boot_ms        = millis();
    state.roll_deg       = euler.angle.roll;
    state.pitch_deg      = euler.angle.pitch;
    state.roll_rate_dps  = gyroChassis.axis.x;
    state.pitch_rate_dps = gyroChassis.axis.y;
    state.yaw_rate_dps   = gyroChassis.axis.z;

#if ENABLE_MAGNETOMETER
    state.yaw_deg = euler.angle.yaw;
    if (state.yaw_deg < 0.0f) state.yaw_deg += 360.0f;
#else
    if (state.gnss.fix_ok && state.gnss.ground_speed_mms > 3500) {
        state.yaw_deg = state.gnss.course_deg;
    } else {
        state.yaw_deg += gyroChassis.axis.z * dt;
        if (state.yaw_deg >= 360.0f) state.yaw_deg -= 360.0f;
        if (state.yaw_deg < 0.0f)    state.yaw_deg += 360.0f;
    }
#endif

    state.ax_g = accelChassis.axis.x;
    state.ay_g = accelChassis.axis.y;
    state.az_g = accelChassis.axis.z;
    state.g_force_total = sqrtf(accelChassis.axis.x * accelChassis.axis.x +
                                accelChassis.axis.y * accelChassis.axis.y +
                                accelChassis.axis.z * accelChassis.axis.z);
}