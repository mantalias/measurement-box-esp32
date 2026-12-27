#include "sd_logger.h"
#include "config.h"
#include <SPI.h>
#include <SD.h>

static SPIClass sdSPI(VSPI);
static File logFile;
static QueueHandle_t logQueue = nullptr;
static volatile bool loggingEnabled = false;
static volatile bool stopRequested  = false;
static volatile uint32_t droppedFrames = 0;
static volatile bool writeFailed = false;
static volatile uint32_t writerStackMinFree = 0;

static constexpr uint32_t SD_WRITER_STACK = 6144;
static constexpr size_t   SD_BATCH_COUNT  = 10;  // 10 * 52 B = 520 B per write

static uint8_t computeChecksum(const LogRecord &rec) {
    const uint8_t *bytes = reinterpret_cast<const uint8_t *>(&rec);
    uint8_t xorSum = 0;
    for (size_t i = 0; i < sizeof(LogRecord) - 1; i++) {
        xorSum ^= bytes[i];
    }
    return xorSum;
}

static bool flushBatch(LogRecord *batch, size_t &count) {
    if (count == 0) return true;
    const size_t bytesToWrite = count * sizeof(LogRecord);
    const size_t written = logFile.write(reinterpret_cast<const uint8_t *>(batch), bytesToWrite);
    count = 0;
    return (written == bytesToWrite);
}

static void handleWriteFailure() {
    loggingEnabled = false;
    logFile.close();
    writerStackMinFree = uxTaskGetStackHighWaterMark(nullptr);
    __sync_synchronize();
    writeFailed = true;
    vTaskDelete(nullptr);
}

// Pinned to Core 0 so microSD flash block erasures never stall Core 1
static void sdWriterTask(void *param) {
    LogRecord batch[SD_BATCH_COUNT];
    size_t batchCount = 0;
    uint16_t flushCounter = 0;

    while (true) {
        LogRecord rec;
        if (xQueueReceive(logQueue, &rec, pdMS_TO_TICKS(50)) == pdTRUE) {
            if (logFile) {
                batch[batchCount++] = rec;
                flushCounter++;

                if (batchCount >= SD_BATCH_COUNT) {
                    if (!flushBatch(batch, batchCount)) {
                        handleWriteFailure();
                    }
                }

                if (flushCounter >= SD_FLUSH_EVERY) {
                    if (!flushBatch(batch, batchCount)) {
                        handleWriteFailure();
                    }
                    logFile.flush();
                    flushCounter = 0;
                }
            }
        }

        if (stopRequested) {
            bool drainOk = true;
            if (logFile) {
                while (xQueueReceive(logQueue, &rec, 0) == pdTRUE) {
                    batch[batchCount++] = rec;
                    if (batchCount >= SD_BATCH_COUNT) {
                        if (!flushBatch(batch, batchCount)) {
                            drainOk = false;
                            break;
                        }
                    }
                }
                if (drainOk && !flushBatch(batch, batchCount)) {
                    drainOk = false;
                }
                if (drainOk) {
                    logFile.flush();
                }
                logFile.close();
            }
            loggingEnabled = false;
            writerStackMinFree = uxTaskGetStackHighWaterMark(nullptr);
            if (!drainOk) {
                writeFailed = true;
            }
            __sync_synchronize();
            stopRequested = false;
            vTaskDelete(nullptr);
        }
    }
}

bool initSDLogger() {
    pinMode(SD_CS, OUTPUT);
    digitalWrite(SD_CS, HIGH);
    sdSPI.begin(SD_SCK, SD_MISO, SD_MOSI, -1);

    if (!SD.begin(SD_CS, sdSPI, 10000000)) {
        return false;
    }

    char filename[32];
    bool opened = false;
    for (int i = 0; i < 1000; i++) {
        snprintf(filename, sizeof(filename), "/flight_%03d.bin", i);
        if (!SD.exists(filename)) {
            logFile = SD.open(filename, FILE_WRITE);
            if (logFile) {
                opened = true;
                Serial.printf("Logging to %s\n", filename);
            }
            break;
        }
    }

    if (!opened) {
        return false;
    }

    LogHeader hdr = {
        {'A', 'T', 'L', 'S'},
        2,
        sizeof(LogRecord),
        IMU_SAMPLE_HZ,
        (uint16_t)((ENABLE_MAGNETOMETER ? 1 : 0) | (ENABLE_POWER_SENSOR ? 2 : 0))
    };
    if (logFile.write((const uint8_t *)&hdr, sizeof(LogHeader)) != sizeof(LogHeader)) {
        logFile.close();
        return false;
    }
    logFile.flush();

    logQueue = xQueueCreate(SD_QUEUE_LEN, sizeof(LogRecord));
    if (!logQueue) {
        logFile.close();
        return false;
    }

    writeFailed = false;
    droppedFrames = 0;
    stopRequested = false;
    writerStackMinFree = 0;
    loggingEnabled = true;

    if (xTaskCreatePinnedToCore(sdWriterTask, "SDWriter", SD_WRITER_STACK, nullptr, 1, nullptr, 0) != pdPASS) {
        loggingEnabled = false;
        logFile.close();
        vQueueDelete(logQueue);
        logQueue = nullptr;
        return false;
    }

    return true;
}

void queueLogRecord(const FlightState &state) {
    if (!loggingEnabled || !logQueue) {
        return;
    }

    LogRecord rec;
    rec.timestamp_us     = state.timestamp_us;
    rec.gps_itow_ms      = state.gnss.itow_ms;
    rec.pitch_deg        = state.pitch_deg;
    rec.roll_deg         = state.roll_deg;
    rec.yaw_deg          = state.yaw_deg;
    rec.g_force_total    = state.g_force_total;
    rec.latitude_deg7    = state.gnss.latitude_deg7;
    rec.longitude_deg7   = state.gnss.longitude_deg7;
    rec.altitude_msl_mm  = state.gnss.altitude_msl_mm;
    rec.ground_speed_mms = state.gnss.ground_speed_mms;
    rec.vel_down_mms     = state.gnss.vel_down_mms;
    rec.voltage_mv       = state.power.voltage_mv;
    rec.current_ma       = state.power.current_ma;
    rec.num_sv           = state.gnss.num_sv;
    rec.checksum         = computeChecksum(rec);

    if (xQueueSend(logQueue, &rec, 0) != pdTRUE) {
        droppedFrames++;
    }
}

void stopSDLogger() {
    if (!loggingEnabled) return;
    loggingEnabled = false;
    __sync_synchronize();
    stopRequested = true;
    uint32_t start = millis();
    while (stopRequested && !writeFailed && (millis() - start < 2000)) {
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

uint32_t getDroppedLogFrames() {
    return droppedFrames;
}

bool sdWriteFailed() {
    return writeFailed;
}

uint32_t getSDWriterStackMinFree() {
    return writerStackMinFree;
}