#pragma once
#include <Arduino.h>
#include "types.h"

bool initSDLogger();
void queueLogRecord(const FlightState &state);
void stopSDLogger();
uint32_t getDroppedLogFrames();
bool sdWriteFailed();               // true if a write to the card failed mid-flight
uint32_t getSDWriterStackMinFree(); // min free stack (bytes) of the writer task, valid after it exits