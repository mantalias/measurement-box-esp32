#pragma once
#include <Arduino.h>
#include "types.h"

bool initIMU();
void calibrateGyroAndTareChassis();
void startIMUInterrupts(TaskHandle_t taskToNotify);
void stepIMUAndAHRS(FlightState &state);