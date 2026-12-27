#pragma once
#include <Arduino.h>
#include "types.h"

void initTelemetry();
void sendTelemetry(const FlightState &state, bool newGnssPacket, bool forceHeartbeat = false);