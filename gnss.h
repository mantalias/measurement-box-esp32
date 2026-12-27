#pragma once
#include <Arduino.h>
#include "types.h"

bool initGNSS();
void waitFor3DFix(GnssData &gnss);
bool pollGNSS(GnssData &gnss);