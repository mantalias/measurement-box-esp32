#pragma once
#include <Arduino.h>

void initFeedback();
void beepSuccess();
void beepError();
void beepReady();
void beepLogClosed();

void waitForStartButton();
bool checkStopLongPress(uint32_t holdMs = 1500);