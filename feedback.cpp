#include "feedback.h"
#include "config.h"

void initFeedback() {
    pinMode(BTN_PIN, INPUT_PULLUP);
    pinMode(BUZZER_PIN, OUTPUT);
    digitalWrite(BUZZER_PIN, LOW);
}

void beepSuccess() {
    digitalWrite(BUZZER_PIN, HIGH);
    vTaskDelay(pdMS_TO_TICKS(180));
    digitalWrite(BUZZER_PIN, LOW);
}

void beepError() {
    for (int i = 0; i < 15; i++) {
        digitalWrite(BUZZER_PIN, HIGH);
        vTaskDelay(pdMS_TO_TICKS(90));
        digitalWrite(BUZZER_PIN, LOW);
        vTaskDelay(pdMS_TO_TICKS(90));
    }
}

void beepReady() {
    digitalWrite(BUZZER_PIN, HIGH);
    vTaskDelay(pdMS_TO_TICKS(1500));
    digitalWrite(BUZZER_PIN, LOW);
}

void beepLogClosed() {
    for (int i = 0; i < 3; i++) {
        digitalWrite(BUZZER_PIN, HIGH);
        vTaskDelay(pdMS_TO_TICKS(120));
        digitalWrite(BUZZER_PIN, LOW);
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

void waitForStartButton() {
    while (digitalRead(BTN_PIN) == HIGH) {
        vTaskDelay(pdMS_TO_TICKS(25));
    }
    vTaskDelay(pdMS_TO_TICKS(50)); // Debounce
    while (digitalRead(BTN_PIN) == LOW) {
        vTaskDelay(pdMS_TO_TICKS(25));
    }
}

bool checkStopLongPress(uint32_t holdMs) {
    static uint32_t pressStart = 0;
    if (digitalRead(BTN_PIN) == LOW) {
        if (pressStart == 0) {
            pressStart = millis();
        } else if (millis() - pressStart >= holdMs) {
            pressStart = 0;
            return true;
        }
    } else {
        pressStart = 0;
    }
    return false;
}