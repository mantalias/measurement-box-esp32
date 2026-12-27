#include "power_monitor.h"
#include "config.h"

void initPowerMonitor() {
#if ENABLE_POWER_SENSOR
    analogReadResolution(12);
    analogSetPinAttenuation(VOLT_ADC_PIN, ADC_11db);
    analogSetPinAttenuation(CURR_ADC_PIN, ADC_11db);
#endif
}

void readPowerMonitor(PowerData &power) {
#if ENABLE_POWER_SENSOR
    uint32_t voltPinMv = 0;
    uint32_t currPinMv = 0;
    for (int i = 0; i < 16; i++) {
        voltPinMv += analogReadMilliVolts(VOLT_ADC_PIN);
        currPinMv += analogReadMilliVolts(CURR_ADC_PIN);
    }
    voltPinMv >>= 4;
    currPinMv >>= 4;

    float packMv = (float)voltPinMv * VOLT_DIVIDER_RATIO;
    float amps   = ((float)currPinMv - CURR_ZERO_MV) / CURR_MV_PER_AMP;

    static float filtVoltMv = 0.0f;
    static float filtCurrMa = 0.0f;
    filtVoltMv = (filtVoltMv == 0.0f) ? packMv : (0.9f * filtVoltMv + 0.1f * packMv);
    filtCurrMa = 0.85f * filtCurrMa + 0.15f * (amps * 1000.0f);

    power.voltage_mv = (uint16_t)constrain(filtVoltMv, 0.0f, 65000.0f);
    power.current_ma = (int32_t)filtCurrMa;
#else
    power.voltage_mv = 0;
    power.current_ma = 0;
#endif
}