#pragma once

#include "../common/IPlatform.h"

// ============================================================
// ESP32 Time Source - Direct Arduino millis/micros
// ============================================================

class TimeSourceESP32 : public ITimeSource {
public:
    TimeSourceESP32(const Platform::Config&) {}
    
    uint32_t millis() const override { return ::millis(); }
    uint32_t micros() const override { return ::micros(); }
    void delay(uint32_t ms) override { ::delay(ms); }
    void delayMicroseconds(uint32_t us) override { ::delayMicroseconds(us); }
};