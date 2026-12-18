#pragma once

#include "platform/common/IPlatform.h"

// ============================================================
// Webots Time Source - Simulation Time
// ============================================================

class TimeSourceWebots : public ITimeSource {
public:
    TimeSourceWebots(const Platform::Config&) : _simTime(0) {}
    
    uint32_t millis() const override { return _simTime; }
    uint32_t micros() const override { return _simTime * 1000; }
    void delay(uint32_t ms) override { _simTime += ms; }
    void delayMicroseconds(uint32_t us) override { _simTime += us / 1000; }
    
    void setSimTime(uint32_t time) { _simTime = time; }
    void advanceTime(uint32_t ms) { _simTime += ms; }

private:
    uint32_t _simTime;
};