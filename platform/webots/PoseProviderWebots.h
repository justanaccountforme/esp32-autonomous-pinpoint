#pragma once

#include "platform/common/IPlatform.h"

// ============================================================
// Webots Pose Provider - Simulation Stub
// Matches ESP32 interface for identical test code
// ============================================================

class PoseProviderWebots : public IPoseProvider {
public:
    explicit PoseProviderWebots(const Platform::Config& config) : _config(config) {}
    
    bool begin() override {
        _simTime = 0;
        _pose = {0, 0, 0};
        return true;
    }
    
    PinpointData read() override {
        PinpointData data;
        data.timestamp_ms = _simTime;
        data.pose = _pose;
        data.velocity = {0, 0, 0};
        data.ready = true;
        data.crcError = false;
        data.i2cError = false;
        return data;
    }
    
    void setOrigin(const Pose2D& origin) override {
        _pose = origin;
    }
    
    void setOffset(float x_mm, float y_mm) override {
        _offsetX = x_mm;
        _offsetY = y_mm;
    }
    
    void setEncoderDirections(bool xForward, bool yForward) override {
        _xForward = xForward;
        _yForward = yForward;
    }
    
    int getLastError() const override { return 0; }
    
    // Simulation-specific: update pose from Webots
    void updateSimPose(const Pose2D& pose, uint32_t simTime) {
        _pose = pose;
        _simTime = simTime;
    }

private:
    Platform::Config _config;
    Pose2D _pose;
    float _offsetX = 0, _offsetY = 0;
    bool _xForward = true, _yForward = true;
    uint32_t _simTime = 0;
};