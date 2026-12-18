#pragma once

#include "../common/IPlatform.h"
#include "PinpointESP32Wrapper.h"

using namespace Platform;

// ============================================================
// ESP32 Pose Provider - Wrapper around PinpointESP32Wrapper
// Conforms to IPoseProvider interface
// ============================================================

class PoseProviderESP32 : public IPoseProvider {
public:
    explicit PoseProviderESP32(const Config& config) 
        : _config(config), _pinpoint(), _lastError(0) {}
    
    ~PoseProviderESP32() override = default;
    
    bool begin() override {
        if (!_pinpoint.begin(Wire, _config.pinpointSda, _config.pinpointScl, _config.pinpointFreq)) {
            return false;
        }
        
        // Configure Pinpoint (match FTC PinpointConfig)
        _pinpoint.setOffsets(_config.pinpointOffsetX, _config.pinpointOffsetY);
        _pinpoint.setEncoderDirections(false, true);  // X: REVERSED, Y: FORWARD
        _pinpoint.setEncoderResolution(19.89436789f); // 4-Bar Pod mm/tick
        
        // Wait for Pinpoint ready
        for (int i = 0; i < 50; i++) {
            PinpointData d = _pinpoint.readBulk();
            if (d.ready) break;
            delay(20);
        }
        return true;
    }
    
    PinpointData read() override {
        PinpointData data = _pinpoint.readBulk();
        // readBulk already returns Platform::PinpointData with correct format
        return data;
    }
    
    void setOrigin(const Pose2D& origin) override {
        _pinpoint.setOrigin(origin.x, origin.y, origin.heading);
    }
    
    void setOffset(float x_mm, float y_mm) override {
        _pinpoint.setOffsets(x_mm, y_mm);
    }
    
    void setEncoderDirections(bool xForward, bool yForward) override {
        _pinpoint.setEncoderDirections(xForward, yForward);
    }
    
    int getLastError() const override {
        return _pinpoint.getLastError();
    }

private:
    Config _config;
    PinpointESP32Wrapper _pinpoint;
    int _lastError;
};