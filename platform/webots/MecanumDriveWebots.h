#pragma once

#include "platform/common/IPlatform.h"
#include <Eigen/Dense>

// ============================================================
// Webots Mecanum Drive - Simulation Stub
// Same kinematics as ESP32, no hardware I/O
// ============================================================

class MecanumDriveWebots : public IMecanumDrive {
public:
    explicit MecanumDriveWebots(const Platform::Config& config) : _config(config) {
        // Same IK matrix as ESP32
        float L = (_config.trackWidth + _config.wheelbase) * 0.5f;
        float R = _config.wheelRadius;
        
        _ikMatrix << 
            1.0f/R, -1.0f/R, -L/R,
            1.0f/R,  1.0f/R,  L/R,
            1.0f/R,  1.0f/R, -L/R,
            1.0f/R, -1.0f/R,  L/R;
        
        _motorDirs << -1.0f, 1.0f, -1.0f, 1.0f;
    }
    
    void begin() override {
        _lastCmd = {0, 0, 0};
    }
    
    void setVelocity(const ChassisVel& vel) override {
        _lastCmd = vel;
        // In sim, we just store the command
        // Webots robot controller reads this via getLastCommand()
    }
    
    void stop() override {
        _lastCmd = {0, 0, 0};
    }
    
    void setWheelPIDs(const WheelPID pids[4]) override {
        for (int i = 0; i < 4; i++) _wheelPIDs[i] = pids[i];
    }
    
    WheelSpeeds inverseKinematics(const ChassisVel& vel) const override {
        Eigen::Vector3f v = vel.toVector();
        Eigen::Vector4f wheelSpeeds = _ikMatrix * v;
        wheelSpeeds = wheelSpeeds.cwiseProduct(_motorDirs);
        
        float maxAbs = wheelSpeeds.cwiseAbs().maxCoeff();
        if (maxAbs > 1.0f) wheelSpeeds /= maxAbs;
        
        return WheelSpeeds::fromVector(wheelSpeeds);
    }
    
    // For Webots supervisor to read
    ChassisVel getLastCommand() const { return _lastCmd; }

private:
    Platform::Config _config;
    Eigen::Matrix<float, 4, 3> _ikMatrix;
    Eigen::Vector4f _motorDirs;
    WheelPID _wheelPIDs[4] = {};
    ChassisVel _lastCmd;
};