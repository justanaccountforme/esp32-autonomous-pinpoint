#pragma once

#include "../common/IPlatform.h"
#include <Adafruit_PWMServoDriver.h>

// ============================================================
// ESP32 Mecanum Drive - Manual Kinematics + PCA9685 + Simple PID
// No Eigen dependency - pure C++ fixed-size math
// ============================================================

class MecanumDriveESP32 : public IMecanumDrive {
public:
    explicit MecanumDriveESP32(const Platform::Config& config)
        : _config(config), _pwm(config.pca9685Addr) {
        // Precompute inverse kinematics coefficients
        // Standard mecanum: 45° rollers
        // FL = (vx - vy - ω*L) / R
        // FR = (vx + vy + ω*L) / R
        // BL = (vx + vy - ω*L) / R
        // BR = (vx - vy + ω*L) / R
        // where L = (trackWidth + wheelbase) / 2, R = wheelRadius
        
        float L = (_config.trackWidth + _config.wheelbase) * 0.5f;
        float R = _config.wheelRadius;
        float invR = 1.0f / R;
        
        // IK matrix coefficients: [wheel][vx, vy, omega]
        _ik[0][0] = invR; _ik[0][1] = -invR; _ik[0][2] = -L * invR;  // FL
        _ik[1][0] = invR; _ik[1][1] = invR;  _ik[1][2] = L * invR;   // FR
        _ik[2][0] = invR; _ik[2][1] = invR;  _ik[2][2] = -L * invR;  // BL
        _ik[3][0] = invR; _ik[3][1] = -invR; _ik[3][2] = L * invR;   // BR
        
        // Motor direction multipliers (from FTC config)
        _motorDirs[0] = -1.0f; // FL
        _motorDirs[1] = 1.0f;  // FR
        _motorDirs[2] = -1.0f; // BL
        _motorDirs[3] = 1.0f;  // BR
    }
    
    ~MecanumDriveESP32() override = default;
    
    void begin() override {
        // Initialize PCA9685 on second I2C bus
        Wire1.begin(_config.pca9685Sda, _config.pca9685Scl, _config.pca9685Freq);
        _pwm.begin();
        _pwm.setPWMFreq(500); // DRIVE_MOTOR_FREQ
        delay(100);
        stop();
    }
    
    void setVelocity(const ChassisVel& vel) override {
        // Compute wheel speeds via manual IK: ω = IK * v
        float wheelSpeeds[4];
        for (int i = 0; i < 4; i++) {
            wheelSpeeds[i] = _ik[i][0] * vel.vx + _ik[i][1] * vel.vy + _ik[i][2] * vel.omega;
            wheelSpeeds[i] *= _motorDirs[i];
        }
        
        // Normalize to [-1, 1]
        float maxAbs = 0.0f;
        for (int i = 0; i < 4; i++) {
            float absVal = fabsf(wheelSpeeds[i]);
            if (absVal > maxAbs) maxAbs = absVal;
        }
        if (maxAbs > 1.0f) {
            for (int i = 0; i < 4; i++) {
                wheelSpeeds[i] /= maxAbs;
            }
        }
        
        // Write to PCA9685
        WheelSpeeds ws{wheelSpeeds[0], wheelSpeeds[1], wheelSpeeds[2], wheelSpeeds[3]};
        writeWheelSpeeds(ws);
    }
    
    void stop() override {
        for (int i = 0; i < 4; i++) {
            _pwm.setPWM(_motorConfigs[i].rpwm, 0, 0);
            _pwm.setPWM(_motorConfigs[i].lpwm, 0, 0);
        }
    }
    
    void setWheelPIDs(const WheelPID pids[4]) override {
        for (int i = 0; i < 4; i++) {
            _wheelPIDs[i] = pids[i];
            _pidIntegral[i] = 0.0f;
            _pidPrevError[i] = 0.0f;
        }
    }
    
    WheelSpeeds inverseKinematics(const ChassisVel& vel) const override {
        float wheelSpeeds[4];
        for (int i = 0; i < 4; i++) {
            wheelSpeeds[i] = _ik[i][0] * vel.vx + _ik[i][1] * vel.vy + _ik[i][2] * vel.omega;
            wheelSpeeds[i] *= _motorDirs[i];
        }
        
        // Normalize
        float maxAbs = 0.0f;
        for (int i = 0; i < 4; i++) {
            float absVal = fabsf(wheelSpeeds[i]);
            if (absVal > maxAbs) maxAbs = absVal;
        }
        if (maxAbs > 1.0f) {
            for (int i = 0; i < 4; i++) {
                wheelSpeeds[i] /= maxAbs;
            }
        }
        
        return WheelSpeeds(wheelSpeeds[0], wheelSpeeds[1], wheelSpeeds[2], wheelSpeeds[3]);
    }
    
    // PID update for velocity control (call from control loop)
    void updatePID(const WheelSpeeds& target, const WheelSpeeds& actual, float dt) {
        float targetArr[4] = {target.fl, target.fr, target.bl, target.br};
        float actualArr[4] = {actual.fl, actual.fr, actual.bl, actual.br};
        float corrected[4];
        
        for (int i = 0; i < 4; i++) {
            float error = targetArr[i] - actualArr[i];
            _pidIntegral[i] = constrain(_pidIntegral[i] + error * dt, -_wheelPIDs[i].maxIntegral, _wheelPIDs[i].maxIntegral);
            float derivative = (error - _pidPrevError[i]) / dt;
            _pidPrevError[i] = error;
            
            corrected[i] = targetArr[i] + _wheelPIDs[i].kp * error + _wheelPIDs[i].ki * _pidIntegral[i] + _wheelPIDs[i].kd * derivative;
        }
        
        writeWheelSpeeds(WheelSpeeds(corrected[0], corrected[1], corrected[2], corrected[3]));
    }

private:
    struct MotorConfig {
        uint8_t rpwm, lpwm;
    };
    
    static constexpr MotorConfig _motorConfigs[4] = {
        {6, 7},   // FL: CH_FL_RPWM=6, CH_FL_LPWM=7
        {8, 9},   // FR: CH_FR_RPWM=8, CH_FR_LPWM=9
        {14, 15}, // BL: CH_BL_RPWM=14, CH_BL_LPWM=15
        {0, 1}    // BR: CH_BR_RPWM=0, CH_BR_LPWM=1
    };
    
    Platform::Config _config;
    Adafruit_PWMServoDriver _pwm;
    float _ik[4][3];        // Inverse kinematics matrix [4 wheels][3 inputs]
    float _motorDirs[4];    // Motor direction multipliers
    WheelPID _wheelPIDs[4] = {};
    float _pidIntegral[4] = {0, 0, 0, 0};
    float _pidPrevError[4] = {0, 0, 0, 0};
    
    void writeWheelSpeeds(const WheelSpeeds& ws) {
        float speeds[4] = {ws.fl, ws.fr, ws.bl, ws.br};
        constexpr int PWM_MAX = 4095;
        
        for (int i = 0; i < 4; i++) {
            int duty = static_cast<int>(fabsf(speeds[i]) * 127.0f);
            duty = constrain(duty, 0, 127);
            int pwmVal = map(duty, 0, 127, 0, PWM_MAX);
            
            if (speeds[i] > 0) {
                _pwm.setPWM(_motorConfigs[i].rpwm, 0, pwmVal);
                _pwm.setPWM(_motorConfigs[i].lpwm, 0, 0);
            } else if (speeds[i] < 0) {
                _pwm.setPWM(_motorConfigs[i].rpwm, 0, 0);
                _pwm.setPWM(_motorConfigs[i].lpwm, 0, pwmVal);
            } else {
                _pwm.setPWM(_motorConfigs[i].rpwm, 0, 0);
                _pwm.setPWM(_motorConfigs[i].lpwm, 0, 0);
            }
        }
    }
};