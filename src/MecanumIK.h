#pragma once

#include <Arduino.h>
#include <Adafruit_PWMServoDriver.h>

// ============================================================
// Mecanum Inverse Kinematics + PCA9685 Motor Driver
// Adapted from your FTC constants + Pedro ForesightConfig
// ============================================================

// PCA9685 Channel Mapping (from your code)
#define CH_FL_RPWM 6
#define CH_FL_LPWM 7
#define CH_FR_RPWM 8
#define CH_FR_LPWM 9
#define CH_BL_RPWM 14
#define CH_BL_LPWM 15
#define CH_BR_RPWM 0
#define CH_BR_LPWM 1

#define PWM_MAX 4095
#define DRIVE_MOTOR_FREQ 500

// Motor Directions (from your FTC Constants)
struct MotorConfig {
    uint8_t rpwm, lpwm;
    bool reversed;  // true = REVERSE direction
};

// Your FTC motor mapping
static const MotorConfig MOTOR_CONFIGS[4] = {
    {CH_FL_RPWM, CH_FL_LPWM, true},   // Front Left  - REVERSE
    {CH_FR_RPWM, CH_FR_LPWM, false},  // Front Right - FORWARD
    {CH_BL_RPWM, CH_BL_LPWM, true},   // Back Left   - REVERSE
    {CH_BR_RPWM, CH_BR_LPWM, false}   // Back Right  - FORWARD
};

// Mecanum Kinematics
// Robot velocity (vx, vy, omega) → Wheel speeds
// Standard mecanum: 45° rollers
// FL =  vx - vy - omega
// FR =  vx + vy + omega
// BL =  vx + vy - omega
// BR =  vx - vy + omega
// (Sign conventions depend on wheel mounting - adjust if needed)

struct WheelSpeeds {
    float fl, fr, bl, br;  // -1.0 to 1.0
};

struct ChassisVel {
    float vx;      // mm/s forward (+X)
    float vy;      // mm/s strafe left (+Y)
    float omega;   // rad/s CCW
};

class MecanumDrive {
public:
    MecanumDrive(Adafruit_PWMServoDriver* pwm, float wheelRadius_mm, float trackWidth_mm, float wheelbase_mm)
        : _pwm(pwm), _wheelRadius(wheelRadius_mm), _trackWidth(trackWidth_mm), _wheelbase(wheelbase_mm) {}

    void begin() {
        _pwm->begin();
        _pwm->setPWMFreq(DRIVE_MOTOR_FREQ);
        delay(100);
        stop();
    }

    // Set chassis velocity (vx, vy, omega in mm/s, rad/s)
    void setVelocity(const ChassisVel& vel) {
        WheelSpeeds ws = inverseKinematics(vel);
        ws = normalize(ws);
        writeMotors(ws);
    }

    void stop() {
        for (int i = 0; i < 4; i++) {
            _pwm->setPWM(MOTOR_CONFIGS[i].rpwm, 0, 0);
            _pwm->setPWM(MOTOR_CONFIGS[i].lpwm, 0, 0);
        }
    }

    // PID for each wheel (from ForesightConfig)
    struct WheelPID {
        float kp = 0.0f, ki = 0.0f, kd = 0.0f;
        float integral = 0.0f, prevError = 0.0f;
        float maxIntegral = 0.5f;
    };

    void setWheelPIDs(const WheelPID pids[4]) {
        for (int i = 0; i < 4; i++) _wheelPIDs[i] = pids[i];
    }

    void updatePID(const WheelSpeeds& target, const WheelSpeeds& actual, float dt) {
        WheelSpeeds corrected;
        corrected.fl = pidStep(0, target.fl, actual.fl, dt);
        corrected.fr = pidStep(1, target.fr, actual.fr, dt);
        corrected.bl = pidStep(2, target.bl, actual.bl, dt);
        corrected.br = pidStep(3, target.br, actual.br, dt);
        writeMotors(corrected);
    }

    // Public for PID feedback
    WheelSpeeds inverseKinematics(const ChassisVel& vel) {
        WheelSpeeds ws;
        // Standard mecanum IK (adjust signs based on your wheel mounting)
        float L = (_trackWidth + _wheelbase) * 0.5f;  // Effective moment arm
        
        ws.fl = (vel.vx - vel.vy - vel.omega * L) / _wheelRadius;
        ws.fr = (vel.vx + vel.vy + vel.omega * L) / _wheelRadius;
        ws.bl = (vel.vx + vel.vy - vel.omega * L) / _wheelRadius;
        ws.br = (vel.vx - vel.vy + vel.omega * L) / _wheelRadius;

        // Normalize to -1..1 range (max wheel speed)
        float maxAbs = fmaxf(fmaxf(fabsf(ws.fl), fabsf(ws.fr)), 
                            fmaxf(fabsf(ws.bl), fabsf(ws.br)));
        if (maxAbs > 1.0f) {
            ws.fl /= maxAbs;
            ws.fr /= maxAbs;
            ws.bl /= maxAbs;
            ws.br /= maxAbs;
        }
        return ws;
    }

private:
    Adafruit_PWMServoDriver* _pwm;
    float _wheelRadius, _trackWidth, _wheelbase;
    WheelPID _wheelPIDs[4] = {};

    WheelSpeeds normalize(const WheelSpeeds& ws) {
        float maxAbs = fmaxf(fmaxf(fabsf(ws.fl), fabsf(ws.fr)), 
                            fmaxf(fabsf(ws.bl), fabsf(ws.br)));
        if (maxAbs <= 1.0f) return ws;
        return {ws.fl/maxAbs, ws.fr/maxAbs, ws.bl/maxAbs, ws.br/maxAbs};
    }

    float pidStep(int idx, float target, float actual, float dt) {
        WheelPID& pid = _wheelPIDs[idx];
        float error = target - actual;
        pid.integral = constrain(pid.integral + error * dt, -pid.maxIntegral, pid.maxIntegral);
        float derivative = (error - pid.prevError) / dt;
        pid.prevError = error;
        return target + pid.kp * error + pid.ki * pid.integral + pid.kd * derivative;
    }

    void writeMotors(const WheelSpeeds& ws) {
        float speeds[4] = {ws.fl, ws.fr, ws.bl, ws.br};
        for (int i = 0; i < 4; i++) {
            int duty = (int)(fabsf(speeds[i]) * 127.0f);  // -127 to 127
            duty = constrain(duty, 0, 127);
            int pwmVal = map(duty, 0, 127, 0, PWM_MAX);
            
            if (speeds[i] > 0) {
                _pwm->setPWM(MOTOR_CONFIGS[i].rpwm, 0, MOTOR_CONFIGS[i].reversed ? 0 : pwmVal);
                _pwm->setPWM(MOTOR_CONFIGS[i].lpwm, 0, MOTOR_CONFIGS[i].reversed ? pwmVal : 0);
            } else if (speeds[i] < 0) {
                _pwm->setPWM(MOTOR_CONFIGS[i].rpwm, 0, MOTOR_CONFIGS[i].reversed ? pwmVal : 0);
                _pwm->setPWM(MOTOR_CONFIGS[i].lpwm, 0, MOTOR_CONFIGS[i].reversed ? 0 : pwmVal);
            } else {
                _pwm->setPWM(MOTOR_CONFIGS[i].rpwm, 0, 0);
                _pwm->setPWM(MOTOR_CONFIGS[i].lpwm, 0, 0);
            }
        }
    }
};