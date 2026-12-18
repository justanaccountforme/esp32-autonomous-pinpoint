#pragma once

#include <Arduino.h>

// ============================================================
// Platform Abstraction Layer - Common Interfaces
// Compile-time configurable for ESP32 or Webots simulation
// NO Eigen dependency - manual fixed-size math
// ============================================================

// Pose representation (x, y in mm, heading in radians)
struct Pose2D {
    float x = 0.0f;
    float y = 0.0f;
    float heading = 0.0f;
    
    Pose2D() = default;
    Pose2D(float x_, float y_, float h_) : x(x_), y(y_), heading(h_) {}
    
    // Normalize heading to [-pi, pi]
    void normalize() {
        while (heading > PI) heading -= 2 * PI;
        while (heading < -PI) heading += 2 * PI;
    }
};

// Chassis velocity command
struct ChassisVel {
    float vx = 0.0f;      // mm/s forward (+X)
    float vy = 0.0f;      // mm/s strafe left (+Y)  
    float omega = 0.0f;   // rad/s CCW
    
    ChassisVel() = default;
    ChassisVel(float vx_, float vy_, float w_) : vx(vx_), vy(vy_), omega(w_) {}
};

// Pinpoint odometry data
struct PinpointData {
    Pose2D pose;
    ChassisVel velocity;
    bool ready = false;
    bool crcError = false;
    bool i2cError = false;
    uint32_t timestamp_ms = 0;
};

// Mecanum wheel speeds (-1.0 to 1.0)
struct WheelSpeeds {
    float fl = 0.0f, fr = 0.0f, bl = 0.0f, br = 0.0f;
    
    WheelSpeeds() = default;
    WheelSpeeds(float fl_, float fr_, float bl_, float br_) 
        : fl(fl_), fr(fr_), bl(bl_), br(br_) {}
};

// ============================================================
// IPoseProvider - Abstract odometry interface
// ============================================================
class IPoseProvider {
public:
    virtual ~IPoseProvider() = default;
    
    // Initialize hardware/simulation
    virtual bool begin() = 0;
    
    // Read latest fused pose (non-blocking)
    virtual PinpointData read() = 0;
    
    // Set origin for match start (call once at autonomous init)
    virtual void setOrigin(const Pose2D& origin) = 0;
    
    // Set mounting offset from robot center (mm)
    virtual void setOffset(float x_mm, float y_mm) = 0;
    
    // Set encoder directions (true = forward)
    virtual void setEncoderDirections(bool xForward, bool yForward) = 0;
    
    // Get last error code
    virtual int getLastError() const = 0;
};

// ============================================================
// IMecanumDrive - Abstract motor control interface
// ============================================================
class IMecanumDrive {
public:
    virtual ~IMecanumDrive() = default;
    
    // Initialize motor driver
    virtual void begin() = 0;
    
    // Set chassis velocity (vx, vy, omega in mm/s, rad/s)
    virtual void setVelocity(const ChassisVel& vel) = 0;
    
    // Stop all motors
    virtual void stop() = 0;
    
    // PID gains per wheel
    struct WheelPID {
        float kp = 0.0f, ki = 0.0f, kd = 0.0f;
        float integral = 0.0f, prevError = 0.0f;
        float maxIntegral = 0.5f;
    };
    
    virtual void setWheelPIDs(const WheelPID pids[4]) = 0;
    
    // Inverse kinematics: chassis velocity -> wheel speeds
    virtual WheelSpeeds inverseKinematics(const ChassisVel& vel) const = 0;
    
    // PID update for velocity control (optional)
    virtual void updatePID(const WheelSpeeds& target, const WheelSpeeds& actual, float dt) {}
};

// ============================================================
// ITimeSource - Abstract time interface
// ============================================================
class ITimeSource {
public:
    virtual ~ITimeSource() = default;
    virtual uint32_t millis() const = 0;
    virtual uint32_t micros() const = 0;
    virtual void delay(uint32_t ms) = 0;
    virtual void delayMicroseconds(uint32_t us) = 0;
};

// ============================================================
// Platform Factory - Create platform-specific implementations
// ============================================================
namespace Platform {

enum class Target {
    ESP32,
    WEBOTS
};

struct Config {
    Target target = Target::ESP32;
    // ESP32 specific
    uint8_t pinpointSda = 1;
    uint8_t pinpointScl = 2;
    uint32_t pinpointFreq = 400000;
    uint8_t pca9685Sda = 3;
    uint8_t pca9685Scl = 4;
    uint32_t pca9685Freq = 100000;
    uint8_t pca9685Addr = 0x40;
    // Mecanum geometry
    float wheelRadius = 48.0f;      // mm
    float trackWidth = 380.0f;      // mm (Lx)
    float wheelbase = 380.0f;       // mm (Ly)
    // Pinpoint offsets (mm)
    float pinpointOffsetX = -95.23f;
    float pinpointOffsetY = -122.24f;
};

// Create pose provider for target platform
IPoseProvider* createPoseProvider(const Config& config);

// Create mecanum drive for target platform
IMecanumDrive* createMecanumDrive(const Config& config);

// Create time source for target platform
ITimeSource* createTimeSource(const Config& config);

} // namespace Platform