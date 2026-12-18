#pragma once

#include <Arduino.h>
#include <Wire.h>
#include "../platform/common/IPlatform.h"
#include "../platform/common/PlatformFactory.h"
#include "PurePursuit.h"
#include "AutonomousPaths.h"

using namespace Platform;

#define PLATFORM_ESP32

// ============================================================
// FreeRTOS Autonomous Tasks - Platform Abstraction Version
// Core 0: Pose Provider @ 100Hz
// Core 1: Pure Pursuit @ 50Hz + Safety Watchdog
// ============================================================

// Shared state (double-buffered for thread safety)
struct SharedState {
    // Pose data (updated by Core 0)
    PinpointData poseData[2];
    volatile uint8_t poseBufferIndex = 0;
    volatile uint32_t poseTimestamp = 0;
    volatile bool poseValid = false;

    // Robot pose (computed from pose provider)
    volatile Pose2D robotPose;
    volatile bool robotPoseValid = false;

    // Autonomous control
    volatile bool autoActive = false;
    volatile bool estop = false;
    volatile uint8_t currentSegment = 0;
    volatile bool pathFinished = false;

    // Safety
    volatile uint32_t lastPoseMs = 0;
    volatile uint32_t loopStartMs = 0;
} shared;

// Platform instances
Platform::Config _platformConfig;
IPoseProvider* _poseProvider = nullptr;
IMecanumDrive* _drive = nullptr;
PurePursuitFollower* _follower = nullptr;

// Mecanum geometry (MEASURE YOUR ROBOT!)
// Wheel radius, track width (Lx), wheelbase (Ly) in mm
constexpr float WHEEL_RADIUS_MM = 48.0f;      // 96mm diameter / 2
constexpr float TRACK_WIDTH_MM = 380.0f;       // Left-right wheel center distance
constexpr float WHEELBASE_MM = 380.0f;         // Front-back wheel center distance

// PID gains from your ForesightConfig (per wheel)
IMecanumDrive::WheelPID WHEEL_PIDS[4] = {
    {0.7f, 0.0f, 0.05f},  // FL
    {0.7f, 0.0f, 0.05f},  // FR
    {0.7f, 0.0f, 0.05f},  // BL
    {0.7f, 0.0f, 0.05f}   // BR
};

// Pinpoint mount offset (from your FTC constants, inches → mm)
constexpr float PINPOINT_OFFSET_X_MM = -3.749104297067237f * 25.4f;  // -95.23 mm
constexpr float PINPOINT_OFFSET_Y_MM = -4.81265360914816f * 25.4f;   // -122.24 mm

// Safety thresholds
constexpr uint32_t POSE_TIMEOUT_MS = 50;           // Estop if no pose update
constexpr float FIELD_HALF_WIDTH_MM = 1830.0f;     // 3.66m / 2
constexpr float CENTER_LINE_Y_MM = 1830.0f;        // Must not cross

// ============================================================
// Core 0: Pose Provider Task (100Hz)
// ============================================================
void poseProviderTask(void* parameter) {
    // Initialize platform config
    _platformConfig = Platform::Config{
        .target = Platform::Target::ESP32,
        .pinpointSda = 1,
        .pinpointScl = 2,
        .pinpointFreq = 400000,
        .pca9685Sda = 3,
        .pca9685Scl = 4,
        .pca9685Freq = 100000,
        .pca9685Addr = 0x40,
        .wheelRadius = WHEEL_RADIUS_MM,
        .trackWidth = TRACK_WIDTH_MM,
        .wheelbase = WHEELBASE_MM,
        .pinpointOffsetX = PINPOINT_OFFSET_X_MM,
        .pinpointOffsetY = PINPOINT_OFFSET_Y_MM
    };
    
    // Create platform instances
    _poseProvider = createPoseProvider(_platformConfig);
    _drive = createMecanumDrive(_platformConfig);
    
    // Initialize pose provider
    _poseProvider->begin();
    _poseProvider->setOffset(PINPOINT_OFFSET_X_MM, PINPOINT_OFFSET_Y_MM);
    _poseProvider->setEncoderDirections(false, true);  // X: REVERSED, Y: FORWARD
    
    // Wait for Pinpoint ready
    for (int i = 0; i < 50; i++) {
        PinpointData d = _poseProvider->read();
        if (d.ready) break;
        vTaskDelay(pdMS_TO_TICKS(20));
    }

    // Signal ready
    shared.poseValid = true;

    TickType_t lastWake = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(10);  // 100Hz

    while (1) {
        PinpointData data = _poseProvider->read();
        
        // Double-buffer write
        uint8_t idx = shared.poseBufferIndex ^ 1;
        shared.poseData[idx] = data;
        shared.poseBufferIndex = idx;
        shared.poseTimestamp = millis();
        
        // Update robot pose
        if (data.ready) {
            shared.robotPose.x = data.pose.x;
            shared.robotPose.y = data.pose.y;
            shared.robotPose.heading = data.pose.heading;
            shared.robotPoseValid = true;
        }

        vTaskDelayUntil(&lastWake, period);
    }
}

// ============================================================
// Core 1: Pure Pursuit + Safety Watchdog (50Hz)
// ============================================================
void pursuitTask(void* parameter) {
    // Wait for pose provider ready
    while (!shared.poseValid) vTaskDelay(pdMS_TO_TICKS(10));

    // Select path based on GPIO
    const Path* path = selectAutonomousPath();
    bool isRight = (path == &AUTONOMOUS_PATH_RIGHT);
    
    // Set pose provider origin to start pose
    StartPose start = getStartPose(isRight);
    Pose2D origin{start.x_mm, start.y_mm, start.heading_rad};
    _poseProvider->setOrigin(origin);
    
    // Initialize follower
    _follower->setPath(path);
    
    shared.autoActive = true;
    shared.loopStartMs = millis();

    TickType_t lastWake = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(20);  // 50Hz

    while (shared.autoActive && !shared.estop) {
        uint32_t now = millis();
        float dt = 0.02f;  // Fixed 20ms
        
        // Safety: Pose timeout
        if (now - shared.poseTimestamp > POSE_TIMEOUT_MS) {
            shared.estop = true;
            _drive->stop();
            break;
        }

        // Safety: Center line violation
        if (shared.robotPoseValid) {
            if (isRight && shared.robotPose.y > CENTER_LINE_Y_MM) {
                shared.estop = true; _drive->stop(); break;
            }
            if (!isRight && shared.robotPose.y < CENTER_LINE_Y_MM) {
                shared.estop = true; _drive->stop(); break;
            }
        }

        // Safety: Match timeout (30s autonomous)
        if (now - shared.loopStartMs > 30000) {
            shared.autoActive = false;
            _drive->stop();
            break;
        }

        // Pure pursuit update
        if (shared.robotPoseValid) {
            Pose2D currentPose;
            currentPose.x = shared.robotPose.x;
            currentPose.y = shared.robotPose.y;
            currentPose.heading = shared.robotPose.heading;
            bool finished = _follower->update(currentPose, dt);
            shared.currentSegment = _follower->currentSegment();
            shared.pathFinished = finished;
        }

        vTaskDelayUntil(&lastWake, period);
    }

    // Autonomous ended
    shared.autoActive = false;
    _drive->stop();
    vTaskDelete(NULL);
}

// ============================================================
// Main Setup
// ============================================================
void setupAutonomous() {
    // Initialize platform config
    _platformConfig = Platform::Config{
        .target = Platform::Target::ESP32,
        .pinpointSda = 1,
        .pinpointScl = 2,
        .pinpointFreq = 400000,
        .pca9685Sda = 3,
        .pca9685Scl = 4,
        .pca9685Freq = 100000,
        .pca9685Addr = 0x40,
        .wheelRadius = 48.0f,
        .trackWidth = 380.0f,
        .wheelbase = 380.0f,
        .pinpointOffsetX = PINPOINT_OFFSET_X_MM,
        .pinpointOffsetY = PINPOINT_OFFSET_Y_MM
    };
    
    // Create platform instances
    _poseProvider = createPoseProvider(_platformConfig);
    _drive = createMecanumDrive(_platformConfig);
    
    // Initialize drive
    _drive->begin();
    _drive->setWheelPIDs(WHEEL_PIDS);
    
    // Create follower
    _follower = new PurePursuitFollower(_drive);

    // Create tasks on separate cores
    xTaskCreatePinnedToCore(
        poseProviderTask, "PoseProvider", 4096, NULL, 3, NULL, 0  // Core 0
    );
    xTaskCreatePinnedToCore(
        pursuitTask, "Pursuit", 8192, NULL, 2, NULL, 1  // Core 1
    );
}

void loopAutonomous() {
    // Telemetry
    static uint32_t lastPrint = 0;
    if (millis() - lastPrint > 100) {
        if (shared.robotPoseValid) {
            Serial.printf("Pose: X=%.1f Y=%.1f H=%.2f° Seg=%d Fin=%d Estop=%d\n",
                shared.robotPose.x, shared.robotPose.y, 
                shared.robotPose.heading * 180/PI,
                shared.currentSegment, shared.pathFinished, shared.estop);
        }
        lastPrint = millis();
    }
    
    if (!shared.autoActive) {
        // Autonomous done - could signal to main loop
        delay(1000);
    }
}