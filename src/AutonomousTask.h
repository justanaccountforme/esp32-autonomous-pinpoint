#pragma once

#include <Arduino.h>
#include <Wire.h>
#include "PinpointESP32.h"
#include "MecanumIK.h"
#include "PurePursuit.h"
#include "AutonomousPaths.h"

// ============================================================
// FreeRTOS Autonomous Tasks
// Core 0: Pinpoint Reader @ 100Hz
// Core 1: Pure Pursuit @ 50Hz + Safety Watchdog
// ============================================================

// Shared state (double-buffered for thread safety)
struct SharedState {
    // Pinpoint data (updated by Core 0)
    PinpointData pinpointData[2];
    volatile uint8_t pinpointBufferIndex = 0;
    volatile uint32_t pinpointTimestamp = 0;
    volatile bool pinpointValid = false;

    // Robot pose (computed from pinpoint + offset)
    volatile Pose robotPose;
    volatile bool poseValid = false;

    // Autonomous control
    volatile bool autoActive = false;
    volatile bool estop = false;
    volatile uint8_t currentSegment = 0;
    volatile bool pathFinished = false;

    // Safety
    volatile uint32_t lastPinpointMs = 0;
    volatile uint32_t loopStartMs = 0;
} shared;

// Pinpoint instance
PinpointESP32 pinpoint;
Adafruit_PWMServoDriver pwm(0x40);
MecanumDrive* drive = nullptr;
PurePursuitFollower* follower = nullptr;

// Mecanum geometry (MEASURE YOUR ROBOT!)
// Wheel radius, track width (Lx), wheelbase (Ly) in mm
constexpr float WHEEL_RADIUS_MM = 48.0f;      // 96mm diameter / 2
constexpr float TRACK_WIDTH_MM = 380.0f;       // Left-right wheel center distance
constexpr float WHEELBASE_MM = 380.0f;         // Front-back wheel center distance

// PID gains from your ForesightConfig (per wheel)
MecanumDrive::WheelPID WHEEL_PIDS[4] = {
    {0.7f, 0.0f, 0.05f},  // FL
    {0.7f, 0.0f, 0.05f},  // FR
    {0.7f, 0.0f, 0.05f},  // BL
    {0.7f, 0.0f, 0.05f}   // BR
};

// Pinpoint mount offset (from your FTC constants, inches → mm)
constexpr float PINPOINT_OFFSET_X_MM = -3.749104297067237f * 25.4f;  // -95.23 mm
constexpr float PINPOINT_OFFSET_Y_MM = -4.81265360914816f * 25.4f;   // -122.24 mm

// Safety thresholds
constexpr uint32_t PINPOINT_TIMEOUT_MS = 50;      // Estop if no pose update
constexpr float FIELD_HALF_WIDTH_MM = 1830.0f;    // 3.66m / 2
constexpr float CENTER_LINE_Y_MM = 1830.0f;       // Must not cross

// ============================================================
// Core 0: Pinpoint Reader Task (100Hz)
// ============================================================
void pinpointTask(void* parameter) {
    // Configure Pinpoint on hardware I2C (Wire, IO1/IO2)
    pinpoint.begin(Wire, PINPOINT_I2C_SDA, PINPOINT_I2C_SCL, PINPOINT_I2C_FREQ);
    
    // Configure Pinpoint (match your FTC PinpointConfig)
    pinpoint.setOffsets(PINPOINT_OFFSET_X_MM, PINPOINT_OFFSET_Y_MM);
    pinpoint.setEncoderDirections(false, true);  // X: REVERSED, Y: FORWARD
    pinpoint.setEncoderResolution(19.89436789f); // 4-Bar Pod mm/tick
    
    // Wait for Pinpoint ready
    for (int i = 0; i < 50; i++) {
        PinpointData d = pinpoint.readBulk();
        if (d.status.ready && d.status.xPodDetected && d.status.yPodDetected) break;
        vTaskDelay(pdMS_TO_TICKS(20));
    }

    // Signal ready
    shared.pinpointValid = true;

    TickType_t lastWake = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(10);  // 100Hz

    while (1) {
        PinpointData data = pinpoint.readBulk();
        
        // Double-buffer write
        uint8_t idx = shared.pinpointBufferIndex ^ 1;
        shared.pinpointData[idx] = data;
        shared.pinpointBufferIndex = idx;
        shared.pinpointTimestamp = millis();
        
        // Compute robot pose from Pinpoint data
        if (data.status.ready) {
            // Pinpoint gives robot-center pose directly (with offsets applied)
            shared.robotPose.x = data.x_mm;
            shared.robotPose.y = data.y_mm;
            shared.robotPose.heading = data.heading_rad;
            shared.poseValid = true;
        }

        vTaskDelayUntil(&lastWake, period);
    }
}

// ============================================================
// Core 1: Pure Pursuit + Safety Watchdog (50Hz)
// ============================================================
void pursuitTask(void* parameter) {
    // Wait for Pinpoint ready
    while (!shared.pinpointValid) vTaskDelay(pdMS_TO_TICKS(10));

    // Select path based on GPIO
    const Path* path = selectAutonomousPath();
    bool isRight = (path == &AUTONOMOUS_PATH_RIGHT);
    
    // Set Pinpoint origin to start pose
    StartPose start = getStartPose(isRight);
    pinpoint.setOrigin(start.x_mm, start.y_mm, start.heading_rad);
    
    // Initialize follower
    follower->setPath(path);
    
    shared.autoActive = true;
    shared.loopStartMs = millis();

    TickType_t lastWake = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(20);  // 50Hz

    while (shared.autoActive && !shared.estop) {
        uint32_t now = millis();
        float dt = 0.02f;  // Fixed 20ms
        
        // Safety: Pinpoint timeout
        if (now - shared.pinpointTimestamp > PINPOINT_TIMEOUT_MS) {
            shared.estop = true;
            drive->stop();
            break;
        }

        // Safety: Center line violation (y > 1830 for right start, y < 1830 for left)
        if (shared.poseValid) {
            if (isRight && shared.robotPose.y > CENTER_LINE_Y_MM) {
                shared.estop = true; drive->stop(); break;
            }
            if (!isRight && shared.robotPose.y < CENTER_LINE_Y_MM) {
                shared.estop = true; drive->stop(); break;
            }
        }

        // Safety: Match timeout (30s autonomous)
        if (now - shared.loopStartMs > 30000) {
            shared.autoActive = false;
            drive->stop();
            break;
        }

        // Pure pursuit update
        if (shared.poseValid) {
            // Copy volatile to local for function call (member-wise avoids volatile issues)
            Pose currentPose;
            currentPose.x = shared.robotPose.x;
            currentPose.y = shared.robotPose.y;
            currentPose.heading = shared.robotPose.heading;
            bool finished = follower->update(currentPose, dt);
            shared.currentSegment = follower->currentSegment();
            shared.pathFinished = finished;
            
            // PID correction using wheel velocities from Pinpoint
            // (Pinpoint provides velX, velY, velH - convert to wheel speeds)
            PinpointData* latest = &shared.pinpointData[shared.pinpointBufferIndex];
            if (latest->status.ready) {
                // Convert chassis vel to wheel speeds for PID feedback
                ChassisVel actual;
                actual.vx = latest->velX_mm_s;
                actual.vy = latest->velY_mm_s;
                actual.omega = latest->velH_rad_s;
                
                WheelSpeeds actualWheel = drive->inverseKinematics(actual);
                // WheelSpeeds targetWheel = {0,0,0,0};  // TODO: get from follower
                
                // For now skip PID - open loop with heading feedback
                // drive->updatePID(targetWheel, actualWheel, dt);
            }
        }

        vTaskDelayUntil(&lastWake, period);
    }

    // Autonomous ended
    shared.autoActive = false;
    drive->stop();
    vTaskDelete(NULL);
}

// ============================================================
// Main Setup
// ============================================================
void setupAutonomous() {
    // Initialize PCA9685 on SECOND I2C bus (Wire1, GPIO3/4)
    Wire1.begin(PCA9685_I2C_SDA, PCA9685_I2C_SCL, PCA9685_I2C_FREQ);
    pwm.begin();
    pwm.setPWMFreq(DRIVE_MOTOR_FREQ);

    // Create drive and follower
    drive = new MecanumDrive(&pwm, WHEEL_RADIUS_MM, TRACK_WIDTH_MM, WHEELBASE_MM);
    drive->begin();
    drive->setWheelPIDs(WHEEL_PIDS);
    
    follower = new PurePursuitFollower(drive);

    // Create tasks on separate cores
    xTaskCreatePinnedToCore(
        pinpointTask, "Pinpoint", 4096, NULL, 3, NULL, 0  // Core 0
    );
    xTaskCreatePinnedToCore(
        pursuitTask, "Pursuit", 8192, NULL, 2, NULL, 1  // Core 1
    );
}

void loopAutonomous() {
    // Telemetry
    static uint32_t lastPrint = 0;
    if (millis() - lastPrint > 100) {
        if (shared.poseValid) {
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