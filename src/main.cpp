#include <Arduino.h>
#include "AutonomousTask.h"

// ============================================================
// Main Entry Point - ESP32-S3 Autonomous (Platform Abstraction)
// ============================================================

void setup() {
    Serial.begin(115200);
    delay(1000);
    Serial.println("\n=== ESP32-S3 Autonomous Starting (Platform Abstraction) ===");
    Serial.printf("Free heap: %lu bytes\n", (unsigned long)ESP.getFreeHeap());

    // Initialize autonomous system
    setupAutonomous();
    
    Serial.println("Autonomous tasks started on Core 0 (PoseProvider) + Core 1 (Pursuit)");
}

void loop() {
    loopAutonomous();
    
    // Check for manual override or reset
    if (Serial.available()) {
        char c = Serial.read();
        if (c == 'r' || c == 'R') {
            Serial.println("Reset requested - restarting...");
            ESP.restart();
        }
    }
}