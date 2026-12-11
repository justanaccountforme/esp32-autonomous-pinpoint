#pragma once

#include <Arduino.h>
#include "PurePursuit.h"

// ============================================================
// Autonomous Paths - PROGMEM storage
// Coordinates: mm, Origin (0,0) = bottom-left (FTC convention)
// Field: 3660×3660 mm
// Your FTC poses were in INCHES - converted to mm (×25.4)
// ============================================================

// Helper: inches to mm
constexpr float INCH_TO_MM = 25.4f;

// FTC field coordinates from your JustMovin autonomous (inches → mm)
// Start: (57.808, 9.6767, 270°) → (1468, 246, 3π/2)
// Pivot: (34.1205, 49.194, 180°) → (867, 1250, π)
// etc.

// ---- RIGHT START PATH (isRight = true) ----
// Path 1: Start → Pivot (curve)
const BezierSegment PATH_RIGHT_SEG1 PROGMEM = {
    {1468, 246},      // p0: start
    {760, 246},       // p1: control 1
    {867, 517},       // p2: control 2  
    {867, 1250},      // p3: pivot
    0, 127            // length (auto), maxSpeed
};

// Path 2: Pivot → Intake Flower 1 (straight line)
const BezierSegment PATH_RIGHT_SEG2 PROGMEM = {
    {867, 1250},      // p0
    {867, 1250},      // p1 (same = line)
    {867, 1246},      // p2
    {696, 1246},      // p3: intakeFlower1
    0, 127
};

// Path 3: Intake → First Shoot (curve)
const BezierSegment PATH_RIGHT_SEG3 PROGMEM = {
    {696, 1246},      // p0
    {1267, 1136},     // p1: firstShootControl1
    {128, 3097},      // p2: firstShootControl2
    {1665, 3044},     // p3: firstShoot
    0, 127
};

// Path 4: First Shoot → Intake Flower 2 (curve)
const BezierSegment PATH_RIGHT_SEG4 PROGMEM = {
    {1665, 3044},     // p0
    {1171, 2334},     // p1: intakeFlower2Control1
    {1199, 2885},     // p2
    {1199, 2885},     // p3: intakeFlower2
    0, 127
};

// Path 5: Intake 2 → Park (curve)
const BezierSegment PATH_RIGHT_SEG5 PROGMEM = {
    {1199, 2885},     // p0
    {1258, 2422},     // p1: parkControl1
    {331, 2750},      // p2
    {331, 2750},      // p3: park
    0, 127
};

// Right start complete path
const BezierSegment PATH_RIGHT_SEGMENTS[5] PROGMEM = {
    PATH_RIGHT_SEG1, PATH_RIGHT_SEG2, PATH_RIGHT_SEG3, PATH_RIGHT_SEG4, PATH_RIGHT_SEG5
};

const Path AUTONOMOUS_PATH_RIGHT PROGMEM = {
    PATH_RIGHT_SEGMENTS, 5, 300  // lookahead = 300mm
};

// ---- LEFT START PATH (isRight = false) ----
// Mirror X: x' = 3660 - x
// Start: (3660-1468, 246) = (2192, 246) heading 90° (π/2)

const BezierSegment PATH_LEFT_SEG1 PROGMEM = {
    {2192, 246},      // p0: start (mirrored)
    {2900, 246},      // p1
    {2793, 517},      // p2
    {2793, 1250},     // p3
    0, 127
};

const BezierSegment PATH_LEFT_SEG2 PROGMEM = {
    {2793, 1250}, {2793, 1250}, {2793, 1246}, {2964, 1246}, 0, 127
};

const BezierSegment PATH_LEFT_SEG3 PROGMEM = {
    {2964, 1246}, {2393, 1136}, {3532, 3097}, {1995, 3044}, 0, 127
};

const BezierSegment PATH_LEFT_SEG4 PROGMEM = {
    {1995, 3044}, {2489, 2334}, {2461, 2885}, {2461, 2885}, 0, 127
};

const BezierSegment PATH_LEFT_SEG5 PROGMEM = {
    {2461, 2885}, {2402, 2422}, {3329, 2750}, {3329, 2750}, 0, 127
};

const BezierSegment PATH_LEFT_SEGMENTS[5] PROGMEM = {
    PATH_LEFT_SEG1, PATH_LEFT_SEG2, PATH_LEFT_SEG3, PATH_LEFT_SEG4, PATH_LEFT_SEG5
};

const Path AUTONOMOUS_PATH_LEFT PROGMEM = {
    PATH_LEFT_SEGMENTS, 5, 300
};

// ---- PATH SELECTION ----
// GPIO pin to select left/right at boot (e.g., IO10 = DIP switch or jumper)
#define PATH_SELECT_PIN 10

inline const Path* selectAutonomousPath() {
    pinMode(PATH_SELECT_PIN, INPUT_PULLUP);
    delay(10);
    bool isRight = digitalRead(PATH_SELECT_PIN);  // HIGH = right, LOW = left (pulled up)
    return isRight ? &AUTONOMOUS_PATH_RIGHT : &AUTONOMOUS_PATH_LEFT;
}

// ---- START POSE FOR PINPOINT ORIGIN ----
// Call pinpoint.setOrigin() with these at autonomous init
struct StartPose {
    float x_mm, y_mm, heading_rad;
};

inline StartPose getStartPose(bool isRight) {
    if (isRight) {
        return {1468, 246, 3 * PI / 2};  // 270° = -Y direction
    } else {
        return {2192, 246, PI / 2};      // 90° = +Y direction
    }
}