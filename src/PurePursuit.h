#ifndef PURE_PURSUIT_H
#define PURE_PURSUIT_H

#include <Arduino.h>
#include <Wire.h>
#include "../platform/common/IPlatform.h"

using namespace Platform;

// ============================================================
// Pure Pursuit Path Follower for Mecanum
// Pre-computed cubic bezier paths in PROGMEM
// Uses Platform abstraction layer
// ============================================================

// Cubic Bezier: B(t) = (1-t)³P0 + 3(1-t)²tP1 + 3(1-t)t²P2 + t³P3
struct BezierPoint {
    float x, y;
};

struct BezierSegment {
    BezierPoint p0, p1, p2, p3;  // Control points
    float length_mm;              // Approximate arc length
    float maxSpeed_mm_s;          // Speed limit for this segment
};

// Path = array of bezier segments (stored in PROGMEM)
struct Path {
    const BezierSegment* segments;
    uint8_t numSegments;
    float lookahead_mm;           // Pure pursuit lookahead distance
};

// Robot pose (uses Platform::Pose2D compatible structure)
struct Pose {
    float x, y, heading;  // mm, mm, radians
};

// Convert Platform::Pose2D to local Pose
inline Pose toLocalPose(const Pose2D& p) {
    return Pose{p.x, p.y, p.heading};
}

// Convert local Pose to Platform::Pose2D
inline Pose2D toPlatformPose(const Pose& p) {
    return Pose2D{p.x, p.y, p.heading};
}

// Pure Pursuit Controller
class PurePursuitFollower {
public:
    // Takes Platform::IMecanumDrive interface
    PurePursuitFollower(IMecanumDrive* drive) : _drive(drive) {}

    // Load a path (from PROGMEM)
    void setPath(const Path* path) {
        _path = path;
        _segmentIndex = 0;
        _t = 0.0f;
        _finished = false;
    }

    // Main update loop - call at 50Hz
    bool update(const Pose2D& currentPose, float dt) {
        if (!_path || _finished) return true;

        // Find nearest point on current segment
        BezierSegment seg;
        memcpy_P(&seg, &_path->segments[_segmentIndex], sizeof(BezierSegment));

        // Project current pose onto path to find progress t
        _t = findNearestT(toLocalPose(currentPose), seg);
        
        // If past end of segment, advance
        if (_t >= 1.0f) {
            _segmentIndex++;
            _t = 0.0f;
            if (_segmentIndex >= _path->numSegments) {
                _finished = true;
                _drive->stop();
                return true;
            }
            memcpy_P(&seg, &_path->segments[_segmentIndex], sizeof(BezierSegment));
        }

        // Pure pursuit: find lookahead point
        float lookaheadT = _t + _path->lookahead_mm / seg.length_mm;
        if (lookaheadT > 1.0f) lookaheadT = 1.0f;

        BezierPoint target = evalBezier(seg, lookaheadT);
        BezierPoint tangent = evalBezierTangent(seg, lookaheadT);

        // Compute curvature
        float dx = target.x - currentPose.x;
        float dy = target.y - currentPose.y;
        float targetHeading = atan2f(dy, dx);
        
        // Heading error (shortest angle)
        float headingError = normalizeAngle(targetHeading - currentPose.heading);
        
        // Curvature = 2 * sin(headingError) / lookahead
        float curvature = 2.0f * sinf(headingError) / _path->lookahead_mm;

        // Velocity commands
        float speed = seg.maxSpeed_mm_s;
        ChassisVel cmd;
        cmd.vx = speed * cosf(headingError);  // Forward component
        cmd.vy = speed * sinf(headingError);  // Strafe component
        cmd.omega = -curvature * speed;       // Turn rate

        // Apply heading feedback (from ForesightConfig)
        cmd.omega += 4.37f * headingError;  // headingFeedback P gain

        _drive->setVelocity(cmd);
        return false;
    }

    bool isFinished() const { return _finished; }
    uint8_t currentSegment() const { return _segmentIndex; }

private:
    IMecanumDrive* _drive;
    const Path* _path = nullptr;
    uint8_t _segmentIndex = 0;
    float _t = 0.0f;
    bool _finished = false;

    // Evaluate cubic bezier at t ∈ [0,1]
    static BezierPoint evalBezier(const BezierSegment& seg, float t) {
        float u = 1.0f - t;
        float uu = u * u, uuu = uu * u;
        float tt = t * t, ttt = tt * t;
        
        BezierPoint p;
        p.x = uuu * seg.p0.x + 3 * uu * t * seg.p1.x + 3 * u * tt * seg.p2.x + ttt * seg.p3.x;
        p.y = uuu * seg.p0.y + 3 * uu * t * seg.p1.y + 3 * u * tt * seg.p2.y + ttt * seg.p3.y;
        return p;
    }

    // Tangent vector (derivative)
    static BezierPoint evalBezierTangent(const BezierSegment& seg, float t) {
        float u = 1.0f - t;
        BezierPoint p;
        p.x = 3 * u * u * (seg.p1.x - seg.p0.x) + 
              6 * u * t * (seg.p2.x - seg.p1.x) + 
              3 * t * t * (seg.p3.x - seg.p2.x);
        p.y = 3 * u * u * (seg.p1.y - seg.p0.y) + 
              6 * u * t * (seg.p2.y - seg.p1.y) + 
              3 * t * t * (seg.p3.y - seg.p2.y);
        return p;
    }

    // Approximate arc length (for lookahead)
    static float estimateLength(const BezierSegment& seg) {
        float len = 0;
        BezierPoint prev = seg.p0;
        for (int i = 1; i <= 10; i++) {
            BezierPoint curr = evalBezier(seg, i * 0.1f);
            len += sqrtf((curr.x - prev.x)*(curr.x - prev.x) + (curr.y - prev.y)*(curr.y - prev.y));
            prev = curr;
        }
        return len;
    }

    // Find nearest t on bezier to current pose (Newton-Raphson, 3 iterations)
    float findNearestT(const Pose& pose, const BezierSegment& seg) {
        float t = _t;  // Start from previous t
        for (int iter = 0; iter < 3; iter++) {
            BezierPoint pt = evalBezier(seg, t);
            BezierPoint tangent = evalBezierTangent(seg, t);
            
            float dx = pt.x - pose.x;
            float dy = pt.y - pose.y;
            float dot = dx * tangent.x + dy * tangent.y;
            float tangentMag2 = tangent.x * tangent.x + tangent.y * tangent.y;
            
            if (tangentMag2 < 0.001f) break;
            t -= dot / tangentMag2;
            t = constrain(t, 0.0f, 1.0f);
        }
        return t;
    }

    static float normalizeAngle(float angle) {
        while (angle > PI) angle -= 2 * PI;
        while (angle < -PI) angle += 2 * PI;
        return angle;
    }
};

// ============================================================
// Path Definitions (store in PROGMEM)
// ============================================================

// Example path structure - you'll define actual coordinates
// Coordinates in mm, field is 3660×3660 mm
// Origin (0,0) = bottom-left corner (like FTC)
// +X = right, +Y = up, 0° = +X axis

// Define your paths here using the AutonomousPaths.cpp pattern
// Each path = array of BezierSegment in PROGMEM

#endif