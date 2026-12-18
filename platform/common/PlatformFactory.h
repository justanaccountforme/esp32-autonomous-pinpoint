#pragma once

#include "IPlatform.h"

// Forward declarations
namespace Platform {
class Config;
}

#ifdef PLATFORM_ESP32
#include "../esp32/PoseProviderESP32.h"
#include "../esp32/MecanumDriveESP32.h"
#include "../esp32/TimeSourceESP32.h"
#elif defined(PLATFORM_WEBOTS)
#include "../webots/PoseProviderWebots.h"
#include "../webots/MecanumDriveWebots.h"
#include "../webots/TimeSourceWebots.h"
#endif

namespace Platform {

inline IPoseProvider* createPoseProvider(const Config& config) {
    #ifdef PLATFORM_ESP32
    return new PoseProviderESP32(config);
    #elif defined(PLATFORM_WEBOTS)
    return new PoseProviderWebots(config);
    #else
    #error "No platform target defined. Define PLATFORM_ESP32 or PLATFORM_WEBOTS"
    #endif
}

inline IMecanumDrive* createMecanumDrive(const Config& config) {
    #ifdef PLATFORM_ESP32
    return new MecanumDriveESP32(config);
    #elif defined(PLATFORM_WEBOTS)
    return new MecanumDriveWebots(config);
    #else
    #error "No platform target defined. Define PLATFORM_ESP32 or PLATFORM_WEBOTS"
    #endif
}

inline ITimeSource* createTimeSource(const Config& config) {
    #ifdef PLATFORM_ESP32
    return new TimeSourceESP32(config);
    #elif defined(PLATFORM_WEBOTS)
    return new TimeSourceWebots(config);
    #else
    #error "No platform target defined. Define PLATFORM_ESP32 or PLATFORM_WEBOTS"
    #endif
}

} // namespace Platform