#pragma once

#include "../common/IPlatform.h"
#include <Wire.h>

using namespace Platform;

// ============================================================
// Pinpoint ESP32 Wrapper - Custom Driver Conforming to IPoseProvider
// Based on GoBILDA Pinpoint Arduino Library register map
// Uses Platform::PinpointData, Platform::Pose2D, Platform::ChassisVel
// ============================================================

#define PINPOINT_I2C_ADDR 0x31

enum PinpointReg : uint8_t {
    REG_DEVICE_ID       = 1,
    REG_DEVICE_VERSION  = 2,
    REG_DEVICE_STATUS   = 3,
    REG_DEVICE_CONTROL  = 4,
    REG_LOOP_TIME       = 5,
    REG_X_ENCODER       = 6,
    REG_Y_ENCODER       = 7,
    REG_X_POS           = 8,
    REG_Y_POS           = 9,
    REG_HEADING         = 10,
    REG_X_VEL           = 11,
    REG_Y_VEL           = 12,
    REG_H_VEL           = 13,
    REG_MM_PER_TICK     = 14,
    REG_X_OFFSET        = 15,
    REG_Y_OFFSET        = 16,
    REG_YAW_SCALAR      = 17,
    REG_BULK_READ       = 18,
    REG_QUAT_W          = 19,
    REG_QUAT_X          = 20,
    REG_QUAT_Y          = 21,
    REG_QUAT_Z          = 22,
    REG_PITCH           = 23,
    REG_ROLL            = 24,
    REG_SET_BULK        = 25
};

// CRC8 (Polynomial 0x31, Init 0x90)
static uint8_t CRC8_TABLE[256];
static bool CRC8_TABLE_INIT = false;

inline void init_crc8_table() {
    if (CRC8_TABLE_INIT) return;
    for (uint16_t i = 0; i < 256; i++) {
        uint8_t crc = i;
        for (uint8_t j = 0; j < 8; j++) {
            if (crc & 0x80) crc = (crc << 1) ^ 0x31;
            else crc <<= 1;
        }
        CRC8_TABLE[i] = crc ^ 0x90;
    }
    CRC8_TABLE_INIT = true;
}

inline uint8_t crc8_compute(const uint8_t* data, uint8_t len) {
    init_crc8_table();
    uint8_t crc = 0x90;
    for (uint8_t i = 0; i < len; i++) {
        crc = CRC8_TABLE[crc ^ data[i]];
    }
    return crc;
}

inline void floatToBytes(float val, uint8_t* bytes) {
    union { float f; uint8_t b[4]; } u;
    u.f = val;
    bytes[0] = u.b[0]; bytes[1] = u.b[1]; bytes[2] = u.b[2]; bytes[3] = u.b[3];
}

inline void uint32ToBytes(uint32_t val, uint8_t* bytes) {
    bytes[0] = val & 0xFF;
    bytes[1] = (val >> 8) & 0xFF;
    bytes[2] = (val >> 16) & 0xFF;
    bytes[3] = (val >> 24) & 0xFF;
}

inline float bytesToFloat(const uint8_t* bytes) {
    union { float f; uint8_t b[4]; } u;
    u.b[0] = bytes[0]; u.b[1] = bytes[1]; u.b[2] = bytes[2]; u.b[3] = bytes[3];
    return u.f;
}

inline uint32_t bytesToUint32(const uint8_t* bytes) {
    return (uint32_t)bytes[0] | ((uint32_t)bytes[1] << 8) | ((uint32_t)bytes[2] << 16) | ((uint32_t)bytes[3] << 24);
}

class PinpointESP32Wrapper {
public:
    PinpointESP32Wrapper() : _wire(&Wire), _hasV2Firmware(false), _lastError(0) {}
    
    bool begin(TwoWire& wire = Wire, uint8_t sda = 1, uint8_t scl = 2, uint32_t freq = 400000) {
        _wire = &wire;
        _wire->begin(sda, scl, freq);
        delay(10);

        uint32_t id = readRegister(REG_DEVICE_ID);
        if (id != 2) {
            _lastError = 1;
            return false;
        }

        uint32_t version = readRegister(REG_DEVICE_VERSION);
        _hasV2Firmware = (version >= 3);

        if (_hasV2Firmware) {
            uint8_t bulkRegs[10] = {
                REG_DEVICE_STATUS, REG_LOOP_TIME,
                REG_X_ENCODER, REG_Y_ENCODER,
                REG_X_POS, REG_Y_POS, REG_HEADING,
                REG_X_VEL, REG_Y_VEL, REG_H_VEL
            };
            writeRegister(REG_SET_BULK, bulkRegs, 10);
        }
        return true;
    }
    
    // Return Platform::PinpointData
    PinpointData readBulk() {
        PinpointData data;
        data.timestamp_ms = millis();

        if (_hasV2Firmware) {
            uint8_t buffer[41];
            _wire->beginTransmission(PINPOINT_I2C_ADDR);
            _wire->write(REG_BULK_READ);
            _wire->endTransmission(false);
            
            uint8_t received = _wire->requestFrom(PINPOINT_I2C_ADDR, 41, true);
            if (received < 40) {
                data.i2cError = true;
                _lastError = 2;
                return data;
            }

            for (uint8_t i = 0; i < 40; i++) buffer[i] = _wire->read();
            uint8_t crc = _wire->read();

            if (crc8_compute(buffer, 40) != crc) {
                data.crcError = true;
                _lastError = 3;
                return data;
            }

            // Parse bulk data: status, loopTime, encoderX, encoderY, X_POS, Y_POS, HEADING, X_VEL, Y_VEL, H_VEL
            uint32_t statusRaw = bytesToUint32(&buffer[0]);
            data.pose.x = bytesToFloat(&buffer[16]);
            data.pose.y = bytesToFloat(&buffer[20]);
            data.pose.heading = bytesToFloat(&buffer[24]) * PI / 180.0f; // deg to rad
            data.velocity.vx = bytesToFloat(&buffer[28]);
            data.velocity.vy = bytesToFloat(&buffer[32]);
            data.velocity.omega = bytesToFloat(&buffer[36]) * PI / 180.0f;
            
            // Parse status
            data.ready = !(statusRaw & 0b000001) && !(statusRaw & 0b000010);
            data.crcError = false;
            data.i2cError = false;
        } else {
            data.pose.x = readFloatRegister(REG_X_POS);
            data.pose.y = readFloatRegister(REG_Y_POS);
            data.pose.heading = readFloatRegister(REG_HEADING) * PI / 180.0f;
            data.velocity.vx = readFloatRegister(REG_X_VEL);
            data.velocity.vy = readFloatRegister(REG_Y_VEL);
            data.velocity.omega = readFloatRegister(REG_H_VEL) * PI / 180.0f;
            
            uint32_t statusRaw = readRegister(REG_DEVICE_STATUS);
            data.ready = !(statusRaw & 0b000001) && !(statusRaw & 0b000010);
        }

        return data;
    }
    
    void setOffsets(float x_mm, float y_mm) {
        uint8_t buf[4];
        floatToBytes(x_mm, buf); writeRegister(REG_X_OFFSET, buf, 4);
        floatToBytes(y_mm, buf); writeRegister(REG_Y_OFFSET, buf, 4);
    }
    
    void setEncoderDirections(bool xForward, bool yForward) {
        uint32_t ctrl = 0;
        ctrl |= (xForward ? (1 << 3) : (1 << 2));
        ctrl |= (yForward ? (1 << 5) : (1 << 4));
        uint8_t buf[4];
        uint32ToBytes(ctrl, buf);
        writeRegister(REG_DEVICE_CONTROL, buf, 4);
    }
    
    void setEncoderResolution(float mmPerTick) {
        uint8_t buf[4];
        floatToBytes(mmPerTick, buf);
        writeRegister(REG_MM_PER_TICK, buf, 4);
    }
    
    void setOrigin(float x_mm, float y_mm, float heading_rad) {
        uint8_t buf[4];
        floatToBytes(x_mm, buf); writeRegister(REG_X_POS, buf, 4);
        floatToBytes(y_mm, buf); writeRegister(REG_Y_POS, buf, 4);
        floatToBytes(heading_rad * 180.0f / PI, buf); writeRegister(REG_HEADING, buf, 4);
    }
    
    int getLastError() const { return _lastError; }
    bool hasV2Firmware() const { return _hasV2Firmware; }

private:
    TwoWire* _wire;
    bool _hasV2Firmware;
    int _lastError;
    static constexpr uint8_t PINPOINT_DEVICE_ID = 2;

    uint32_t readRegister(uint8_t reg) {
        _wire->beginTransmission(PINPOINT_I2C_ADDR);
        _wire->write(reg);
        _wire->endTransmission(false);
        
        uint8_t count = _hasV2Firmware ? 5 : 4;
        uint8_t received = _wire->requestFrom(PINPOINT_I2C_ADDR, count, true);
        if (received < 4) {
            _lastError = 2;
            return 0;
        }

        uint8_t buf[4];
        for (uint8_t i = 0; i < 4; i++) buf[i] = _wire->read();
        
        if (_hasV2Firmware) {
            uint8_t crc = _wire->read();
            if (crc8_compute(buf, 4) != crc) {
                _lastError = 3;
                return 0;
            }
        }
        return bytesToUint32(buf);
    }
    
    float readFloatRegister(uint8_t reg) {
        _wire->beginTransmission(PINPOINT_I2C_ADDR);
        _wire->write(reg);
        _wire->endTransmission(false);
        
        uint8_t count = _hasV2Firmware ? 5 : 4;
        uint8_t received = _wire->requestFrom(PINPOINT_I2C_ADDR, count, true);
        if (received < 4) {
            _lastError = 2;
            return 0.0f;
        }

        uint8_t buf[4];
        for (uint8_t i = 0; i < 4; i++) buf[i] = _wire->read();
        
        if (_hasV2Firmware) {
            uint8_t crc = _wire->read();
            if (crc8_compute(buf, 4) != crc) {
                _lastError = 3;
                return 0.0f;
            }
        }
        return bytesToFloat(buf);
    }
    
    void writeRegister(uint8_t reg, const uint8_t* data, uint8_t len) {
        _wire->beginTransmission(PINPOINT_I2C_ADDR);
        _wire->write(reg);
        _wire->write(data, len);
        _wire->endTransmission(true);
    }
};