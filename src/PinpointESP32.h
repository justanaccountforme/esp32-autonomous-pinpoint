#pragma once

#include <Arduino.h>
#include <Wire.h>

// ============================================================
// Pinpoint ESP32 Driver - Zero-STL, Fixed Buffers
// Adapted from goBILDA Pinpoint Arduino Library
// I2C Address: 0x31, Registers little-endian
// ============================================================

#define PINPOINT_I2C_ADDR 0x31

// Pinpoint Register Map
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

// Device Status Bitfield
struct PinpointStatus {
    bool ready = false;
    bool calibrating = false;
    bool xPodDetected = false;
    bool yPodDetected = false;
    bool faultImuRunaway = false;
    bool faultBadWriteCRC = false;
    bool faultBadRead = false;
    
    static PinpointStatus fromRaw(uint32_t raw) {
        PinpointStatus s;
        s.ready = !(raw & 0b000001) && !(raw & 0b000010);  // NOT_READY or CALIBRATING
        s.calibrating = (raw & 0b000100);
        s.xPodDetected = (raw & 0b001000);
        s.yPodDetected = (raw & 0b010000);
        return s;
    }
};

// Bulk Read Data Structure (fixed size, no STL)
struct PinpointData {
    PinpointStatus status;
    uint32_t loopTimeUs = 0;
    int32_t encoderX = 0;
    int32_t encoderY = 0;
    float x_mm = 0.0f;
    float y_mm = 0.0f;
    float heading_rad = 0.0f;
    float velX_mm_s = 0.0f;
    float velY_mm_s = 0.0f;
    float velH_rad_s = 0.0f;
    float mmPerTick = 0.0f;
    float offsetX_mm = 0.0f;
    float offsetY_mm = 0.0f;
    float yawScalar = 0.0f;
    bool crcError = false;
    bool i2cError = false;
    uint32_t timestamp_ms = 0;
};

// CRC8 (Polynomial 0x31, Init 0x90) - computed at compile time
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

// Float/Int byte conversion (little-endian)
inline void floatToBytes(float val, uint8_t* bytes) {
    union { float f; uint8_t b[4]; } u;
    u.f = val;
    bytes[0] = u.b[0];
    bytes[1] = u.b[1];
    bytes[2] = u.b[2];
    bytes[3] = u.b[3];
}

inline void uint32ToBytes(uint32_t val, uint8_t* bytes) {
    bytes[0] = val & 0xFF;
    bytes[1] = (val >> 8) & 0xFF;
    bytes[2] = (val >> 16) & 0xFF;
    bytes[3] = (val >> 24) & 0xFF;
}

inline float bytesToFloat(const uint8_t* bytes) {
    union { float f; uint8_t b[4]; } u;
    u.b[0] = bytes[0];
    u.b[1] = bytes[1];
    u.b[2] = bytes[2];
    u.b[3] = bytes[3];
    return u.f;
}

inline int32_t bytesToInt32(const uint8_t* bytes) {
    return (int32_t)(
        (uint32_t)bytes[0] |
        ((uint32_t)bytes[1] << 8) |
        ((uint32_t)bytes[2] << 16) |
        ((uint32_t)bytes[3] << 24)
    );
}

inline uint32_t bytesToUint32(const uint8_t* bytes) {
    return (uint32_t)bytes[0] |
           ((uint32_t)bytes[1] << 8) |
           ((uint32_t)bytes[2] << 16) |
           ((uint32_t)bytes[3] << 24);
}

// ============================================================
// PinpointESP32 Class
// ============================================================
class PinpointESP32 {
public:
    PinpointESP32() : _wire(&Wire), _hasV2Firmware(false), _lastError(0) {}

    // Initialize with custom I2C pins (ESP32-S3: SDA=1, SCL=2 default)
    bool begin(TwoWire& wire = Wire, uint8_t sda = 1, uint8_t scl = 2, uint32_t freq = 400000) {
        _wire = &wire;
        _wire->begin(sda, scl, freq);
        delay(10);

        uint32_t id = readRegister(REG_DEVICE_ID);
        if (id != 2) {
            _lastError = 1; // Wrong device ID
            return false;
        }

        uint32_t version = readRegister(REG_DEVICE_VERSION);
        _hasV2Firmware = (version >= 3);

        // Configure bulk read for essential registers (10 registers × 4 bytes = 40 bytes)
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

    // One-shot bulk read - returns all fused data
    PinpointData readBulk() {
        PinpointData data;
        data.timestamp_ms = millis();

        if (_hasV2Firmware) {
            // Bulk read: 10 registers × 4 bytes + 1 CRC = 41 bytes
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

            for (uint8_t i = 0; i < 40; i++) {
                buffer[i] = _wire->read();
            }
            uint8_t crc = _wire->read();

            if (crc8_compute(buffer, 40) != crc) {
                data.crcError = true;
                _lastError = 3;
                return data;
            }

            // Parse bulk data (10 registers × 4 bytes)
            data.status = PinpointStatus::fromRaw(bytesToUint32(&buffer[0]));
            data.loopTimeUs = bytesToUint32(&buffer[4]);
            data.encoderX = bytesToInt32(&buffer[8]);
            data.encoderY = bytesToInt32(&buffer[12]);
            data.x_mm = bytesToFloat(&buffer[16]);
            data.y_mm = bytesToFloat(&buffer[20]);
            data.heading_rad = bytesToFloat(&buffer[24]);
            data.velX_mm_s = bytesToFloat(&buffer[28]);
            data.velY_mm_s = bytesToFloat(&buffer[32]);
            data.velH_rad_s = bytesToFloat(&buffer[36]);

        } else {
            // V1 firmware - individual reads
            data.status = PinpointStatus::fromRaw(readRegister(REG_DEVICE_STATUS));
            data.loopTimeUs = readRegister(REG_LOOP_TIME);
            data.encoderX = (int32_t)readRegister(REG_X_ENCODER);
            data.encoderY = (int32_t)readRegister(REG_Y_ENCODER);
            data.x_mm = readFloatRegister(REG_X_POS);
            data.y_mm = readFloatRegister(REG_Y_POS);
            data.heading_rad = readFloatRegister(REG_HEADING);
            data.velX_mm_s = readFloatRegister(REG_X_VEL);
            data.velY_mm_s = readFloatRegister(REG_Y_VEL);
            data.velH_rad_s = readFloatRegister(REG_H_VEL);
        }

        data.mmPerTick = readFloatRegister(REG_MM_PER_TICK);
        data.offsetX_mm = readFloatRegister(REG_X_OFFSET);
        data.offsetY_mm = readFloatRegister(REG_Y_OFFSET);
        data.yawScalar = readFloatRegister(REG_YAW_SCALAR);

        return data;
    }

    // Configuration (match FTC PinpointConfig)
    void setOffsets(float x_mm, float y_mm) {
        uint8_t buf[4];
        floatToBytes(x_mm, buf); writeRegister(REG_X_OFFSET, buf, 4);
        floatToBytes(y_mm, buf); writeRegister(REG_Y_OFFSET, buf, 4);
    }

    void setEncoderDirections(bool xForward, bool yForward) {
        uint32_t ctrl = 0;
        // Bit 2: X backward, Bit 3: X forward, Bit 4: Y backward, Bit 5: Y forward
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

    void setYawScalar(float scalar) {
        uint8_t buf[4];
        floatToBytes(scalar, buf);
        writeRegister(REG_YAW_SCALAR, buf, 4);
    }

    // Origin setting (call once at autonomous init - like FTC setPose)
    void setOrigin(float x_mm, float y_mm, float heading_rad) {
        uint8_t buf[4];
        floatToBytes(x_mm, buf); writeRegister(REG_X_POS, buf, 4);
        floatToBytes(y_mm, buf); writeRegister(REG_Y_POS, buf, 4);
        floatToBytes(heading_rad, buf); writeRegister(REG_HEADING, buf, 4);
    }

    void recalibrateIMU() {
        uint8_t buf[4] = {1, 0, 0, 0}; // Bit 0
        writeRegister(REG_DEVICE_CONTROL, buf, 4);
    }

    void resetPositionAndIMU() {
        uint8_t buf[4] = {2, 0, 0, 0}; // Bit 1
        writeRegister(REG_DEVICE_CONTROL, buf, 4);
    }

    int getLastError() const { return _lastError; }
    bool hasV2Firmware() const { return _hasV2Firmware; }

private:
    TwoWire* _wire;
    bool _hasV2Firmware;
    int _lastError;

    uint32_t readRegister(uint8_t reg) {
        _wire->beginTransmission(PINPOINT_I2C_ADDR);
        _wire->write(reg);
        _wire->endTransmission(false);
        
        uint8_t count = _hasV2Firmware ? 5 : 4; // +1 CRC for V2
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