#pragma once
// =============================================================================
//  Protocol.hpp — Binary framing protocol (ESP32 ↔ PC)
//
//  WHY BINARY INSTEAD OF JSON?
//    - A JSON telemetry packet with 6 floats ≈ 80-120 bytes
//    - The equivalent binary packet ≈ 40 bytes (2-3× smaller)
//    - No dynamic allocation, no parsing ambiguity, no newline-splitting hacks
//    - CRC8 validation catches corrupted packets cleanly
//
//  FRAME FORMAT:
//    [0xAA][0x55][TYPE(1)][LEN_LO(1)][LEN_HI(1)][PAYLOAD(N)][CRC8(1)]
//
//  TELEMETRY PAYLOAD (ESP32 → PC):
//    [num_fields(1)] [ {field_id(1), value_f32(4)} × num_fields ]
//
//  COMMAND PAYLOAD (PC → ESP32):
//    [cmd_id(1)] [value_f32(4)]
//
//  TO ADD A NEW TELEMETRY FIELD:
//    1. Add an entry to FieldID below
//    2. Mirror it in dashboard/dashboard.py → FIELD_NAMES dict
//    3. Call TelemetryManager::getInstance().setField(FIELD_XXX, val) in periodic()
//
//  TO ADD A NEW COMMAND:
//    1. Add an entry to CommandID below
//    2. Mirror it in dashboard/dashboard.py → CMD_* constants
//    3. Call TelemetryManager::getInstance().onCommand(CMD_XXX, callback)
// =============================================================================

#include <cstdint>
#include <cstddef>

namespace Protocol {

// ---- Sync bytes ----
constexpr uint8_t SYNC_1 = 0xAA;
constexpr uint8_t SYNC_2 = 0x55;

// ---- Packet types ----
constexpr uint8_t PKT_TELEMETRY = 0x54; // 'T'
constexpr uint8_t PKT_COMMAND   = 0x43; // 'C'
constexpr uint8_t PKT_HEARTBEAT = 0x48; // 'H'

// ---- Telemetry Field IDs ----
// Add new fields at the end to preserve backward compatibility.
enum FieldID : uint8_t {
    FIELD_ROLL          = 0x01,
    FIELD_PITCH         = 0x02,
    FIELD_YAW           = 0x03,
    FIELD_ACCEL_X       = 0x04,
    FIELD_ACCEL_Y       = 0x05,
    FIELD_ACCEL_Z       = 0x06,
    FIELD_ALTITUDE      = 0x07,
    FIELD_AIRSPEED      = 0x08,
    FIELD_BATTERY_V     = 0x09,
    FIELD_LOOP_TIME_US  = 0x0A, // Control loop execution time (diagnostics)
    FIELD_RSSI          = 0x0B,
};

// ---- Command IDs (PC → ESP32) ----
enum CommandID : uint8_t {
    CMD_SET_THROTTLE  = 0x01, // value: 0.0 – 100.0 %
    CMD_SET_AILERON   = 0x02, // value: -100.0 – 100.0 %
    CMD_SET_ELEVATOR  = 0x03, // value: -100.0 – 100.0 %
    CMD_SET_RUDDER    = 0x04, // value: -100.0 – 100.0 %
    CMD_ARM           = 0x10, // value: 1.0 to arm, 0.0 to disarm
    CMD_DISARM        = 0x11,
    CMD_CALIBRATE_IMU = 0x20,
};

// ---- Protocol limits ----
constexpr size_t MAX_FIELDS_PER_PACKET = 20;
constexpr size_t MAX_FIELD_ID          = 32;
constexpr size_t MAX_CMD_ID            = 32;
constexpr size_t MAX_PAYLOAD_BYTES     = 128;

// ---- CRC-8 (Dallas/Maxim polynomial 0x31) ----
inline uint8_t crc8(const uint8_t* data, size_t len) {
    uint8_t crc = 0x00;
    for (size_t i = 0; i < len; ++i) {
        crc ^= data[i];
        for (int j = 0; j < 8; ++j) {
            crc = (crc & 0x80) ? ((crc << 1) ^ 0x31) : (crc << 1);
        }
    }
    return crc;
}

// ---- Packed structures ----
#pragma pack(push, 1)

struct FrameHeader {
    uint8_t  sync1;   // SYNC_1
    uint8_t  sync2;   // SYNC_2
    uint8_t  type;    // PKT_*
    uint16_t length;  // Payload length in bytes (little-endian)
};

struct TelemetryField {
    uint8_t id;     // FieldID
    float   value;  // IEEE 754 little-endian
};

struct CommandPayload {
    uint8_t cmd_id; // CommandID
    float   value;
};

#pragma pack(pop)

} // namespace Protocol