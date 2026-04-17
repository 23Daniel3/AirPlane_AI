#pragma once
// =============================================================================
//  TelemetryManager.hpp — Thread-safe telemetry + command dispatch
//
//  SENDING TELEMETRY (Control Task → PC):
//    // In any Subsystem::periodic():
//    TelemetryManager::getInstance().setField(Protocol::FIELD_ROLL, roll);
//
//  RECEIVING COMMANDS (PC → Control Task):
//    // In AirPlaneContainer::init() or any setup code:
//    TelemetryManager::getInstance().onCommand(Protocol::CMD_ARM, [](float v) {
//        // v == 1.0 → arm, v == 0.0 → disarm
//        CommandScheduler::getInstance().schedule(new ArmCommand());
//    });
//
//  THREAD SAFETY:
//    setField()    → safe from control task (Core 1)
//    buildPacket() → safe from comms task (Core 0)
//    feedBytes()   → call from comms task only
//    onCommand()   → call once at startup, not thread-safe after that
// =============================================================================

#include <cstdint>
#include <cstddef>
#include <functional>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include "Protocol.hpp"

class TelemetryManager {
public:
    using CommandCallback = std::function<void(float value)>;

    static TelemetryManager& getInstance();

    // ---- Telemetry output (ESP32 → PC) ----

    // Set a field value. Safe to call from any task at any time.
    void setField(Protocol::FieldID id, float value);

    // Build a complete binary frame into out_buf.
    // Returns number of bytes written (0 if no data or buffer too small).
    // Only sends fields that have been set at least once.
    size_t buildPacket(uint8_t* out_buf, size_t buf_size);

    // ---- Command input (PC → ESP32) ----

    // Register a callback for a command ID. Call at startup only.
    void onCommand(Protocol::CommandID id, CommandCallback cb);

    // Feed raw received bytes into the parser state machine.
    // Call from comms task whenever data arrives on the socket.
    void feedBytes(const uint8_t* data, size_t len);

private:
    TelemetryManager();
    ~TelemetryManager() = default;
    TelemetryManager(const TelemetryManager&) = delete;
    TelemetryManager& operator=(const TelemetryManager&) = delete;

    // ---- Field storage ----
    struct FieldEntry {
        float value = 0.0f;
        bool  valid = false; // true once setField has been called for this ID
    };
    FieldEntry        m_fields[Protocol::MAX_FIELD_ID];
    SemaphoreHandle_t m_fieldMutex;

    // ---- Command callbacks ----
    CommandCallback m_callbacks[Protocol::MAX_CMD_ID];

    // ---- Parser state machine ----
    enum class ParseState : uint8_t {
        WAIT_SYNC1,
        WAIT_SYNC2,
        WAIT_TYPE,
        WAIT_LEN_LO,
        WAIT_LEN_HI,
        READ_PAYLOAD,
        WAIT_CRC
    };

    ParseState m_parseState  = ParseState::WAIT_SYNC1;
    uint8_t    m_pktType     = 0;
    uint16_t   m_pktLen      = 0;
    uint16_t   m_pktIdx      = 0;
    uint8_t    m_pktBuf[Protocol::MAX_PAYLOAD_BYTES];

    void processByte(uint8_t b);
    void dispatchPacket(uint8_t type, const uint8_t* payload, uint16_t len);
};