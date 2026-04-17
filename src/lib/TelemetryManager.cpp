// =============================================================================
//  TelemetryManager.cpp
// =============================================================================

#include "TelemetryManager.hpp"
#include <cstring>
#include <Arduino.h>

TelemetryManager& TelemetryManager::getInstance() {
    static TelemetryManager instance;
    return instance;
}

TelemetryManager::TelemetryManager() {
    m_fieldMutex = xSemaphoreCreateMutex();
    configASSERT(m_fieldMutex != nullptr);
    memset(m_fields,    0, sizeof(m_fields));
    memset(m_callbacks, 0, sizeof(m_callbacks));
    memset(m_pktBuf,    0, sizeof(m_pktBuf));
}

// =============================================================================
//  Telemetry Output
// =============================================================================

void TelemetryManager::setField(Protocol::FieldID id, float value) {
    if ((size_t)id >= Protocol::MAX_FIELD_ID) return;

    // Mutex with a short timeout — if the comms task holds it, we skip this
    // update rather than blocking the high-priority control loop.
    if (xSemaphoreTake(m_fieldMutex, pdMS_TO_TICKS(2)) == pdTRUE) {
        m_fields[id].value = value;
        m_fields[id].valid = true;
        xSemaphoreGive(m_fieldMutex);
    }
}

size_t TelemetryManager::buildPacket(uint8_t* out_buf, size_t buf_size) {
    // ---- Snapshot field data under lock ----
    Protocol::TelemetryField fields[Protocol::MAX_FIELDS_PER_PACKET];
    uint8_t num_fields = 0;

    if (xSemaphoreTake(m_fieldMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
        for (size_t i = 0; i < Protocol::MAX_FIELD_ID; ++i) {
            if (m_fields[i].valid && num_fields < Protocol::MAX_FIELDS_PER_PACKET) {
                fields[num_fields].id    = (uint8_t)i;
                fields[num_fields].value = m_fields[i].value;
                ++num_fields;
            }
        }
        xSemaphoreGive(m_fieldMutex);
    }

    if (num_fields == 0) return 0;

    // ---- Build payload: [num_fields(1)] + [id(1) + value_f32(4)] × N ----
    const size_t payload_size = 1 + num_fields * sizeof(Protocol::TelemetryField);
    const size_t total_size   = sizeof(Protocol::FrameHeader) + payload_size + 1 /*CRC*/;

    if (total_size > buf_size) return 0;

    // ---- Frame header ----
    Protocol::FrameHeader hdr;
    hdr.sync1  = Protocol::SYNC_1;
    hdr.sync2  = Protocol::SYNC_2;
    hdr.type   = Protocol::PKT_TELEMETRY;
    hdr.length = (uint16_t)payload_size;

    uint8_t* ptr = out_buf;
    memcpy(ptr, &hdr, sizeof(hdr)); ptr += sizeof(hdr);

    // ---- Payload ----
    *ptr++ = num_fields;
    memcpy(ptr, fields, num_fields * sizeof(Protocol::TelemetryField));
    ptr += num_fields * sizeof(Protocol::TelemetryField);

    // ---- CRC covers the payload only ----
    *ptr = Protocol::crc8(out_buf + sizeof(hdr), payload_size);

    return total_size;
}

// =============================================================================
//  Command Input
// =============================================================================

void TelemetryManager::onCommand(Protocol::CommandID id, CommandCallback cb) {
    if ((size_t)id < Protocol::MAX_CMD_ID) {
        m_callbacks[(size_t)id] = cb;
    }
}

void TelemetryManager::feedBytes(const uint8_t* data, size_t len) {
    for (size_t i = 0; i < len; ++i) {
        processByte(data[i]);
    }
}

// =============================================================================
//  Parser State Machine
// =============================================================================

void TelemetryManager::processByte(uint8_t b) {
    switch (m_parseState) {

        case ParseState::WAIT_SYNC1:
            if (b == Protocol::SYNC_1) m_parseState = ParseState::WAIT_SYNC2;
            break;

        case ParseState::WAIT_SYNC2:
            m_parseState = (b == Protocol::SYNC_2)
                           ? ParseState::WAIT_TYPE
                           : ParseState::WAIT_SYNC1;
            break;

        case ParseState::WAIT_TYPE:
            m_pktType    = b;
            m_parseState = ParseState::WAIT_LEN_LO;
            break;

        case ParseState::WAIT_LEN_LO:
            m_pktLen     = (uint16_t)b;
            m_parseState = ParseState::WAIT_LEN_HI;
            break;

        case ParseState::WAIT_LEN_HI:
            m_pktLen |= ((uint16_t)b << 8);
            m_pktIdx  = 0;
            // Sanity check: reject suspiciously large payloads
            m_parseState = (m_pktLen > 0 && m_pktLen <= Protocol::MAX_PAYLOAD_BYTES)
                           ? ParseState::READ_PAYLOAD
                           : ParseState::WAIT_SYNC1;
            break;

        case ParseState::READ_PAYLOAD:
            m_pktBuf[m_pktIdx++] = b;
            if (m_pktIdx >= m_pktLen) {
                m_parseState = ParseState::WAIT_CRC;
            }
            break;

        case ParseState::WAIT_CRC: {
            const uint8_t expected = Protocol::crc8(m_pktBuf, m_pktLen);
            if (b == expected) {
                dispatchPacket(m_pktType, m_pktBuf, m_pktLen);
            } else {
                // CRC mismatch — packet dropped silently
            }
            m_parseState = ParseState::WAIT_SYNC1;
            break;
        }
    }
}

void TelemetryManager::dispatchPacket(uint8_t type, const uint8_t* payload, uint16_t len) {
    if (type == Protocol::PKT_COMMAND) {
        if (len < sizeof(Protocol::CommandPayload)) return;

        Protocol::CommandPayload cmd;
        memcpy(&cmd, payload, sizeof(cmd));

        if ((size_t)cmd.cmd_id < Protocol::MAX_CMD_ID && m_callbacks[cmd.cmd_id]) {
            m_callbacks[cmd.cmd_id](cmd.value);
        }
    }
    // Future: handle PKT_HEARTBEAT, etc.
}