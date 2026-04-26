#pragma once
#ifndef LOGGER_HPP
#define LOGGER_HPP

/**
 * @file Logger.hpp
 * @brief ESP32-S3 Logger compatível com AdvantageKit / AdvantageScope
 *
 * Protocolo de serialização: binário WLOG (custom, leve, sem heap)
 * Formato do pacote UDP:
 *   [4 bytes] magic: 0x57 0x4C 0x4F 0x47  ("WLOG")
 *   [4 bytes] timestamp_us (uint32, little-endian) — micros() do ESP
 *   [2 bytes] entry_count (uint16, little-endian)
 *   Para cada entry:
 *     [1 byte]  key_len
 *     [N bytes] key (sem null terminator)
 *     [1 byte]  type tag (veja LogType)
 *     [M bytes] value (dependente do tipo)
 *
 * Tipos suportados (LogType):
 *   0x01 = double   (8 bytes IEEE 754 LE)
 *   0x02 = float    (4 bytes IEEE 754 LE)
 *   0x03 = int64    (8 bytes signed LE)
 *   0x04 = bool     (1 byte, 0/1)
 *   0x05 = string   (uint16 len + N bytes UTF-8)
 *   0x06 = double[] (uint16 count + count×8 bytes)
 *   0x07 = float[]  (uint16 count + count×4 bytes)
 *   0x08 = int64[]  (uint16 count + count×8 bytes)
 *   0x09 = bool[]   (uint16 count + count bytes)
 *
 * Thread safety: mutex FreeRTOS protege entries[] contra acesso simultâneo
 *   de Core 0 (serialize) e Core 1 (recordOutput).
 * Sem alocação dinâmica: tudo em buffers estáticos dimensionados em compile-time.
 */

#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <cstring>
#include <cstdint>
#include <cmath>

// ─────────────────────────────────────────────
//  Dimensionamento (ajuste conforme necessário)
// ─────────────────────────────────────────────
static constexpr uint8_t  WLOG_MAGIC[4]    = {0x57, 0x4C, 0x4F, 0x47};
static constexpr uint16_t WLOG_MAX_ENTRIES = 64;   // máx. chaves distintas
static constexpr uint8_t  WLOG_MAX_KEY     = 48;   // bytes por chave (sem null)
static constexpr uint16_t WLOG_MAX_ARRAY   = 32;   // elementos por array
static constexpr uint16_t WLOG_MAX_STRING  = 63;   // bytes por string
static constexpr size_t   WLOG_BUF_SIZE    = 2048; // buffer de serialização

// ─────────────────────────────────────────────
//  Tipos de dado (espelhados no wlog_bridge.py)
// ─────────────────────────────────────────────
enum class LogType : uint8_t {
    DOUBLE   = 0x01,
    FLOAT    = 0x02,
    INT64    = 0x03,
    BOOL     = 0x04,
    STRING   = 0x05,
    DOUBLE_A = 0x06,
    FLOAT_A  = 0x07,
    INT64_A  = 0x08,
    BOOL_A   = 0x09,
    UNSET    = 0xFF,
};

// ─────────────────────────────────────────────
//  Entry de log (sem heap)
// ─────────────────────────────────────────────
struct LogEntry {
    char    key[WLOG_MAX_KEY + 1];
    LogType type   = LogType::UNSET;
    bool    dirty  = false;

    union Scalar { double d; float f; int64_t i; bool b; } scalar;

    char     strVal[WLOG_MAX_STRING + 1];
    uint16_t strLen = 0;

    union ArrayBuf {
        double  d[WLOG_MAX_ARRAY];
        float   f[WLOG_MAX_ARRAY];
        int64_t i[WLOG_MAX_ARRAY];
        uint8_t b[WLOG_MAX_ARRAY];
    } arr;
    uint16_t arrLen = 0;
};

// ─────────────────────────────────────────────
//  Serialização little-endian sem stdlib
// ─────────────────────────────────────────────
namespace wlog_detail {
    inline void u8 (uint8_t* b, size_t& p, uint8_t  v) { b[p++] = v; }
    inline void u16(uint8_t* b, size_t& p, uint16_t v) { b[p++]=v&0xFF; b[p++]=(v>>8)&0xFF; }
    inline void u32(uint8_t* b, size_t& p, uint32_t v) {
        b[p++]=v&0xFF; b[p++]=(v>>8)&0xFF; b[p++]=(v>>16)&0xFF; b[p++]=(v>>24)&0xFF;
    }
    inline void i64(uint8_t* b, size_t& p, int64_t v) {
        uint64_t u=(uint64_t)v;
        for(int i=0;i<8;i++) b[p++]=(u>>(i*8))&0xFF;
    }
    inline void f64(uint8_t* b, size_t& p, double  v) { uint64_t u; memcpy(&u,&v,8); i64(b,p,(int64_t)u); }
    inline void f32(uint8_t* b, size_t& p, float   v) { uint32_t u; memcpy(&u,&v,4); u32(b,p,u); }
    inline void raw(uint8_t* b, size_t& p, const void* s, size_t n) { memcpy(b+p,s,n); p+=n; }
}

// ─────────────────────────────────────────────
//  Logger singleton
// ─────────────────────────────────────────────
class Logger {
public:
    static Logger& getInstance() { static Logger inst; return inst; }

    // ── recordOutput overloads ────────────────

    void recordOutput(const char* k, double    v) { set(k,LogType::DOUBLE,  [&](LogEntry* e){ e->scalar.d=v; }); }
    void recordOutput(const char* k, float     v) { set(k,LogType::FLOAT,   [&](LogEntry* e){ e->scalar.f=v; }); }
    void recordOutput(const char* k, int64_t   v) { set(k,LogType::INT64,   [&](LogEntry* e){ e->scalar.i=v; }); }
    void recordOutput(const char* k, int       v) { recordOutput(k,(int64_t)v); }
    void recordOutput(const char* k, uint32_t  v) { recordOutput(k,(int64_t)v); }
    void recordOutput(const char* k, bool      v) { set(k,LogType::BOOL,    [&](LogEntry* e){ e->scalar.b=v; }); }
    void recordOutput(const char* k, const char* v) {
        set(k, LogType::STRING, [&](LogEntry* e){
            e->strLen = (uint16_t)strnlen(v, WLOG_MAX_STRING);
            strncpy(e->strVal, v, WLOG_MAX_STRING);
            e->strVal[WLOG_MAX_STRING] = '\0';
        });
    }
    void recordOutput(const char* k, const double*  v, uint16_t n) {
        set(k, LogType::DOUBLE_A, [&](LogEntry* e){
            e->arrLen = (n < WLOG_MAX_ARRAY) ? n : WLOG_MAX_ARRAY;
            memcpy(e->arr.d, v, e->arrLen * 8);
        });
    }
    void recordOutput(const char* k, const float*   v, uint16_t n) {
        set(k, LogType::FLOAT_A, [&](LogEntry* e){
            e->arrLen = (n < WLOG_MAX_ARRAY) ? n : WLOG_MAX_ARRAY;
            memcpy(e->arr.f, v, e->arrLen * 4);
        });
    }
    void recordOutput(const char* k, const int64_t* v, uint16_t n) {
        set(k, LogType::INT64_A, [&](LogEntry* e){
            e->arrLen = (n < WLOG_MAX_ARRAY) ? n : WLOG_MAX_ARRAY;
            memcpy(e->arr.i, v, e->arrLen * 8);
        });
    }
    void recordOutput(const char* k, const bool*    v, uint16_t n) {
        set(k, LogType::BOOL_A, [&](LogEntry* e){
            e->arrLen = (n < WLOG_MAX_ARRAY) ? n : WLOG_MAX_ARRAY;
            for(uint16_t j=0;j<e->arrLen;j++) e->arr.b[j] = v[j]?1:0;
        });
    }

    /**
     * Serializa todos os entries no buffer binário WLOG.
     * Retorna bytes escritos (0 se mutex não disponível).
     * Chamado pela TelemetryTask no Core 0.
     */
    size_t serialize(uint8_t* buf, size_t bufSize) {
        if (xSemaphoreTake(mutex_, pdMS_TO_TICKS(5)) != pdTRUE) return 0;

        using namespace wlog_detail;
        size_t pos = 0;

        raw(buf, pos, WLOG_MAGIC, 4);
        u32(buf, pos, (uint32_t)micros());
        u16(buf, pos, (uint16_t)count_);

        for (int i = 0; i < count_ && (pos + 128) < bufSize; i++) {
            const LogEntry& e = entries_[i];
            uint8_t klen = (uint8_t)strnlen(e.key, WLOG_MAX_KEY);
            u8 (buf, pos, klen);
            raw(buf, pos, e.key, klen);
            u8 (buf, pos, (uint8_t)e.type);

            switch (e.type) {
                case LogType::DOUBLE:   f64(buf,pos,e.scalar.d); break;
                case LogType::FLOAT:    f32(buf,pos,e.scalar.f); break;
                case LogType::INT64:    i64(buf,pos,e.scalar.i); break;
                case LogType::BOOL:     u8 (buf,pos,e.scalar.b?1:0); break;
                case LogType::STRING:
                    u16(buf,pos,e.strLen);
                    raw(buf,pos,e.strVal,e.strLen);
                    break;
                case LogType::DOUBLE_A:
                    u16(buf,pos,e.arrLen);
                    for(int j=0;j<e.arrLen;j++) f64(buf,pos,e.arr.d[j]);
                    break;
                case LogType::FLOAT_A:
                    u16(buf,pos,e.arrLen);
                    for(int j=0;j<e.arrLen;j++) f32(buf,pos,e.arr.f[j]);
                    break;
                case LogType::INT64_A:
                    u16(buf,pos,e.arrLen);
                    for(int j=0;j<e.arrLen;j++) i64(buf,pos,e.arr.i[j]);
                    break;
                case LogType::BOOL_A:
                    u16(buf,pos,e.arrLen);
                    for(int j=0;j<e.arrLen;j++) u8(buf,pos,e.arr.b[j]);
                    break;
                default: break;
            }
        }

        xSemaphoreGive(mutex_);
        return pos;
    }

    int entryCount() const { return count_; }

private:
    Logger() {
        mutex_ = xSemaphoreCreateMutex();
        memset(entries_, 0, sizeof(entries_));
    }
    Logger(const Logger&) = delete;
    Logger& operator=(const Logger&) = delete;

    LogEntry          entries_[WLOG_MAX_ENTRIES];
    int               count_ = 0;
    SemaphoreHandle_t mutex_;

    // Helper genérico para atualizar entry com lambda
    template<typename Fn>
    void set(const char* key, LogType type, Fn fn) {
        if (xSemaphoreTake(mutex_, pdMS_TO_TICKS(2)) != pdTRUE) return;
        LogEntry* e = nullptr;
        for (int i = 0; i < count_; i++) {
            if (strncmp(entries_[i].key, key, WLOG_MAX_KEY) == 0) {
                e = &entries_[i];
                if (e->type != type) { e->type=type; e->arrLen=0; e->strLen=0; }
                break;
            }
        }
        if (!e && count_ < WLOG_MAX_ENTRIES) {
            e = &entries_[count_++];
            strncpy(e->key, key, WLOG_MAX_KEY);
            e->key[WLOG_MAX_KEY] = '\0';
            e->type   = type;
            e->arrLen = 0;
            e->strLen = 0;
        }
        if (e) { fn(e); e->dirty = true; }
        xSemaphoreGive(mutex_);
    }
};

// ─────────────────────────────────────────────
//  Macro API (estilo AdvantageKit)
// ─────────────────────────────────────────────
#define LOG_OUTPUT(key, ...)  Logger::getInstance().recordOutput(key, __VA_ARGS__)

#endif // LOGGER_HPP
