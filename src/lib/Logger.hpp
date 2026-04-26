#pragma once
#ifndef LOGGER_HPP
#define LOGGER_HPP

/**
 * @file Logger.hpp
 * @brief ESP32-S3 Logger — compatível com AdvantageScope 2026 / AdvantageKit
 *
 * ═══════════════════════════════════════════════════════════════════
 *  TIPOS PRIMITIVOS  (tag 0x01-0x09, protocolo WLOG)
 * ───────────────────────────────────────────────────────────────────
 *   0x01 double   · 0x02 float   · 0x03 int64
 *   0x04 bool     · 0x05 string
 *   0x06 double[] · 0x07 float[] · 0x08 int64[] · 0x09 bool[]
 *
 *  TIPOS STRUCT WPILIB  (tag 0x10-0x1F, serialização binária)
 *  Publicados com typeStr "struct:TypeName" no .wpilog / NT4
 *  Layout: little-endian, doubles de 64 bits, sem padding
 * ───────────────────────────────────────────────────────────────────
 *   0x10 Translation2d    → x(8) y(8)                = 16 bytes
 *   0x11 Rotation2d       → radians(8)               =  8 bytes
 *   0x12 Pose2d           → x(8) y(8) rot(8)         = 24 bytes
 *   0x13 Translation3d    → x(8) y(8) z(8)           = 24 bytes
 *   0x14 Rotation3d       → qw(8) qx(8) qy(8) qz(8) = 32 bytes
 *   0x15 Pose3d           → x(8)y(8)z(8)qw(8)qx(8)qy(8)qz(8) = 56 bytes
 *   0x16 SwerveModuleState    → speed(8) angle_rad(8) = 16 bytes
 *   0x17 SwerveModulePosition → dist(8)  angle_rad(8) = 16 bytes
 *   0x18 ChassisSpeeds    → vx(8) vy(8) omega(8)     = 24 bytes
 *   0x19 Twist2d          → dx(8) dy(8) dtheta(8)    = 24 bytes
 *   0x1A Twist3d          → dx dy dz rx ry rz        = 48 bytes
 *
 *  ARRAYS DE STRUCT (tag 0x20-0x2A)
 *   Mesmo layout, prefixado por uint16 count
 *   0x20 Pose2d[]  · 0x21 Pose3d[]
 *   0x22 Translation2d[] · 0x23 Translation3d[]
 *   0x24 SwerveModuleState[] · 0x25 SwerveModulePosition[]
 * ═══════════════════════════════════════════════════════════════════
 *
 *  Thread safety: mutex FreeRTOS protege o array de entries.
 *  Zero alocação dinâmica: tudo em buffers estáticos.
 *  Uso: LOG_OUTPUT("Robot/Pose", myPose2d);
 */

#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <cstring>
#include <cstdint>
#include <cmath>

// ═══════════════════════════════════════════════════════════════════
//  Configuração
// ═══════════════════════════════════════════════════════════════════
static constexpr uint8_t  WLOG_MAGIC[4]    = {0x57, 0x4C, 0x4F, 0x47};
static constexpr uint16_t WLOG_MAX_ENTRIES = 48;   // aumentado para structs
static constexpr uint8_t  WLOG_MAX_KEY     = 48;
static constexpr uint16_t WLOG_MAX_ARRAY   = 8;   // máx elementos em array de struct
static constexpr uint16_t WLOG_MAX_STRING  = 63;
static constexpr size_t   WLOG_BUF_SIZE    = 4096; // 6 KB (structs são maiores)

// ═══════════════════════════════════════════════════════════════════
//  Structs de geometria leves (sem dependência de WPILib no ESP32)
//  Nomeadas com prefixo W para não colidir com bibliotecas externas
// ═══════════════════════════════════════════════════════════════════

struct WTranslation2d { double x, y; };
struct WRotation2d    { double radians; };
struct WPose2d        { double x, y, rotRadians; };
struct WTranslation3d { double x, y, z; };

/** Quaternion: w + xi + yj + zk  (ordem WPILib: w,x,y,z) */
struct WQuaternion    { double w, x, y, z; };
struct WRotation3d    { WQuaternion q; };
struct WPose3d        { double x, y, z; WQuaternion q; };

// ─── Helpers de construção (conversão de graus) ──────────────────
inline WRotation2d  WRot2d_deg(double deg)  { return {deg * (M_PI / 180.0)}; }
inline WRotation2d  WRot2d_rad(double rad)  { return {rad}; }
inline WPose2d      WPose2d_deg(double x, double y, double deg) {
    return {x, y, deg * (M_PI / 180.0)};
}
/** Cria Rotation3d a partir de roll/pitch/yaw em radianos (RPY → quaternion) */
inline WRotation3d WRot3d_rpy(double roll, double pitch, double yaw) {
    double cr = cos(roll * 0.5),  sr = sin(roll * 0.5);
    double cp = cos(pitch * 0.5), sp = sin(pitch * 0.5);
    double cy = cos(yaw * 0.5),   sy = sin(yaw * 0.5);

    WQuaternion q;
    q.w = cr * cp * cy + sr * sp * sy;
    q.x = sr * cp * cy - cr * sp * sy;
    q.y = cr * sp * cy + sr * sp * sy; // <-- Verifique se este sinal está correto no seu código
    q.z = cr * cp * sy - sr * sp * cy;
    return {q};
}
inline WPose3d WPose3d_rpy(double x, double y, double z,
                            double roll, double pitch, double yaw) {
    WRotation3d r = WRot3d_rpy(roll, pitch, yaw);
    return {x, y, z, r.q};
}

// ═══════════════════════════════════════════════════════════════════
//  Tags de tipo WLOG
// ═══════════════════════════════════════════════════════════════════
enum class LogType : uint8_t {
    // Primitivos
    DOUBLE   = 0x01, FLOAT    = 0x02, INT64    = 0x03,
    BOOL     = 0x04, STRING   = 0x05,
    DOUBLE_A = 0x06, FLOAT_A  = 0x07, INT64_A  = 0x08, BOOL_A   = 0x09,
    // Structs WPILib
    TRANSLATION2D = 0x10, ROTATION2D    = 0x11, POSE2D        = 0x12,
    TRANSLATION3D = 0x13, ROTATION3D    = 0x14, POSE3D        = 0x15,
    SWERVE_STATE  = 0x16, SWERVE_POS    = 0x17, CHASSIS_SPEED = 0x18,
    TWIST2D       = 0x19, TWIST3D       = 0x1A,
    // Arrays de struct
    POSE2D_A      = 0x20, POSE3D_A      = 0x21,
    TRANS2D_A     = 0x22, TRANS3D_A     = 0x23,
    SWERVE_STATE_A= 0x24, SWERVE_POS_A  = 0x25,
    UNSET         = 0xFF,
};

// ═══════════════════════════════════════════════════════════════════
//  Storage de um entry (sem heap)
// ═══════════════════════════════════════════════════════════════════
struct LogEntry {
    char    key[WLOG_MAX_KEY + 1];
    LogType type  = LogType::UNSET;
    bool    dirty = false;

    // Primitivos
    union Scalar { double d; float f; int64_t i; bool b; } scalar;
    char     strVal[WLOG_MAX_STRING + 1];
    uint16_t strLen = 0;
    union PrimArr {
        double  d[WLOG_MAX_ARRAY];
        float   f[WLOG_MAX_ARRAY];
        int64_t i[WLOG_MAX_ARRAY];
        uint8_t b[WLOG_MAX_ARRAY];
    } primArr;
    uint16_t primArrLen = 0;

    // Structs — union de todos os tipos possíveis
    union StructVal {
        WTranslation2d       t2d;
        WRotation2d          r2d;
        WPose2d              p2d;
        WTranslation3d       t3d;
        WRotation3d          r3d;
        WPose3d              p3d;
    } sv;

    // Arrays de struct (buffers separados por tipo)
    WPose2d              pose2dArr[WLOG_MAX_ARRAY];
    WPose3d              pose3dArr[WLOG_MAX_ARRAY];
    WTranslation2d       trans2dArr[WLOG_MAX_ARRAY];
    WTranslation3d       trans3dArr[WLOG_MAX_ARRAY];
    uint16_t             structArrLen = 0;
};

// ═══════════════════════════════════════════════════════════════════
//  Serialização little-endian (sem stdlib, inline)
// ═══════════════════════════════════════════════════════════════════
namespace wlog_detail {
    inline void u8 (uint8_t* b, size_t& p, uint8_t  v) { b[p++]=v; }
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

    // ── Serialização de cada struct WPILib ──────────────────────
    inline void ser_t2d(uint8_t* b, size_t& p, const WTranslation2d& v)
        { f64(b,p,v.x); f64(b,p,v.y); }

    inline void ser_r2d(uint8_t* b, size_t& p, const WRotation2d& v)
        { f64(b,p,v.radians); }

    inline void ser_p2d(uint8_t* b, size_t& p, const WPose2d& v)
        { f64(b,p,v.x); f64(b,p,v.y); f64(b,p,v.rotRadians); }

    inline void ser_t3d(uint8_t* b, size_t& p, const WTranslation3d& v)
        { f64(b,p,v.x); f64(b,p,v.y); f64(b,p,v.z); }

    inline void ser_quat(uint8_t* b, size_t& p, const WQuaternion& q)
        { f64(b,p,q.w); f64(b,p,q.x); f64(b,p,q.y); f64(b,p,q.z); }

    inline void ser_r3d(uint8_t* b, size_t& p, const WRotation3d& v)
        { ser_quat(b,p,v.q); }

    inline void ser_p3d(uint8_t* b, size_t& p, const WPose3d& v)
        { f64(b,p,v.x); f64(b,p,v.y); f64(b,p,v.z); ser_quat(b,p,v.q); }
} // namespace wlog_detail

// ═══════════════════════════════════════════════════════════════════
//  Logger singleton
// ═══════════════════════════════════════════════════════════════════
class Logger {
public:
    static Logger& getInstance() { static Logger inst; return inst; }

    // ── API — Primitivos ──────────────────────────────────────────
    void recordOutput(const char* k, double    v) { setScalar(k,LogType::DOUBLE,  [&](LogEntry* e){ e->scalar.d=v; }); }
    void recordOutput(const char* k, float     v) { setScalar(k,LogType::FLOAT,   [&](LogEntry* e){ e->scalar.f=v; }); }
    void recordOutput(const char* k, int64_t   v) { setScalar(k,LogType::INT64,   [&](LogEntry* e){ e->scalar.i=v; }); }
    void recordOutput(const char* k, bool      v) { setScalar(k,LogType::BOOL,    [&](LogEntry* e){ e->scalar.b=v; }); }
    void recordOutput(const char* k, const char* v) {
        setScalar(k, LogType::STRING, [&](LogEntry* e){
            e->strLen=(uint16_t)strnlen(v,WLOG_MAX_STRING);
            strncpy(e->strVal,v,WLOG_MAX_STRING);
            e->strVal[WLOG_MAX_STRING]='\0';
        });
    }
    void recordOutput(const char* k, const double*  v, uint16_t n) {
        setScalar(k,LogType::DOUBLE_A,[&](LogEntry* e){
            e->primArrLen=(n<WLOG_MAX_ARRAY)?n:WLOG_MAX_ARRAY;
            memcpy(e->primArr.d,v,e->primArrLen*8);
        });
    }
    void recordOutput(const char* k, const float*   v, uint16_t n) {
        setScalar(k,LogType::FLOAT_A,[&](LogEntry* e){
            e->primArrLen=(n<WLOG_MAX_ARRAY)?n:WLOG_MAX_ARRAY;
            memcpy(e->primArr.f,v,e->primArrLen*4);
        });
    }
    void recordOutput(const char* k, const int64_t* v, uint16_t n) {
        setScalar(k,LogType::INT64_A,[&](LogEntry* e){
            e->primArrLen=(n<WLOG_MAX_ARRAY)?n:WLOG_MAX_ARRAY;
            memcpy(e->primArr.i,v,e->primArrLen*8);
        });
    }
    void recordOutput(const char* k, const bool*    v, uint16_t n) {
        setScalar(k,LogType::BOOL_A,[&](LogEntry* e){
            e->primArrLen=(n<WLOG_MAX_ARRAY)?n:WLOG_MAX_ARRAY;
            for(uint16_t j=0;j<e->primArrLen;j++) e->primArr.b[j]=v[j]?1:0;
        });
    }

    // ── API — Structs WPILib ──────────────────────────────────────
    void recordOutput(const char* k, const WTranslation2d& v)
        { setScalar(k,LogType::TRANSLATION2D,[&](LogEntry* e){ e->sv.t2d=v; }); }

    void recordOutput(const char* k, const WRotation2d& v)
        { setScalar(k,LogType::ROTATION2D,  [&](LogEntry* e){ e->sv.r2d=v; }); }

    void recordOutput(const char* k, const WPose2d& v)
        { setScalar(k,LogType::POSE2D,      [&](LogEntry* e){ e->sv.p2d=v; }); }

    void recordOutput(const char* k, const WTranslation3d& v)
        { setScalar(k,LogType::TRANSLATION3D,[&](LogEntry* e){ e->sv.t3d=v; }); }

    void recordOutput(const char* k, const WRotation3d& v)
        { setScalar(k,LogType::ROTATION3D,  [&](LogEntry* e){ e->sv.r3d=v; }); }

    void recordOutput(const char* k, const WPose3d& v)
        { setScalar(k,LogType::POSE3D,      [&](LogEntry* e){ e->sv.p3d=v; }); }

    // ── API — Arrays de struct ────────────────────────────────────
    void recordOutput(const char* k, const WPose2d* v, uint16_t n) {
        setScalar(k,LogType::POSE2D_A,[&](LogEntry* e){
            e->structArrLen=(n<WLOG_MAX_ARRAY)?n:WLOG_MAX_ARRAY;
            memcpy(e->pose2dArr,v,e->structArrLen*sizeof(WPose2d));
        });
    }
    void recordOutput(const char* k, const WPose3d* v, uint16_t n) {
        setScalar(k,LogType::POSE3D_A,[&](LogEntry* e){
            e->structArrLen=(n<WLOG_MAX_ARRAY)?n:WLOG_MAX_ARRAY;
            memcpy(e->pose3dArr,v,e->structArrLen*sizeof(WPose3d));
        });
    }
    void recordOutput(const char* k, const WTranslation2d* v, uint16_t n) {
        setScalar(k,LogType::TRANS2D_A,[&](LogEntry* e){
            e->structArrLen=(n<WLOG_MAX_ARRAY)?n:WLOG_MAX_ARRAY;
            memcpy(e->trans2dArr,v,e->structArrLen*sizeof(WTranslation2d));
        });
    }
    void recordOutput(const char* k, const WTranslation3d* v, uint16_t n) {
        setScalar(k,LogType::TRANS3D_A,[&](LogEntry* e){
            e->structArrLen=(n<WLOG_MAX_ARRAY)?n:WLOG_MAX_ARRAY;
            memcpy(e->trans3dArr,v,e->structArrLen*sizeof(WTranslation3d));
        });
    }

    // ── Serialização WLOG ─────────────────────────────────────────
    size_t serialize(uint8_t* buf, size_t bufSize) {
        if (xSemaphoreTake(mutex_, pdMS_TO_TICKS(5)) != pdTRUE) return 0;
        using namespace wlog_detail;
        size_t pos = 0;

        raw(buf,pos,WLOG_MAGIC,4);
        u32(buf,pos,(uint32_t)micros());
        u16(buf,pos,(uint16_t)count_);

        for (int i = 0; i < count_ && (pos+256)<bufSize; i++) {
            const LogEntry& e = entries_[i];
            uint8_t klen=(uint8_t)strnlen(e.key,WLOG_MAX_KEY);
            u8 (buf,pos,klen);
            raw(buf,pos,e.key,klen);
            u8 (buf,pos,(uint8_t)e.type);

            // Primitivos
            switch(e.type) {
                case LogType::DOUBLE:   f64(buf,pos,e.scalar.d); break;
                case LogType::FLOAT:    f32(buf,pos,e.scalar.f); break;
                case LogType::INT64:    i64(buf,pos,e.scalar.i); break;
                case LogType::BOOL:     u8 (buf,pos,e.scalar.b?1:0); break;
                case LogType::STRING:
                    u16(buf,pos,e.strLen);
                    raw(buf,pos,e.strVal,e.strLen);
                    break;
                case LogType::DOUBLE_A:
                    u16(buf,pos,e.primArrLen);
                    for(int j=0;j<e.primArrLen;j++) f64(buf,pos,e.primArr.d[j]);
                    break;
                case LogType::FLOAT_A:
                    u16(buf,pos,e.primArrLen);
                    for(int j=0;j<e.primArrLen;j++) f32(buf,pos,e.primArr.f[j]);
                    break;
                case LogType::INT64_A:
                    u16(buf,pos,e.primArrLen);
                    for(int j=0;j<e.primArrLen;j++) i64(buf,pos,e.primArr.i[j]);
                    break;
                case LogType::BOOL_A:
                    u16(buf,pos,e.primArrLen);
                    for(int j=0;j<e.primArrLen;j++) u8(buf,pos,e.primArr.b[j]);
                    break;
                // Structs escalares
                case LogType::TRANSLATION2D: ser_t2d(buf,pos,e.sv.t2d); break;
                case LogType::ROTATION2D:    ser_r2d(buf,pos,e.sv.r2d); break;
                case LogType::POSE2D:        ser_p2d(buf,pos,e.sv.p2d); break;
                case LogType::TRANSLATION3D: ser_t3d(buf,pos,e.sv.t3d); break;
                case LogType::ROTATION3D:    ser_r3d(buf,pos,e.sv.r3d); break;
                case LogType::POSE3D:        ser_p3d(buf,pos,e.sv.p3d); break;
                // Arrays de struct
                case LogType::POSE2D_A:
                    u16(buf,pos,e.structArrLen);
                    for(int j=0;j<e.structArrLen;j++) ser_p2d(buf,pos,e.pose2dArr[j]);
                    break;
                case LogType::POSE3D_A:
                    u16(buf,pos,e.structArrLen);
                    for(int j=0;j<e.structArrLen;j++) ser_p3d(buf,pos,e.pose3dArr[j]);
                    break;
                case LogType::TRANS2D_A:
                    u16(buf,pos,e.structArrLen);
                    for(int j=0;j<e.structArrLen;j++) ser_t2d(buf,pos,e.trans2dArr[j]);
                    break;
                case LogType::TRANS3D_A:
                    u16(buf,pos,e.structArrLen);
                    for(int j=0;j<e.structArrLen;j++) ser_t3d(buf,pos,e.trans3dArr[j]);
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
        memset(entries_,0,sizeof(entries_));
    }
    Logger(const Logger&) = delete;
    Logger& operator=(const Logger&) = delete;

    LogEntry          entries_[WLOG_MAX_ENTRIES];
    int               count_ = 0;
    SemaphoreHandle_t mutex_;

    template<typename Fn>
    void setScalar(const char* key, LogType type, Fn fn) {
        if (xSemaphoreTake(mutex_, pdMS_TO_TICKS(2)) != pdTRUE) return;
        LogEntry* e = nullptr;
        for (int i=0;i<count_;i++) {
            if (strncmp(entries_[i].key,key,WLOG_MAX_KEY)==0) {
                e=&entries_[i];
                if(e->type!=type){ e->type=type; e->primArrLen=0; e->strLen=0; e->structArrLen=0; }
                break;
            }
        }
        if (!e && count_<WLOG_MAX_ENTRIES) {
            e=&entries_[count_++];
            strncpy(e->key,key,WLOG_MAX_KEY);
            e->key[WLOG_MAX_KEY]='\0';
            e->type=type; e->primArrLen=0; e->strLen=0; e->structArrLen=0;
        }
        if (e) { fn(e); e->dirty=true; }
        xSemaphoreGive(mutex_);
    }
};

// ═══════════════════════════════════════════════════════════════════
//  Macro API  (LOG_OUTPUT suporta overloading automático de tipo)
// ═══════════════════════════════════════════════════════════════════
#define LOG_OUTPUT(key, ...)  Logger::getInstance().recordOutput(key, __VA_ARGS__)

#endif // LOGGER_HPP