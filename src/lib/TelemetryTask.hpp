#pragma once
#ifndef TELEMETRY_TASK_HPP
#define TELEMETRY_TASK_HPP

/**
 * @file TelemetryTask.hpp
 * @brief FreeRTOS task de telemetria para ESP32-S3 — modo Access Point
 *
 * TOPOLOGIA DE REDE:
 *   ┌──────────────┐   WiFi AP    ┌──────────────────┐
 *   │   ESP32-S3   │ ◄──────────► │   PC (cliente)   │
 *   │  192.168.4.1 │              │   192.168.4.x    │
 *   │  softAP      │  UDP bcast   │  wlog_bridge.py  │
 *   │              │─────────────►│  :5800           │
 *   └──────────────┘              └──────────────────┘
 *
 * O ESP32 vira o roteador. O PC conecta na rede "ESP32_Robot".
 * Broadcast UDP garante entrega mesmo sem conhecer o IP do PC.
 *
 * CORES:
 *   Core 0 — TelemetryTask (AP management + UDP send)
 *   Core 1 — ControlTask   (CommandScheduler + LOG_OUTPUT)
 */

#include <Arduino.h>
#include <WiFi.h>
#include <WiFiAP.h>
#include <WiFiUdp.h>
#include "Logger.hpp"

// ─────────────────────────────────────────────
//  Configuração do Access Point e telemetria
// ─────────────────────────────────────────────
struct TelemetryConfig {
    // Access Point
    const char* apSsid;        // SSID da rede criada pelo ESP32
    const char* apPassword;    // Senha WPA2 (mínimo 8 chars; "" = rede aberta)
    uint8_t     apChannel;     // Canal 802.11 (1-13; 1, 6 ou 11 recomendados)
    uint8_t     apMaxClients;  // Clientes simultâneos (máx. 4 no ESP32)

    // Telemetria UDP
    uint16_t    udpPort;       // Porta de destino nos clientes
    uint16_t    rateHz;        // Taxa de envio em Hz

    // FreeRTOS
    bool        fallbackSerial; // Imprime status no Serial se sem clientes
    uint8_t     coreID;         // Core da task (0 recomendado)
    uint16_t    priority;       // Prioridade FreeRTOS
    uint32_t    stackSize;      // Stack em bytes (≥8192 para WiFi)
};

// ─────────────────────────────────────────────
//  Task de telemetria (singleton)
// ─────────────────────────────────────────────
class TelemetryTask {
public:
    static TelemetryTask& getInstance() {
        static TelemetryTask inst;
        return inst;
    }

    /**
     * Inicia o Access Point e cria a task FreeRTOS.
     * @return true se AP e task iniciaram com sucesso
     */
    bool begin(const TelemetryConfig& cfg) {
        config_ = cfg;

        // Sobe o AP antes de criar a task
        apReady_ = initAP();

        BaseType_t r = xTaskCreatePinnedToCore(
            taskEntry,
            "WLOGTelemetry",
            cfg.stackSize,
            this,
            cfg.priority,
            &taskHandle_,
            cfg.coreID
        );

        if (r != pdPASS) {
            Serial.println("[TelemetryTask] ERRO: xTaskCreatePinnedToCore falhou!");
            return false;
        }
        return apReady_;
    }

    /** Para a task e derruba o AP */
    void stop() {
        if (taskHandle_) { vTaskDelete(taskHandle_); taskHandle_ = nullptr; }
        WiFi.softAPdisconnect(true);
        WiFi.mode(WIFI_OFF);
    }

    /** IP do gateway do AP (sempre 192.168.4.1 no Arduino-ESP32) */
    String apIP()         const { return WiFi.softAPIP().toString(); }
    uint8_t clientCount() const { return WiFi.softAPgetStationNum(); }

    struct Stats {
        uint32_t packetsSent    = 0;
        uint32_t packetsDropped = 0;
        uint32_t lastPacketBytes= 0;
        uint32_t peakPacketBytes= 0;
    };
    Stats getStats() const { return stats_; }

private:
    TelemetryTask() = default;
    TelemetryTask(const TelemetryTask&) = delete;
    TelemetryTask& operator=(const TelemetryTask&) = delete;

    TelemetryConfig config_{};
    TaskHandle_t    taskHandle_ = nullptr;
    Stats           stats_{};
    bool            apReady_    = false;

    // Endereço de broadcast da sub-rede 192.168.4.0/24
    static constexpr const char* BROADCAST_ADDR = "192.168.4.255";
    static constexpr size_t      MAX_UDP_PAYLOAD = 1400; // < MTU seguro

    // Buffer estático de TX (não aloca no loop)
    static uint8_t txBuf_[WLOG_BUF_SIZE];

    // ─── Inicializa o Access Point ────────────
    bool initAP() {
        WiFi.mode(WIFI_AP);

        // IP padrão do Arduino-ESP32: 192.168.4.1
        // Para customizar: WiFi.softAPConfig(localIP, gateway, subnet);

        bool ok = WiFi.softAP(
            config_.apSsid,
            (config_.apPassword && strlen(config_.apPassword) >= 8)
                ? config_.apPassword
                : nullptr,              // nullptr = rede aberta
            config_.apChannel,
            0,                          // ssid_hidden = false
            config_.apMaxClients
        );

        if (ok) {
            Serial.printf(
                "[TelemetryTask] AP UP ─ SSID: '%s'  IP: %s  Porta: %u  Canal: %u\n",
                config_.apSsid,
                WiFi.softAPIP().toString().c_str(),
                config_.udpPort,
                config_.apChannel
            );
        } else {
            Serial.println("[TelemetryTask] FALHA ao iniciar Access Point!");
        }
        return ok;
    }

    // ─── Entry point da FreeRTOS task ─────────
    static void taskEntry(void* pv) {
        static_cast<TelemetryTask*>(pv)->run();
        vTaskDelete(nullptr); // nunca deve chegar aqui
    }

    void run() {
        WiFiUDP udp;

        const TickType_t period   = pdMS_TO_TICKS(1000 / config_.rateHz);
        TickType_t       lastWake = xTaskGetTickCount();

        // Aguarda AP ficar disponível (máx. 3 s)
        for (int i = 0; i < 30 && !WiFi.softAPIP().toString().length(); i++) {
            vTaskDelay(pdMS_TO_TICKS(100));
        }

        while (true) {
            vTaskDelayUntil(&lastWake, period);

            // Serializa estado atual do Logger
            const size_t len = Logger::getInstance().serialize(txBuf_, WLOG_BUF_SIZE);
            if (len == 0) continue;

            stats_.lastPacketBytes = (uint32_t)len;
            if (len > stats_.peakPacketBytes) stats_.peakPacketBytes = (uint32_t)len;

            const uint8_t clients = WiFi.softAPgetStationNum();

            if (clients > 0) {
                transmit(udp, txBuf_, len);
            } else if (config_.fallbackSerial) {
                // Sem PC conectado: imprime resumo periódico no Serial
                static uint32_t lastPrint = 0;
                if ((millis() - lastPrint) > 2000) {
                    Serial.printf("[WLOG] Aguardando cliente na rede '%s' (%u bytes/pkt)\n",
                                  config_.apSsid, (unsigned)len);
                    lastPrint = millis();
                }
            }
        }
    }

    // ─── Envia via UDP (com fragmentação se necessário) ───
    void transmit(WiFiUDP& udp, const uint8_t* data, size_t len) {
        if (len <= MAX_UDP_PAYLOAD) {
            // Pacote único
            udp.beginPacket(BROADCAST_ADDR, config_.udpPort);
            udp.write(data, len);
            udp.endPacket() ? stats_.packetsSent++ : stats_.packetsDropped++;
            return;
        }

        // Fragmentação: "WFRG" + total_chunks + chunk_idx + payload
        const uint8_t total  = (uint8_t)((len + MAX_UDP_PAYLOAD - 1) / MAX_UDP_PAYLOAD);
        size_t         offset = 0;

        for (uint8_t ci = 0; ci < total && offset < len; ci++) {
            const size_t  chunk = ((len - offset) < MAX_UDP_PAYLOAD)
                                  ? (len - offset) : MAX_UDP_PAYLOAD;
            const uint8_t hdr[6] = {0x57,0x46,0x52,0x47, total, ci}; // "WFRG"
            udp.beginPacket(BROADCAST_ADDR, config_.udpPort);
            udp.write(hdr,          6);
            udp.write(data + offset, chunk);
            udp.endPacket();
            offset += chunk;
        }
        stats_.packetsSent++;
    }
};

// Definição do buffer estático (header-only)
inline uint8_t TelemetryTask::txBuf_[WLOG_BUF_SIZE];

#endif // TELEMETRY_TASK_HPP
