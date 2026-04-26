/**
 * @file main.cpp
 * @brief AirPlane FCS + WLOG Telemetry — ESP-IDF style, modo Access Point
 *
 * CORE ALLOCATION:
 *   Core 0 → TelemetryTask  (AP Wi-Fi + UDP broadcast a 50 Hz)
 *   Core 1 → ControlTask    (CommandScheduler a 100 Hz + LOG_OUTPUT)
 *
 * TOPOLOGIA DE REDE:
 *   ESP32 cria a rede Wi-Fi "AirPlane_FCS".
 *   PC conecta nessa rede e roda wlog_bridge.py.
 *   AdvantageScope conecta ao NT4 server em 127.0.0.1.
 *
 * COMO USAR:
 *   1. Grave este firmware no ESP32-S3.
 *   2. No PC: conecte ao Wi-Fi "AirPlane_FCS" (senha: robotics1234)
 *   3. No PC: python wlog_bridge.py
 *   4. No AdvantageScope: File > Connect to Robot > address = 127.0.0.1
 */

#include <Arduino.h>
#include "nvs_flash.h"
#include "esp_log.h"

#include "Logger.hpp"
#include "TelemetryTask.hpp"
#include "CommandScheduler.hpp"
#include "AirPlaneContainer.hpp"

static const char* TAG = "Main";

// ─── Configuração do Access Point ───────────────────────────────────────────
static const TelemetryConfig TELEM_CFG = {
    /* apSsid        */ "AirPlane_FCS",
    /* apPassword    */ "robotics1234",   // mín. 8 chars; use "" para rede aberta
    /* apChannel     */ 6,               // canal 1, 6 ou 11 (sem sobreposição)
    /* apMaxClients  */ 4,
    /* udpPort       */ 5800,
    /* rateHz        */ 50,              // 50 Hz de telemetria
    /* fallbackSerial*/ true,
    /* coreID        */ 0,               // PRO_CPU: Wi-Fi + telemetria
    /* priority      */ 3,
    /* stackSize     */ 10240            // 10 KB — WiFi precisa de espaço
};

static constexpr uint32_t CONTROL_FREQ_HZ = 100; // Loop de controle a 100 Hz

// ─── Globais ─────────────────────────────────────────────────────────────────
static AirPlaneContainer* g_container = nullptr;

// ─── Task de controle (Core 1, 100 Hz) ───────────────────────────────────────
static void controlTask(void* /*pvParameters*/) {
    const TickType_t xPeriod    = pdMS_TO_TICKS(1000 / CONTROL_FREQ_HZ);
    TickType_t       xLastWake  = xTaskGetTickCount();

    ESP_LOGI(TAG, "ControlTask iniciada @ %u Hz no Core 1", CONTROL_FREQ_HZ);

    while (true) {
        const uint32_t t0 = micros();

        // ── 1. Escalonador de subsistemas ─────────────────────────────────
        CommandScheduler::getInstance().run();

        // ── 2. Telemetria de sistema ──────────────────────────────────────
        const uint32_t loopUs = micros() - t0;

        LOG_OUTPUT("System/LoopTimeUs",  (int64_t)loopUs);
        LOG_OUTPUT("System/UptimeMs",    (int64_t)millis());
        LOG_OUTPUT("System/FreeHeap",    (int64_t)esp_get_free_heap_size());
        LOG_OUTPUT("System/CoreID",      (int64_t)xPortGetCoreID());

        // ── 3. Telemetria da rede ─────────────────────────────────────────
        auto stats = TelemetryTask::getInstance().getStats();
        LOG_OUTPUT("Telemetry/PacketsSent",     (int64_t)stats.packetsSent);
        LOG_OUTPUT("Telemetry/PacketsDropped",  (int64_t)stats.packetsDropped);
        LOG_OUTPUT("Telemetry/LastPacketBytes", (int64_t)stats.lastPacketBytes);
        LOG_OUTPUT("Telemetry/PeakPacketBytes", (int64_t)stats.peakPacketBytes);
        LOG_OUTPUT("Telemetry/ClientsOnAP",     (int64_t)TelemetryTask::getInstance().clientCount());

        // ── 4. Exemplo: dados do AirPlaneContainer ────────────────────────
        // (descomente e adapte conforme sua API de subsistemas)
        // LOG_OUTPUT("Attitude/RollDeg",  g_container->getIMU().getRoll());
        // LOG_OUTPUT("Attitude/PitchDeg", g_container->getIMU().getPitch());
        // LOG_OUTPUT("Attitude/YawDeg",   g_container->getIMU().getYaw());
        // LOG_OUTPUT("Motor/Throttle",    g_container->getMotors().getThrottle());

        // ── 5. Timing preciso ─────────────────────────────────────────────
        vTaskDelayUntil(&xLastWake, xPeriod);
    }
}

// ─── Entry point (Arduino-as-component / ESP-IDF) ────────────────────────────
extern "C" void app_main() {
    // 1. Inicialização do runtime Arduino
    initArduino();
    Serial.begin(115200);
    vTaskDelay(pdMS_TO_TICKS(500));

    ESP_LOGI(TAG, "============================================");
    ESP_LOGI(TAG, "  AirPlane FCS + WLOG — Booting");
    ESP_LOGI(TAG, "============================================");

    // 2. NVS — necessário para o stack Wi-Fi
    esp_err_t nvs_ret = nvs_flash_init();
    if (nvs_ret == ESP_ERR_NVS_NO_FREE_PAGES ||
        nvs_ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        nvs_ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(nvs_ret);

    // 3. Subsistemas de voo
    g_container = new AirPlaneContainer();
    g_container->configure();
    CommandScheduler::getInstance().initAllSubsystems();

    ESP_LOGI(TAG, "%zu subsistema(s) registrado(s).",
             CommandScheduler::getInstance().getSubsystemCount());

    // 4. Telemetria WLOG no Core 0 (sobe o AP internamente)
    bool telemOk = TelemetryTask::getInstance().begin(TELEM_CFG);
    ESP_LOGI(TAG, "TelemetryTask: %s  |  AP IP: %s",
             telemOk ? "OK" : "FALHOU",
             TelemetryTask::getInstance().apIP().c_str());

    // 5. Task de controle no Core 1
    BaseType_t ctrlOk = xTaskCreatePinnedToCore(
        controlTask,
        "ControlTask",
        8192,
        nullptr,
        5,       // prioridade alta (> TelemetryTask)
        nullptr,
        1        // APP_CPU
    );
    ESP_LOGI(TAG, "ControlTask: %s", ctrlOk == pdPASS ? "OK" : "FALHOU");

    ESP_LOGI(TAG, "Sistema em execução. Conecte ao Wi-Fi '%s'.", TELEM_CFG.apSsid);

    // 6. Libera a task inicial (app_main não pode bloquear indefinidamente)
    vTaskDelete(nullptr);
}
