// =============================================================================
//  main.cpp — FreeRTOS Dual-Core Entry Point
//
//  CORE ALLOCATION:
//    Core 0 → commsTask  (WiFi AP, TCP server, TX telemetry, RX commands)
//    Core 1 → controlTask (CommandScheduler @ 100Hz — NEVER BLOCKS)
//
//  PRIORITY HIERARCHY (higher number = higher priority in FreeRTOS):
//    controlTask  → priority 5  (real-time control, must not miss deadlines)
//    commsTask    → priority 3  (network I/O, can tolerate jitter)
//
//  NOTES ON FREERTOS + ESP32-S3:
//    - vTaskDelayUntil() gives precise 100Hz timing without drift.
//    - The comms task uses non-blocking recv (settimeout) so it never
//      stalls the scheduler — even a broken socket won't freeze the plane.
//    - app_main itself is deleted after spawning tasks to reclaim its stack.
// =============================================================================

#include <Arduino.h>
#include <WiFi.h>
#include "nvs_flash.h"
#include "CommandScheduler.hpp"
#include "TelemetryManager.hpp"
#include "Protocol.hpp"
#include "AirPlaneContainer.hpp"

// =============================================================================
//  Configuration — edit these to match your setup
// =============================================================================
static constexpr char     WIFI_SSID[]       = "AirPlane_Network";
static constexpr char     WIFI_PASSWORD[]   = "airplane123";
static constexpr uint16_t TCP_PORT          = 8080;
static constexpr uint32_t CONTROL_FREQ_HZ   = 100;  // Control loop: 100Hz (10ms)
static constexpr uint32_t TELEMETRY_FREQ_HZ = 50;   // Telemetry TX: 50Hz (20ms)

// =============================================================================
//  Globals
// =============================================================================
static AirPlaneContainer* g_container = nullptr;

// =============================================================================
//  TASK: Control Loop — Core 1, Priority 5
//
//  This task OWNS the CommandScheduler. It runs exactly every 10ms using
//  vTaskDelayUntil, which compensates for execution time automatically.
//  Keep periodic() methods non-blocking — no delays, no waits.
// =============================================================================
static void controlTask(void* /*pvParameters*/) {
    const TickType_t xPeriod       = pdMS_TO_TICKS(1000 / CONTROL_FREQ_HZ);
    TickType_t       xLastWakeTime = xTaskGetTickCount();

    Serial.println("[ControlTask] Starting at 100Hz on Core 1.");

    while (true) {
        const uint32_t t_start_us = micros();

        // ---- Run the entire Command-Based loop ----
        CommandScheduler::getInstance().run();

        // ---- Log loop execution time for diagnostics ----
        const uint32_t loop_us = micros() - t_start_us;
        TelemetryManager::getInstance().setField(Protocol::FIELD_LOOP_TIME_US,
                                                 static_cast<float>(loop_us));

        // ---- Precise timing: sleep until next period ----
        // vTaskDelayUntil adjusts for execution time — no drift.
        vTaskDelayUntil(&xLastWakeTime, xPeriod);
    }
}

// =============================================================================
//  TASK: Communications — Core 0, Priority 3
//
//  Manages the WiFi AP and TCP server. Handles client connect/disconnect
//  gracefully. Never holds any lock for more than a few microseconds.
// =============================================================================
static void commsTask(void* /*pvParameters*/) {
    // ---- Start WiFi Access Point ----
    WiFi.mode(WIFI_AP);
    WiFi.softAP(WIFI_SSID, WIFI_PASSWORD);

    Serial.printf("[CommsTask] AP ready. SSID: '%s'  IP: %s\n",
                  WIFI_SSID, WiFi.softAPIP().toString().c_str());

    WiFiServer server(TCP_PORT);
    server.begin();

    static uint8_t tx_buf[256];
    static uint8_t rx_buf[256];

    const TickType_t xTelemetryPeriod = pdMS_TO_TICKS(1000 / TELEMETRY_FREQ_HZ);
    TickType_t       xLastTelemetry   = xTaskGetTickCount();

    while (true) {
        WiFiClient client = server.available();

        if (!client) {
            // No client yet — poll again soon
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }

        Serial.printf("[CommsTask] Ground station connected from %s\n",
                      client.remoteIP().toString().c_str());

        client.setNoDelay(true); // Disable Nagle — we want low latency
        client.setTimeout(5);   // 5ms socket timeout (non-blocking reads)

        while (client.connected()) {
            // ---- Receive incoming commands from dashboard ----
            const int available = client.available();
            if (available > 0) {
                const int to_read = (available > (int)sizeof(rx_buf))
                                    ? (int)sizeof(rx_buf)
                                    : available;
                const size_t read = client.read(rx_buf, to_read);
                TelemetryManager::getInstance().feedBytes(rx_buf, read);
            }

            // ---- Send telemetry at configured rate ----
            if ((xTaskGetTickCount() - xLastTelemetry) >= xTelemetryPeriod) {
                xLastTelemetry = xTaskGetTickCount();

                const size_t pkt_len = TelemetryManager::getInstance()
                                       .buildPacket(tx_buf, sizeof(tx_buf));
                if (pkt_len > 0) {
                    client.write(tx_buf, pkt_len);
                }
            }

            // Yield to scheduler; 2ms → effectively 500Hz polling
            vTaskDelay(pdMS_TO_TICKS(2));
        }

        Serial.println("[CommsTask] Ground station disconnected.");
        client.stop();
    }
}

// =============================================================================
//  Entry Point
// =============================================================================
extern "C" void app_main() {
    initArduino();
    Serial.begin(115200);
    vTaskDelay(pdMS_TO_TICKS(2000)); // Wait for serial monitor

    Serial.println("\n=======================================");
    Serial.println("  AirPlane FCS — Booting");
    Serial.println("=======================================");

    // ---- NVS (required for WiFi) ----
    esp_err_t nvs_ret = nvs_flash_init();
    if (nvs_ret == ESP_ERR_NVS_NO_FREE_PAGES ||
        nvs_ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        nvs_ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(nvs_ret);

    // ---- Instantiate robot container (registers all subsystems) ----
    // Subsystem constructors auto-register with CommandScheduler here.
    g_container = new AirPlaneContainer();
    g_container->configure();

    // ---- Initialize all hardware (onInit() on each subsystem) ----
    CommandScheduler::getInstance().initAllSubsystems();

    Serial.printf("[Main] %zu subsystem(s) registered.\n",
                  CommandScheduler::getInstance().getSubsystemCount());

    // ---- Create FreeRTOS tasks ----
    // Core 0: Comms (lower priority — can tolerate jitter)
    xTaskCreatePinnedToCore(
        commsTask, "CommsTask",
        /*stackDepth=*/10240,
        /*pvParams=*/nullptr,
        /*priority=*/3,
        /*handle=*/nullptr,
        /*core=*/0
    );

    // Core 1: Control loop (high priority — must be deterministic)
    xTaskCreatePinnedToCore(
        controlTask, "ControlTask",
        /*stackDepth=*/8192,
        /*pvParams=*/nullptr,
        /*priority=*/5,
        /*handle=*/nullptr,
        /*core=*/1
    );

    Serial.println("[Main] Tasks created. System running.");
    Serial.println("[Main] Connect dashboard to WiFi: " + String(WIFI_SSID));

    // ---- Delete app_main task to reclaim its stack ----
    vTaskDelete(nullptr);
}