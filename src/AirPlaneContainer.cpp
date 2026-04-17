// =============================================================================
//  AirPlaneContainer.cpp
// =============================================================================

#include "AirPlaneContainer.hpp"
#include "CommandScheduler.hpp"
#include "TelemetryManager.hpp"
#include "Protocol.hpp"
#include <Arduino.h>

// Uncomment command includes as you create them:
// #include "../commands/ArmCommand.hpp"
// #include "../commands/HoldPositionCommand.hpp"

void AirPlaneContainer::configure() {
    Serial.println("[Container] Configuring...");
    configureDefaultCommands();
    configureCommandBindings();
    Serial.println("[Container] Configuration complete.");
}

void AirPlaneContainer::configureDefaultCommands() {
    // Assign a default command to a subsystem so it runs whenever
    // no other command is using that subsystem.
    //
    // Example:
    //   m_aileron.setDefaultCommand(new HoldPositionCommand(&m_aileron));
    //   m_elevator.setDefaultCommand(new HoldPositionCommand(&m_elevator));
}

void AirPlaneContainer::configureCommandBindings() {
    // ---- Register Ground Station command callbacks ----
    // These fire when the dashboard sends a command packet.
    //
    // NOTE: Callbacks run on the COMMS TASK (Core 0).
    // Use CommandScheduler::schedule() to safely hand off to the control task.

    TelemetryManager::getInstance().onCommand(Protocol::CMD_ARM, [](float value) {
        if (value >= 1.0f) {
            Serial.println("[CMD] ARM received");
            // CommandScheduler::getInstance().schedule(new ArmCommand());
        }
    });

    TelemetryManager::getInstance().onCommand(Protocol::CMD_DISARM, [](float) {
        Serial.println("[CMD] DISARM received");
        // CommandScheduler::getInstance().schedule(new DisarmCommand());
    });

    TelemetryManager::getInstance().onCommand(Protocol::CMD_SET_THROTTLE, [](float pct) {
        Serial.printf("[CMD] Throttle: %.1f%%\n", pct);
        // CommandScheduler::getInstance().schedule(new SetThrottleCommand(pct));
    });

    TelemetryManager::getInstance().onCommand(Protocol::CMD_SET_AILERON, [](float pct) {
        // Direct set, no command needed for simple surface control:
        // g_container->getAileron().set(pct);
        (void)pct;
    });

    // ---- Calibration command ----
    TelemetryManager::getInstance().onCommand(Protocol::CMD_CALIBRATE_IMU, [](float) {
        Serial.println("[CMD] IMU calibration requested");
        // CommandScheduler::getInstance().schedule(new CalibrateIMUCommand(&m_imu));
    });
}