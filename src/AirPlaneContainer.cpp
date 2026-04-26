// =============================================================================
//  AirPlaneContainer.cpp
// =============================================================================

#include "AirPlaneContainer.hpp"
#include "CommandScheduler.hpp"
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
}

void AirPlaneContainer::configureCommandBindings() {

}