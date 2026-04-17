#pragma once
// =============================================================================
//  CommandScheduler.hpp — The brain of the Command-Based architecture
//
//  Responsibilities:
//    1. Maintains a registry of all Subsystems (auto-populated via constructor)
//    2. Runs subsystem periodic() methods every tick
//    3. Manages active Commands, resolves conflicts via requirements
//    4. Restores Default Commands when a subsystem becomes "free"
//    5. Thread-safe: schedule()/cancel() can be called from any task
//
//  Usage:
//    CommandScheduler::getInstance().run();          // In your control loop task
//    CommandScheduler::getInstance().schedule(cmd);  // From anywhere
//    CommandScheduler::getInstance().cancel(cmd);    // From anywhere
// =============================================================================

#include <vector>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include "Subsystem.hpp"
#include "Command.hpp"

class CommandScheduler {
public:
    // Singleton — one scheduler for the entire system
    static CommandScheduler& getInstance();

    // -------------------------------------------------------------------------
    // Subsystem registry (called automatically by Subsystem constructor)
    // -------------------------------------------------------------------------
    void registerSubsystem(Subsystem* sub);

    // Calls onInit() on every registered subsystem. Call this from app_main
    // AFTER all subsystems are instantiated (i.e., after Container::init()).
    void initAllSubsystems();

    // -------------------------------------------------------------------------
    // Command management (thread-safe)
    // -------------------------------------------------------------------------

    // Schedule a command. Interrupts any conflicting command (same requirements).
    // Safe to call from any FreeRTOS task.
    void schedule(Command* cmd);

    // Cancel a running command immediately (calls end(true)).
    void cancel(Command* cmd);

    // -------------------------------------------------------------------------
    // Main loop — call this at your control frequency (e.g., 100Hz)
    // -------------------------------------------------------------------------
    void run();

    // -------------------------------------------------------------------------
    // Diagnostics
    // -------------------------------------------------------------------------
    size_t getSubsystemCount()    const { return m_subsystems.size(); }
    size_t getActiveCommandCount() const { return m_activeCommands.size(); }

private:
    CommandScheduler();
    ~CommandScheduler() = default;
    CommandScheduler(const CommandScheduler&) = delete;
    CommandScheduler& operator=(const CommandScheduler&) = delete;

    // ---- Internal helpers ----
    void interruptConflicting(Command* cmd);
    void runDefaultCommands();
    bool isSubsystemFree(Subsystem* sub) const;

    // ---- Data ----
    std::vector<Subsystem*> m_subsystems;
    std::vector<Command*>   m_activeCommands;
    std::vector<Command*>   m_pendingSchedule; // Queued for next tick

    SemaphoreHandle_t m_mutex; // Protects m_pendingSchedule
};