// =============================================================================
//  CommandScheduler.cpp
//
//  IMPORTANT: Subsystem::Subsystem() is implemented HERE (not in a
//  separate Subsystem.cpp) to break the circular header dependency cleanly.
//  Subsystem.hpp only forward-declares CommandScheduler; this .cpp file
//  is the single translation unit that knows about both.
// =============================================================================

#include "CommandScheduler.hpp"
#include <algorithm>
#include <Arduino.h> // For Serial (debug only)

// =============================================================================
//  Subsystem constructor — auto-registers with the scheduler
//  (Defined here to avoid Subsystem.hpp needing to include CommandScheduler.hpp)
// =============================================================================
Subsystem::Subsystem(std::string name) : m_name(std::move(name)) {
    CommandScheduler::getInstance().registerSubsystem(this);
}

// =============================================================================
//  CommandScheduler
// =============================================================================

CommandScheduler& CommandScheduler::getInstance() {
    static CommandScheduler instance;
    return instance;
}

CommandScheduler::CommandScheduler() {
    m_mutex = xSemaphoreCreateMutex();
    configASSERT(m_mutex != nullptr);
}

// ---- Subsystem Registry ----

void CommandScheduler::registerSubsystem(Subsystem* sub) {
    if (!sub) return;
    m_subsystems.push_back(sub);
}

void CommandScheduler::initAllSubsystems() {
    Serial.printf("[Scheduler] Initializing %zu subsystem(s)...\n", m_subsystems.size());
    for (auto* sub : m_subsystems) {
        Serial.printf("[Scheduler]   → %s\n", sub->getName().c_str());
        sub->onInit();
    }
    Serial.println("[Scheduler] All subsystems initialized.");
}

// ---- Command Scheduling ----

void CommandScheduler::schedule(Command* cmd) {
    if (!cmd) return;
    // Queue for processing at the top of the next run() tick.
    // This is safe to call from any task (comms task, ISR-deferred, etc.)
    if (xSemaphoreTake(m_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
        m_pendingSchedule.push_back(cmd);
        xSemaphoreGive(m_mutex);
    }
}

void CommandScheduler::cancel(Command* cmd) {
    if (!cmd) return;
    // cancel() is called from run() context — no mutex needed for activeCommands
    auto it = std::find(m_activeCommands.begin(), m_activeCommands.end(), cmd);
    if (it != m_activeCommands.end()) {
        (*it)->end(true /*interrupted*/);
        m_activeCommands.erase(it);
    }
}

// ---- Conflict Resolution ----

void CommandScheduler::interruptConflicting(Command* newCmd) {
    auto newReqs = newCmd->getRequirements();
    if (newReqs.empty()) return;

    for (auto it = m_activeCommands.begin(); it != m_activeCommands.end(); ) {
        auto activeReqs = (*it)->getRequirements();
        bool conflict   = false;

        for (auto* req : newReqs) {
            if (std::find(activeReqs.begin(), activeReqs.end(), req) != activeReqs.end()) {
                conflict = true;
                break;
            }
        }

        if (conflict) {
            (*it)->end(true /*interrupted*/);
            it = m_activeCommands.erase(it);
        } else {
            ++it;
        }
    }
}

bool CommandScheduler::isSubsystemFree(Subsystem* sub) const {
    for (auto* cmd : m_activeCommands) {
        auto reqs = cmd->getRequirements();
        if (std::find(reqs.begin(), reqs.end(), sub) != reqs.end()) {
            return false;
        }
    }
    return true;
}

// ---- Default Commands ----

void CommandScheduler::runDefaultCommands() {
    for (auto* sub : m_subsystems) {
        Command* def = sub->getDefaultCommand();
        if (!def) continue;

        // Only start the default command if the subsystem is currently free
        if (!isSubsystemFree(sub)) continue;

        // Avoid re-adding a default command that's already active
        bool alreadyRunning = std::find(
            m_activeCommands.begin(), m_activeCommands.end(), def
        ) != m_activeCommands.end();

        if (!alreadyRunning) {
            def->initialize();
            m_activeCommands.push_back(def);
        }
    }
}

// ---- Main Loop ----

void CommandScheduler::run() {
    // ----------------------------------------------------------------
    // 0. Flush pending scheduled commands (thread-safe handoff)
    // ----------------------------------------------------------------
    if (xSemaphoreTake(m_mutex, 0) == pdTRUE) { // Non-blocking: skip if locked
        for (auto* cmd : m_pendingSchedule) {
            interruptConflicting(cmd);
            cmd->initialize();
            m_activeCommands.push_back(cmd);
        }
        m_pendingSchedule.clear();
        xSemaphoreGive(m_mutex);
    }

    // ----------------------------------------------------------------
    // 1. Run periodic() on every registered subsystem
    // ----------------------------------------------------------------
    for (auto* sub : m_subsystems) {
        sub->periodic();
    }

    // ----------------------------------------------------------------
    // 2. Execute active commands; remove finished ones
    // ----------------------------------------------------------------
    for (auto it = m_activeCommands.begin(); it != m_activeCommands.end(); ) {
        (*it)->execute();

        if ((*it)->isFinished()) {
            (*it)->end(false /*not interrupted*/);
            it = m_activeCommands.erase(it);
        } else {
            ++it;
        }
    }

    // ----------------------------------------------------------------
    // 3. Kick off default commands for any newly-free subsystem
    // ----------------------------------------------------------------
    runDefaultCommands();
}