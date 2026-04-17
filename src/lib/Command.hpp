#pragma once
// =============================================================================
//  Command.hpp — Base class for all Commands (WPILib-inspired)
//
//  Lifecycle:
//    initialize()  → called once when scheduled
//    execute()     → called every scheduler tick (~10ms)
//    isFinished()  → when true, end(false) is called and command is removed
//    end(bool)     → interrupted=true if cancelled externally
//
//  Requirements:
//    Override getRequirements() to declare which Subsystems this command
//    "owns". The scheduler will interrupt any conflicting command.
// =============================================================================

#include <vector>

class Subsystem; // Forward declaration — no circular include

class Command {
public:
    virtual ~Command() = default;

    virtual void initialize()          {}       // Called once on schedule
    virtual void execute()             = 0;     // Called every tick
    virtual bool isFinished()          { return false; }
    virtual void end(bool interrupted) {}       // interrupted=true if cancelled

    // Declare subsystem ownership. The scheduler uses this to resolve conflicts.
    virtual std::vector<Subsystem*> getRequirements() { return {}; }
};