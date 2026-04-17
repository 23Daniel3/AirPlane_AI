#pragma once
// =============================================================================
//  Subsystem.hpp — Base class for all hardware-managing Subsystems
//
//  HOW TO CREATE A SUBSYSTEM:
//
//    class IMUSubsystem : public Subsystem {
//    public:
//        IMUSubsystem() : Subsystem("IMU") {}     // Name passed to base
//
//        void onInit() override {
//            // Initialize your hardware here (I2C, SPI, GPIO, etc.)
//        }
//
//        void periodic() override {
//            // Called every scheduler tick (100Hz).
//            // Read sensors, update telemetry fields here.
//            TelemetryManager::getInstance().setField(Protocol::FIELD_ROLL, m_roll);
//        }
//
//    private:
//        float m_roll = 0.0f;
//    };
//
//  NOTE: The Subsystem constructor AUTOMATICALLY registers itself with the
//  CommandScheduler — you do NOT need to call registerSubsystem() manually.
//  Just instantiate it (e.g., as a member of AirPlaneContainer) and it's done.
// =============================================================================

#include <string>

class Command; // Forward declaration

class Subsystem {
    friend class CommandScheduler;

protected:
    std::string m_name;
    Command*    m_defaultCommand = nullptr;

public:
    // Registers this subsystem with the CommandScheduler automatically.
    explicit Subsystem(std::string name);

    virtual ~Subsystem() = default;

    // -------------------------------------------------------------------------
    // Override these in your subsystem implementation
    // -------------------------------------------------------------------------

    // Called once at startup by CommandScheduler::initAllSubsystems()
    virtual void onInit() {}

    // Called every scheduler tick. Read sensors, drive actuators, log telemetry.
    virtual void periodic() {}

    // -------------------------------------------------------------------------
    // Default Command management
    // -------------------------------------------------------------------------

    // The default command runs when no other command requires this subsystem.
    // Example: a "HoldPositionCommand" keeps the servo centered when idle.
    void     setDefaultCommand(Command* cmd) { m_defaultCommand = cmd; }
    Command* getDefaultCommand()       const { return m_defaultCommand; }

    const std::string& getName() const { return m_name; }
};