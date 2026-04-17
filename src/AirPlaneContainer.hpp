#pragma once
// =============================================================================
//  AirPlaneContainer.hpp — The "Robot Container" (WPILib pattern)
//
//  This is where your entire aircraft's hardware and logic come together.
//  Responsibilities:
//    1. Instantiate all Subsystems (as member variables)
//    2. Register command callbacks from the ground station
//    3. Configure default commands
//    4. Expose subsystem references for cross-subsystem commands
//
//  HOW TO ADD A SUBSYSTEM:
//    1. Create your class in src/subsystems/ inheriting from Subsystem
//    2. Add a private member below (e.g., IMUSubsystem m_imu{"IMU"};)
//    3. Add an accessor (e.g., IMUSubsystem& getIMU() { return m_imu; })
//    4. The Subsystem constructor auto-registers it with CommandScheduler!
//    5. Implement onInit() and periodic() in your class
//
//  EXAMPLE SUBSYSTEM LAYOUT (uncomment as you implement):
//
//    #include "subsystems/IMUSubsystem.hpp"
//    #include "subsystems/MotorSubsystem.hpp"
//    #include "subsystems/ServoSubsystem.hpp"
//
//    private:
//      IMUSubsystem   m_imu{4, 5};              // SDA=4, SCL=5
//      MotorSubsystem m_motor{6, LEDC_CHANNEL_0};
//      ServoSubsystem m_aileron{"Aileron", 7, LEDC_CHANNEL_1};
//      ServoSubsystem m_elevator{"Elevator", 8, LEDC_CHANNEL_2};
//      ServoSubsystem m_rudder{"Rudder",    9, LEDC_CHANNEL_3};
// =============================================================================

// Uncomment as you implement subsystems:
#include "subsystems/IMUSubsystem.hpp"
// #include "subsystems/MotorSubsystem.hpp"
// #include "subsystems/ServoSubsystem.hpp"

class AirPlaneContainer {
public:
    AirPlaneContainer()  = default;
    ~AirPlaneContainer() = default;

    // Call once from app_main after FreeRTOS tasks are NOT yet running.
    // This configures commands and bindings; initAllSubsystems() is called
    // separately by the control task after hardware is ready.
    void configure();

    // ---- Subsystem accessors (add as you implement) ----
    IMUSubsystem&   getIMU()     { return m_imu; }
    // MotorSubsystem& getMotor()   { return m_motor; }
    // ServoSubsystem& getAileron() { return m_aileron; }

private:
    // ---- Subsystem instances ----
    // (Auto-register with CommandScheduler via their constructors)
    //
    IMUSubsystem   m_imu{4, 5, 6, 7};
    // MotorSubsystem m_motor{6, LEDC_CHANNEL_0};
    // ServoSubsystem m_aileron{"Aileron", 7, LEDC_CHANNEL_1};

    // ---- Setup helpers ----
    void configureDefaultCommands();
    void configureCommandBindings();
};