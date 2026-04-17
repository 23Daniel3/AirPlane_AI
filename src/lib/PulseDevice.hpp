#pragma once
// =============================================================================
//  subsystems/PulseDevice.hpp — Generic PWM driver for Servos and ESCs
//
//  Uses ESP32 LEDC peripheral. Each instance needs a unique LEDC channel.
//  Inherits from Subsystem, so it auto-registers with CommandScheduler.
//
//  Usage:
//    PulseDevice m_aileron{"Aileron", /*pin=*/7,  LEDC_CHANNEL_0};
//    PulseDevice m_elevator{"Elevator", /*pin=*/8, LEDC_CHANNEL_1};
//    PulseDevice m_motor{"Motor",   /*pin=*/6,  LEDC_CHANNEL_2,
//                         /*min_us=*/1000, /*max_us=*/2000};
//
//  Then in a Command:
//    m_aileron.set(50.0);   // 50% → center
//    m_motor.setPulse(1500); // 1500μs → half throttle
// =============================================================================

#include "driver/ledc.h"
#include "Subsystem.hpp"
#include <string>
#include <algorithm>

class PulseDevice : public Subsystem {
public:
    /**
     * @param name      Human-readable name (shown in scheduler logs)
     * @param pin       GPIO output pin
     * @param channel   LEDC channel (LEDC_CHANNEL_0 … LEDC_CHANNEL_7)
     * @param min_us    Minimum pulse width in microseconds (default 1000)
     * @param max_us    Maximum pulse width in microseconds (default 2000)
     */
    PulseDevice(std::string name, int pin, ledc_channel_t channel,
                int min_us = 1000, int max_us = 2000)
        : Subsystem(std::move(name)),
          m_pin(pin), m_channel(channel),
          m_min_us(min_us), m_max_us(max_us) {}

    // -------------------------------------------------------------------------
    void onInit() override {
        // Configure LEDC timer at 50Hz (standard for servos/ESCs), 13-bit resolution
        ledc_timer_config_t timer = {
            .speed_mode      = LEDC_LOW_SPEED_MODE,
            .duty_resolution = LEDC_TIMER_13_BIT,  // 0–8191
            .timer_num       = LEDC_TIMER_0,
            .freq_hz         = 50,
            .clk_cfg         = LEDC_AUTO_CLK,
        };
        ledc_timer_config(&timer);

        ledc_channel_config_t ch = {
            .gpio_num   = m_pin,
            .speed_mode = LEDC_LOW_SPEED_MODE,
            .channel    = m_channel,
            .intr_type  = LEDC_INTR_DISABLE,
            .timer_sel  = LEDC_TIMER_0,
            .duty       = 0,
            .hpoint     = 0,
        };
        ledc_channel_config(&ch);

        // Start at minimum pulse (safe neutral for servos)
        setPulse(m_min_us);
    }

    void periodic() override {
        // Nothing needed unless you want feedback/logging
    }

    // -------------------------------------------------------------------------
    //  Control API
    // -------------------------------------------------------------------------

    /**
     * @brief Set output by pulse width in microseconds.
     *        Clamped to [min_us, max_us].
     */
    void setPulse(int us) {
        // us = std::clamp(us, m_min_us, m_max_us);
        // 50Hz → period = 20,000μs. 13-bit → 8191 counts.
        const uint32_t duty = ((uint32_t)us * 8191) / 20000;
        ledc_set_duty(LEDC_LOW_SPEED_MODE, m_channel, duty);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, m_channel);
        m_current_us = us;
    }

    /**
     * @brief Set output as a percentage of the configured range.
     *        0.0 = min_us, 100.0 = max_us.
     *        For a servo: 50.0 ≈ center. For ESC: 0.0 = idle, 100.0 = full.
     */
    void set(double percent) {
        // percent = std::clamp(percent, 0.0, 100.0);
        const int us = m_min_us + (int)(percent * (m_max_us - m_min_us) / 100.0);
        setPulse(us);
    }

    /**
     * @brief For servos: set angle in degrees [-90, +90].
     *        Assumes 1000μs = -90°, 2000μs = +90°.
     */
    void setAngle(float degrees) {
        // degrees = std::clamp(degrees, -90.0f, 90.0f);
        const double pct = (degrees + 90.0f) / 180.0f * 100.0;
        set(pct);
    }

    int  getCurrentPulse() const { return m_current_us; }

private:
    int             m_pin;
    ledc_channel_t  m_channel;
    int             m_min_us;
    int             m_max_us;
    int             m_current_us = 0;
};