#ifndef PULSE_DEVICE_HPP
#define PULSE_DEVICE_HPP

#include "driver/ledc.h"
#include "SubsystemBase.hpp"
#include <string>

class PulseDevice : public SubsystemBase {
private:
    int gpio_pin;
    ledc_channel_t channel;
    int min_pulse_us;
    int max_pulse_us;

    // Função auxiliar interna para mapeamento (já que não temos o map do Arduino)
    long map_value(long x, long in_min, long in_max, long out_min, long out_max) {
        return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
    }

public:
    /**
     * @param name Nome do dispositivo
     * @param pin Pino GPIO
     * @param ch Canal LEDC (LEDC_CHANNEL_0, etc)
     * @param min_us Pulso mínimo em microsegundos (ex: 1000 para servos)
     * @param max_us Pulso máximo em microsegundos (ex: 2000 para servos)
     */
    PulseDevice(std::string name, int pin, ledc_channel_t ch, int min_us = 1000, int max_us = 2000) 
        : SubsystemBase(name), gpio_pin(pin), channel(ch), min_pulse_us(min_us), max_pulse_us(max_us) {}

    void init() override {
        // 1. Configurar o Timer do PWM
        ledc_timer_config_t timer_conf = {
            .speed_mode = LEDC_LOW_SPEED_MODE,
            .duty_resolution = LEDC_TIMER_13_BIT, // 0 a 8191
            .timer_num = LEDC_TIMER_0,
            .freq_hz = 50,                        // 50Hz é o padrão para Servos e ESCs
            .clk_cfg = LEDC_AUTO_CLK
        };
        ledc_timer_config(&timer_conf);

        // 2. Configurar o Canal
        ledc_channel_config_t ledc_conf = {
            .gpio_num = gpio_pin,
            .speed_mode = LEDC_LOW_SPEED_MODE,
            .channel = channel,
            .intr_type = LEDC_INTR_DISABLE,
            .timer_sel = LEDC_TIMER_0,
            .duty = 0,
            .hpoint = 0
        };
        ledc_channel_config(&ledc_conf);
    }

    void periodic() override {
        // Implementar se precisar de lógica constante
    }

    // Controle direto por microsegundos
    void setPulse(int us) {
        // Garante que o pulso não saia dos limites de segurança
        if (us < min_pulse_us) us = min_pulse_us;
        if (us > max_pulse_us) us = max_pulse_us;

        // Cálculo do Duty: (Pulso_us / Período_total_us) * Resolução
        // Para 50Hz, o período total é 20.000us
        uint32_t duty = (us * 8191) / 20000; 
        ledc_set_duty(LEDC_LOW_SPEED_MODE, channel, duty);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, channel);
    }

    /**
     * @brief Controla o dispositivo de 0 a 100%
     * Mapeia automaticamente para o range de microsegundos definido no construtor
     */
    void set(double percent) {
        if (percent < 0) percent = 0;
        if (percent > 100) percent = 100;
        
        int pulse = map_value(percent, 0, 100, min_pulse_us, max_pulse_us);
        setPulse(pulse);
    }
};

#endif