#pragma once

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_BNO08x.h>
#include "Subsystem.hpp"
#include "TelemetryManager.hpp"
#include "Protocol.hpp"

class IMUSubsystem : public Subsystem {
public:
    // Pinos Sugeridos para S3: SDA=4, SCL=5, INT=6, RST=7
    explicit IMUSubsystem(int sda=4, int scl=5, int intr=6, int rst=7)
        : Subsystem("IMU"), m_sda(sda), m_scl(scl), m_intr(intr), m_rst(rst) {}

    void onInit() override {
        Serial.println("[IMU] Iniciando BNO085 (Modo Blindado)...");

        // 1. Configuração Física de Pinos
        pinMode(m_rst, OUTPUT);
        pinMode(m_intr, INPUT_PULLUP); // O INT do BNO085 é Active Low

        // 2. Hardware Reset Robusto
        digitalWrite(m_rst, HIGH);
        delay(100);
        digitalWrite(m_rst, LOW);  // Reset ativo
        delay(100);
        digitalWrite(m_rst, HIGH); // Libera o chip
        
        // CRÍTICO: O BNO085 precisa de tempo para processar o boot interno
        Serial.println("[IMU] Aguardando Boot do Sensor (600ms)...");
        delay(600); 

        // 3. Inicializa I2C em velocidade segura (100kHz) para o handshake
        Wire.begin(m_sda, m_scl);
        Wire.setClock(100000); 

        // 4. Tentativa de Conexão com Retry
        bool success = false;
        for(int i = 0; i < 3; i++) {
            // Nota: O 3º param da Adafruit é sensor_id, não o pino INT!
            if (m_bno.begin_I2C(0x4A, &Wire)) {
                success = true;
                break;
            }
            Serial.printf("[IMU] Tentativa %d falhou, tentando 0x4B...\n", i+1);
            if (m_bno.begin_I2C(0x4B, &Wire)) {
                success = true;
                break;
            }
            delay(200);
        }

        if (!success) {
            Serial.println("[IMU] ERRO: Sensor nao detectado. Verifique PS0/PS1 no GND!");
            m_ready = false;
            return;
        }

        // 5. Ativa os Relatórios (O Stabilized às vezes falha em clones, usamos o RV como fallback)
        if (!m_bno.enableReport(SH2_ARVR_STABILIZED_RV, 20000)) { // 50Hz
            Serial.println("[IMU] Aviso: Stabilized RV nao suportado, usando Rotation Vector comum.");
            m_bno.enableReport(SH2_ROTATION_VECTOR, 20000);
        }
        
        // Agora podemos subir a velocidade para 400kHz se desejar
        Wire.setClock(400000);
        m_ready = true;
        Serial.println("[IMU] BNO085 pronto e transmitindo!");
    }

    void periodic() override {
        auto& tm = TelemetryManager::getInstance();
        if (!m_ready) {
            tm.setField(Protocol::FIELD_ROLL, -999.0f);
            return;
        }

        if (digitalRead(m_intr) == LOW) {
            sh2_SensorValue_t event;
            if (m_bno.getSensorEvent(&event)) {
                if (event.sensorId == SH2_ARVR_STABILIZED_RV || event.sensorId == SH2_ROTATION_VECTOR) {
                    float raw_roll, raw_pitch, raw_yaw;
                    quaternionToEuler(event.un.rotationVector.real, 
                                     event.un.rotationVector.i, 
                                     event.un.rotationVector.j, 
                                     event.un.rotationVector.k, 
                                     raw_roll, raw_pitch, raw_yaw);

                    // --- AJUSTE DE EIXOS ---
                    // Se Roll e Yaw estão invertidos na sua montagem:
                    m_roll  = raw_yaw;   // O que o sensor acha que é Yaw, no avião é Roll
                    m_pitch = raw_pitch; // Pitch costuma estar correto
                    m_yaw   = raw_roll;  // O que o sensor acha que é Roll, no avião é Yaw
                }
            }
        }

        // Envia para o Dashboard já corrigido
        tm.setField(Protocol::FIELD_ROLL,  m_roll);
        tm.setField(Protocol::FIELD_PITCH, m_pitch);
        tm.setField(Protocol::FIELD_YAW,   m_yaw);
    }

private:
    Adafruit_BNO08x m_bno;
    int m_sda, m_scl, m_intr, m_rst;
    bool m_ready = false;
    float m_roll=0, m_pitch=0, m_yaw=0;

    static void quaternionToEuler(float qr, float qi, float qj, float qk, float& r, float& p, float& y) {
        float sqr = qr*qr, sqi = qi*qi, sqj = qj*qj, sqk = qk*qk;
        
        // Roll (Eixo X)
        r = atan2f(2.0f*(qi*qj + qk*qr), sqi - sqj - sqk + sqr) * RAD_TO_DEG;
        
        // Pitch (Eixo Y)
        p = asinf(constrain(-2.0f*(qi*qk - qj*qr) / (sqi + sqj + sqk + sqr), -1.0f, 1.0f)) * RAD_TO_DEG;
        
        // Yaw (Eixo Z)
        y = atan2f(2.0f*(qj*qk + qi*qr), -sqi - sqj + sqk + sqr) * RAD_TO_DEG;
    }
};