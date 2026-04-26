#pragma once

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_BNO08x.h>
#include "Subsystem.hpp"
#include "Logger.hpp" // <-- Novo sistema

class IMUSubsystem : public Subsystem {
public:
    explicit IMUSubsystem(int sda=4, int scl=5, int intr=6, int rst=7)
        : Subsystem("IMU"), m_sda(sda), m_scl(scl), m_intr(intr), m_rst(rst) {}

    void onInit() override {
        Serial.println("[IMU] Iniciando BNO085...");

        pinMode(m_rst, OUTPUT);
        pinMode(m_intr, INPUT_PULLUP);

        digitalWrite(m_rst, HIGH);
        delay(100);
        digitalWrite(m_rst, LOW);
        delay(100);
        digitalWrite(m_rst, HIGH);
        
        delay(600); 

        Wire.begin(m_sda, m_scl);
        Wire.setClock(100000); 

        bool success = false;
        for(int i = 0; i < 3; i++) {
            if (m_bno.begin_I2C(0x4A, &Wire)) { success = true; break; }
            if (m_bno.begin_I2C(0x4B, &Wire)) { success = true; break; }
            delay(200);
        }

        if (!success) {
            LOG_OUTPUT("IMU/Status", "ERROR_NOT_FOUND");
            m_ready = false;
            return;
        }

        if (!m_bno.enableReport(SH2_ARVR_STABILIZED_RV, 20000)) {
            m_bno.enableReport(SH2_ROTATION_VECTOR, 20000);
        }
        
        Wire.setClock(20000);
        m_ready = true;
        LOG_OUTPUT("IMU/Status", "READY");
    }

    void periodic() override {
        // Logamos o status de prontidão para ver no gráfico
        LOG_OUTPUT("IMU/IsReady", m_ready);

        if (!m_ready) return;

        if (digitalRead(m_intr) == LOW) {
            sh2_SensorValue_t event;
            if (m_bno.getSensorEvent(&event)) {
                if (event.sensorId == SH2_ARVR_STABILIZED_RV || event.sensorId == SH2_ROTATION_VECTOR) {
                    float r, p, y;
                    quaternionToEuler(event.un.rotationVector.real, 
                                     event.un.rotationVector.i, 
                                     event.un.rotationVector.j, 
                                     event.un.rotationVector.k, 
                                     r, p, y);

                    // Ajuste de eixos para o seu avião (em GRAUS)
                    m_roll  = y;   
                    m_pitch = p; 
                    m_yaw   = r;  

                    // Logs individuais numéricos (opcional, pode manter para ver em gráficos de linha)
                    LOG_OUTPUT("IMU/Roll",  m_roll);
                    LOG_OUTPUT("IMU/Pitch", m_pitch);
                    LOG_OUTPUT("IMU/Yaw",   m_yaw);

                    // ════════════════════════════════════════════════════════════════
                    //  NOVO: Criando e logando o Pose3d para visualização 3D
                    // ════════════════════════════════════════════════════════════════
                    
                    // Translações: X=0, Y=0, Z=0
                    // Rotações: Convertendo os seus ângulos de graus de volta para radianos
                    WPose3d robotPose = WPose3d_rpy(
                        1.0, 0.0, 0.2, 
                        m_roll  * (M_PI / 180.0), 
                        m_pitch * (M_PI / 180.0), 
                        m_yaw   * (M_PI / 180.0)
                    );

                    // Envia para o AdvantageScope (aparecerá na aba 3D Field)
                    LOG_OUTPUT("Robot/Pose3d", robotPose);
                }
            }
        }
    }

    // Getters para usar no main se necessário
    float getRoll()  const { return m_roll; }
    float getPitch() const { return m_pitch; }
    float getYaw()   const { return m_yaw; }

private:
    Adafruit_BNO08x m_bno;
    int m_sda, m_scl, m_intr, m_rst;
    bool m_ready = false;
    float m_roll=0, m_pitch=0, m_yaw=0;

    static void quaternionToEuler(float qr, float qi, float qj, float qk, float& r, float& p, float& y) {
        float sqr = qr*qr, sqi = qi*qi, sqj = qj*qj, sqk = qk*qk;
        r = atan2f(2.0f*(qi*qj + qk*qr), sqi - sqj - sqk + sqr) * RAD_TO_DEG;
        p = asinf(constrain(-2.0f*(qi*qk - qj*qr) / (sqi + sqj + sqk + sqr), -1.0f, 1.0f)) * RAD_TO_DEG;
        y = atan2f(2.0f*(qj*qk + qi*qr), -sqi - sqj + sqk + sqr) * RAD_TO_DEG;
    }
};