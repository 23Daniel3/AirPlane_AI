#include "Arduino.h"
#include "lib/AirPlaneContainer.hpp"
#include "lib/CommandScheduler.hpp"

// Instanciamos o container globalmente
AirPlaneContainer container;

extern "C" void app_main() {
    initArduino();
    
    // Inicializa toda a lógica do avião
    container.init();

    // Loop de alta prioridade
    while (true) {
        // Roda o Scheduler (que por sua vez roda o periodic() de todos os subsistemas)
        CommandScheduler::getInstance().run();
        
        // 20ms = 50Hz (estabilidade padrão para aeromodelos)
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}