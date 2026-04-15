#ifndef AIRPLANE_CONTAINER_HPP
#define AIRPLANE_CONTAINER_HPP

#include "lib/PulseDevice.hpp"
#include "lib/CommandScheduler.hpp"
// Inclua seus outros subsistemas aqui
// #include "subsystems/GPSSubsystem.hpp"

class AirPlaneContainer {
private:
    // 1. Instâncias dos Subsistemas (Singletons naturais do Container)
    // PulseDevice m_leme{ "Leme", 4, 0 };      // Nome, Pino, Canal
    // PulseDevice m_motor{ "Motor", 5, 1 };    // Nome, Pino, Canal
    
    // 2. Métodos privados de configuração
    void configureButtonBindings();
    void configureDefaultCommands();

public:
    AirPlaneContainer();
    
    // Método para ser chamado no app_main
    void init();
};

#endif