#include "AirPlaneContainer.hpp"
// #include "commands/LemeCentralizadoCommand.hpp" // Exemplo de comando

AirPlaneContainer::AirPlaneContainer() {
    // O construtor pode ser usado para registrar comandos
}

void AirPlaneContainer::init() {
    // 1. Inicializa o hardware de cada subsistema
    // m_leme.init();
    // m_motor.init();

    // 2. Configura os Comandos Padrão (Default Commands)
    configureDefaultCommands();
    
    // 3. Configura gatilhos (ex: se altitude < 10m, roda comando X)
    configureButtonBindings();
}

void AirPlaneContainer::configureDefaultCommands() {
    // Define que o Leme deve estar sempre tentando centralizar
    // m_leme.setDefaultCommand(new LemeCentralizadoCommand(&m_leme));
}

void AirPlaneContainer::configureButtonBindings() {
    // Aqui você faria a lógica de: "Se o canal 3 do rádio subir, execute tal Comando"
}