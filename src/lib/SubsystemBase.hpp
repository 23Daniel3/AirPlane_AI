#ifndef SUBSYSTEM_BASE_HPP
#define SUBSYSTEM_BASE_HPP

#include <string>

class SubsystemBase {
public:
    std::string name;

    SubsystemBase(std::string n);
    virtual ~SubsystemBase() {}

    // O equivalente ao periodic() do Java
    virtual void periodic() = 0; 
    
    // Método para inicialização de hardware específica
    virtual void init() = 0;
};

#endif