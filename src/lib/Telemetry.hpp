#ifndef TELEMETRY_HPP
#define TELEMETRY_HPP

#include <map>
#include <string>
#include <ArduinoJson.h> 

class Telemetry {
private:
    static std::map<std::string, std::string> dataPoints;

public:
    // Salva ou atualiza um valor
    static void set(std::string key, std::string value) {
        dataPoints[key] = value;
    }

    static void set(std::string key, double value) {
        dataPoints[key] = std::to_string(value);
    }

    // Gera o pacote para enviar via Wi-Fi (usado pela Task de Comms)
    static std::string getJSON() {
        StaticJsonDocument<512> doc;
        for (auto const& [key, val] : dataPoints) {
            doc[key] = val;
        }
        std::string output;
        serializeJson(doc, output);
        return output;
    }
};

// Inicialização do membro estático
inline std::map<std::string, std::string> Telemetry::dataPoints;

#endif