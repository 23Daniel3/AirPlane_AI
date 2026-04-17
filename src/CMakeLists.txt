# src/CMakeLists.txt

idf_component_register(
    SRCS
        "main.cpp"
        "lib/CommandScheduler.cpp"
        "lib/TelemetryManager.cpp"
        "AirPlaneContainer.cpp"
        # Quando você criar as pastas de comandos e subsistemas, 
        # lembre-se de adicionar os .cpp aqui embaixo:
        
    INCLUDE_DIRS 
        "." 
        "lib"   # <--- ESSA LINHA resolve o erro do "CommandScheduler.hpp"
        # "subsystems" # Adicione quando criar a pasta
        # "commands"   # Adicione quando criar a pasta
)