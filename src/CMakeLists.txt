# src/CMakeLists.txt

# O "." refere-se à própria pasta src
# Se a pasta 'lib' está dentro de 'src', o caminho é "lib"
idf_component_register(SRCS "main.cpp"
                    INCLUDE_DIRS "." "lib")