cmake_minimum_required(VERSION 3.16.0)

# O PlatformIO gerencia o IDF_PATH automaticamente, 
# mas o arquivo padrão deve ser exatamente assim:
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(AirPlane)