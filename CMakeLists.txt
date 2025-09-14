# For more information about build system see
# https://docs.espressif.com/projects/esp-idf/en/latest/api-guides/build-system.html
# The following five lines of boilerplate have to be in your project's
# CMakeLists in this exact order for cmake to work correctly
cmake_minimum_required(VERSION 3.16)

# Se debe agregar la subcarpeta porque ESP-IDF solo detecta componentes dentro de components/ en el primer nivel.
set(EXTRA_COMPONENT_DIRS components/app)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)

project(ProyectoFinal)
