# =============================================================================
# Proyecto ESP-IDF del DAQ. PlatformIO lo usa para invocar el sistema de
# compilación de ESP-IDF (CMake). No hace falta modificarlo.
# =============================================================================
cmake_minimum_required(VERSION 3.16.0)
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(DAQ_principal)
