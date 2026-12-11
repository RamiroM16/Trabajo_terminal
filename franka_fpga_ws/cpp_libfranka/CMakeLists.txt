cmake_minimum_required(VERSION 3.16)
project(panda_fpga_controller LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(Threads REQUIRED)

# 1. Pruebas unitarias offline (compilan SIEMPRE, incluso sin libfranka instalado)
add_executable(test_offline_logic tests/test_offline_logic.cpp)
target_include_directories(test_offline_logic PRIVATE include)
target_link_libraries(test_offline_logic PRIVATE Threads::Threads)
target_compile_options(test_offline_logic PRIVATE -O3 -Wall -Wextra -Wpedantic)

# 2. Controlador fisico para la PC del laboratorio con libfranka 0.9.0-1
find_package(Franka 0.9.0 QUIET)
if(Franka_FOUND)
  message(STATUS "libfranka encontrada (${Franka_VERSION}) — compilando ejecutable panda_controller")
  add_executable(panda_controller src/panda_controller.cpp)
  target_include_directories(panda_controller PRIVATE include)
  target_link_libraries(panda_controller PRIVATE Franka::Franka Threads::Threads)
  target_compile_options(panda_controller PRIVATE -O3 -Wall -Wextra -Wpedantic)
else()
  message(STATUS "libfranka no instalada en esta maquina — compilando solo test_offline_logic (en la PC del lab se compilara panda_controller automaticamente)")
endif()
