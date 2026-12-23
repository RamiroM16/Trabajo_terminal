cmake_minimum_required(VERSION 3.10)
project(panda_fpga_controller LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

# Embebe RPATH de libfranka (ej. /opt/ros/noetic/lib) para ejecutar ./panda_controller
# sin necesidad de hacer source a ROS 1 ni modificar LD_LIBRARY_PATH
set(CMAKE_BUILD_WITH_INSTALL_RPATH FALSE)
set(CMAKE_INSTALL_RPATH_USE_LINK_PATH TRUE)

find_package(Threads REQUIRED)

# 1. Pruebas unitarias offline (compilan SIEMPRE, incluso sin libfranka instalado)
add_executable(test_offline_logic tests/test_offline_logic.cpp)
target_include_directories(test_offline_logic PRIVATE include)
target_link_libraries(test_offline_logic PRIVATE Threads::Threads)
target_compile_options(test_offline_logic PRIVATE -O3 -Wall -Wextra -Wpedantic)

# 1b. Servidor UDP neuronal C++17 (modos --mode int8 bit-exact 0 LSB y --mode fp32 puro)
add_executable(nn_udp_server src/nn_udp_server.cpp)
target_include_directories(nn_udp_server PRIVATE include)
target_compile_options(nn_udp_server PRIVATE -O3 -Wall -Wextra -Wpedantic)

# 1c. Micro-benchmark energetico y de latencia (Tradicional vs ANN FP32 vs QNN INT8 + Intel RAPL)
add_executable(energy_microbench src/energy_microbench.cpp)
target_include_directories(energy_microbench PRIVATE include)
target_compile_options(energy_microbench PRIVATE -O3 -Wall -Wextra -Wpedantic)

# 2. Controlador fisico para la PC del laboratorio con libfranka 0.9.0-1
# Busca automaticamente tanto en rutas estandar del sistema como en instalaciones ROS apt (/opt/ros/*)
find_package(Franka QUIET
  PATHS
    /opt/ros/noetic
    /opt/ros/melodic
    /opt/ros/humble
    /opt/ros/jazzy
    /usr/local
    /usr
)

if(Franka_FOUND)
  message(STATUS "libfranka encontrada (${Franka_VERSION}) en ${Franka_DIR} — compilando panda_controller y energy_microbench (con modelo dinamico real)")
  add_executable(panda_controller src/panda_controller.cpp)
  target_include_directories(panda_controller PRIVATE include)
  if(TARGET Franka::Franka)
    target_link_libraries(panda_controller PRIVATE Franka::Franka Threads::Threads)
    target_link_libraries(energy_microbench PRIVATE Franka::Franka)
  else()
    target_include_directories(panda_controller PRIVATE ${Franka_INCLUDE_DIRS})
    target_link_libraries(panda_controller PRIVATE ${Franka_LIBRARIES} Threads::Threads)
    target_include_directories(energy_microbench PRIVATE ${Franka_INCLUDE_DIRS})
    target_link_libraries(energy_microbench PRIVATE ${Franka_LIBRARIES})
  endif()
  target_compile_options(panda_controller PRIVATE -O3 -Wall -Wextra -Wpedantic)
  target_compile_definitions(energy_microbench PRIVATE HAS_LIBFRANKA=1)
else()
  message(STATUS "libfranka no encontrada en rutas estandar — compilando solo test_offline_logic.")
  message(STATUS "Si libfranka esta en una carpeta local (ej. ~/libfranka/build), ejecuta:")
  message(STATUS "  cmake -DFranka_DIR=/ruta/a/libfranka/build ..")
endif()
