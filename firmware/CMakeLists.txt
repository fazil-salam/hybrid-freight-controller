cmake_minimum_required(VERSION 3.16)
project(hybrid_freight_controller LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_compile_options(-Wall -Wextra -Werror)

add_library(hybrid_freight_core STATIC
  src/protocols/j1939_codec.cpp
  src/protocols/modbus_rtu.cpp
  src/control/hybrid_controller.cpp
)
target_include_directories(hybrid_freight_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)

add_executable(hybrid_freight_sim
  src/sim/host_bridge.cpp
)
target_link_libraries(hybrid_freight_sim PRIVATE hybrid_freight_core)

add_executable(test_hybrid_controller
  tests/test_hybrid_controller.cpp
)
target_link_libraries(test_hybrid_controller PRIVATE hybrid_freight_core)

enable_testing()
add_test(NAME hybrid_freight_unit_tests COMMAND test_hybrid_controller)
