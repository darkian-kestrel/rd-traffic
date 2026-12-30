cmake_minimum_required(VERSION 3.20)
project(rdte VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()

option(RDTE_BUILD_TESTS "Build tests" ON)
option(RDTE_BUILD_EXAMPLES "Build examples" ON)
option(RDTE_BUILD_BENCHMARKS "Build benchmarks" ON)
option(RDTE_ENABLE_SANITIZERS "Enable ASan/UBSan" OFF)
if(RDTE_ENABLE_SANITIZERS AND NOT MSVC)
  add_compile_options(-fsanitize=address,undefined)
  add_link_options(-fsanitize=address,undefined)
endif()

add_library(rdte
  src/network.cpp
  src/network_import.cpp
  src/simulation.cpp
  src/builders.cpp
  src/builders_roundabout.cpp
  src/c_api.cpp
)
add_library(rdte::rdte ALIAS rdte)
target_include_directories(rdte PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_compile_definitions(rdte PUBLIC RDTE_VERSION_STR="${PROJECT_VERSION}")
if(MSVC)
  target_compile_options(rdte PRIVATE /W4)
else()
  target_compile_options(rdte PRIVATE -Wall -Wextra -Wpedantic)
endif()
# Shared-library option for bindings (Godot adapter will typically load this).
option(RDTE_BUILD_SHARED "Build shared library" OFF)
if(RDTE_BUILD_SHARED)
  add_library(rdte_shared SHARED
    src/network.cpp src/network_import.cpp src/simulation.cpp src/builders.cpp src/builders_roundabout.cpp src/c_api.cpp)
  target_include_directories(rdte_shared PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
  target_compile_definitions(rdte_shared PUBLIC RDTE_VERSION_STR="${PROJECT_VERSION}")
  set_target_properties(rdte_shared PROPERTIES OUTPUT_NAME rdte)
endif()

if(RDTE_BUILD_TESTS)
  enable_testing()
  add_executable(rdte_tests tests/test_main.cpp)
  target_link_libraries(rdte_tests PRIVATE rdte)
  find_package(Threads REQUIRED)
  target_link_libraries(rdte_tests PRIVATE Threads::Threads)
  if(NOT MSVC)
    target_compile_options(rdte_tests PRIVATE -Wall -Wextra)
  endif()
  add_test(NAME rdte_tests COMMAND rdte_tests)
endif()

if(RDTE_BUILD_EXAMPLES)
  add_executable(rdte_scenario examples/scenario.cpp)
  target_link_libraries(rdte_scenario PRIVATE rdte)
  # Headless consumer through the C ABI only (Godot-adapter contract evidence, M7).
  add_executable(rdte_godot_consumer examples/godot_consumer.cpp)
  target_link_libraries(rdte_godot_consumer PRIVATE rdte)
  add_test(NAME rdte_godot_consumer COMMAND rdte_godot_consumer)
endif()

if(RDTE_BUILD_BENCHMARKS)
  add_executable(rdte_bench benchmarks/bench.cpp)
  target_link_libraries(rdte_bench PRIVATE rdte)
endif()
