cmake_minimum_required(VERSION 3.24)
project(fixtureaction VERSION 0.1.0 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE MinSizeRel)
endif()

include(FetchContent)
# SOURCE_SUBDIR names a directory that does not exist: fetch, but do not build.
FetchContent_Declare(arduinojson
  GIT_REPOSITORY https://github.com/bblanchon/ArduinoJson GIT_TAG v7.4.3 GIT_SHALLOW ON
  SOURCE_SUBDIR none)
FetchContent_MakeAvailable(arduinojson)

# The configuration used until one is saved to the board.
set(FIXA_CONFIG "${CMAKE_CURRENT_SOURCE_DIR}/config/nucleo-default.json" CACHE FILEPATH
  "Built-in configuration")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${FIXA_CONFIG}")
file(READ "${FIXA_CONFIG}" FIXA_CONFIG_TEXT)
file(CONFIGURE OUTPUT builtin_config.cc @ONLY CONTENT
"#include \"config.h\"
const char* const fixa::kBuiltinConfig = R\"fixa(@FIXA_CONFIG_TEXT@)fixa\";
")

add_library(fixa_core STATIC core/api.cc core/config.cc core/engine.cc core/thermocouple.cc
  core/waveform.cc ${CMAKE_CURRENT_BINARY_DIR}/builtin_config.cc)
target_include_directories(fixa_core PUBLIC core)
target_include_directories(fixa_core PUBLIC ${arduinojson_SOURCE_DIR}/src)
target_compile_definitions(fixa_core PRIVATE FIXA_VERSION="${PROJECT_VERSION}")
target_compile_options(fixa_core PRIVATE -Wall -Wextra -Wno-missing-field-initializers)

if(CMAKE_CROSSCOMPILING)
  add_subdirectory(target)
else()
  add_executable(fixtureaction-sim sim/main.cc)
  target_include_directories(fixtureaction-sim PRIVATE sim)
  target_link_libraries(fixtureaction-sim PRIVATE fixa_core)

  FetchContent_Declare(googletest
    GIT_REPOSITORY https://github.com/google/googletest GIT_TAG v1.17.0 GIT_SHALLOW ON)
  set(INSTALL_GTEST OFF)
  FetchContent_MakeAvailable(googletest)
  # Apple clang searches /usr/local/include before -isystem, so a GoogleTest
  # installed there would shadow this one. Plain -I comes first.
  foreach(t gtest gtest_main gmock gmock_main)
    set_target_properties(${t} PROPERTIES INTERFACE_SYSTEM_INCLUDE_DIRECTORIES "")
  endforeach()
  enable_testing()
  include(GoogleTest)
  add_executable(fixa_test test/fixa_test.cc)
  target_include_directories(fixa_test PRIVATE sim)
  target_link_libraries(fixa_test PRIVATE fixa_core GTest::gtest_main)
  target_compile_definitions(fixa_test PRIVATE
    DEFAULT_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/config/nucleo-default.json"
    BENCH_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/../examples/bench-config.json")
  gtest_discover_tests(fixa_test)
endif()
