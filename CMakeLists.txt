cmake_minimum_required(VERSION 3.22)
project(trajectory_optimizer VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "" FORCE)
endif()

option(TRAJOPT_BUILD_TESTS "Build the C++ tests, benchmark and CLI" ${PROJECT_IS_TOP_LEVEL})
option(TRAJOPT_BUILD_JNI "Build the JNI library for the Java package" OFF)

# Header-only dependencies are pinned and fetched so every target (desktop,
# WebAssembly, embedded cross builds) compiles exactly the same code.
include(FetchContent)
FetchContent_Declare(eigen
  URL https://gitlab.com/libeigen/eigen/-/archive/3.4.0/eigen-3.4.0.tar.gz
  SOURCE_SUBDIR do-not-configure)
FetchContent_Declare(json
  URL https://github.com/nlohmann/json/releases/download/v3.12.0/json.tar.xz
  SOURCE_SUBDIR do-not-configure)
FetchContent_MakeAvailable(eigen json)

add_library(trajopt STATIC
  core/src/clearance.cpp
  core/src/config.cpp
  core/src/diagnose.cpp
  core/src/distance.cpp
  core/src/limits.cpp
  core/src/model.cpp
  core/src/optimizer.cpp
  core/src/planner.cpp
  core/src/seeds.cpp
  core/src/trajectory.cpp)
add_library(trajopt::trajopt ALIAS trajopt)
target_include_directories(trajopt PUBLIC core/include)
target_include_directories(trajopt SYSTEM PUBLIC ${eigen_SOURCE_DIR})
target_include_directories(trajopt SYSTEM PRIVATE ${json_SOURCE_DIR}/include)
if(NOT MSVC)
  target_compile_options(trajopt PRIVATE -Wall -Wextra)
endif()

if(EMSCRIPTEN)
  add_subdirectory(bindings/wasm)
elseif(TRAJOPT_BUILD_JNI)
  add_subdirectory(bindings/jni)
endif()

if(TRAJOPT_BUILD_TESTS AND NOT EMSCRIPTEN)
  enable_testing()
  FetchContent_Declare(googletest
    URL https://github.com/google/googletest/archive/refs/tags/v1.17.0.tar.gz)
  set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)
  FetchContent_MakeAvailable(googletest)
  add_executable(trajopt_tests core/tests/geometry_test.cpp core/tests/model_test.cpp
                               core/tests/config_test.cpp core/tests/planner_test.cpp)
  target_link_libraries(trajopt_tests PRIVATE trajopt GTest::gtest_main)
  target_compile_definitions(trajopt_tests PRIVATE ROBOTS_DIR="${CMAKE_SOURCE_DIR}/core/tests/robots")
  include(GoogleTest)
  gtest_discover_tests(trajopt_tests)

  # Fails on code that `clang-format -i` would change, such as an if without braces.
  find_program(CLANG_FORMAT NAMES clang-format clang-format-18)
  if(CLANG_FORMAT)
    file(GLOB_RECURSE _sources CONFIGURE_DEPENDS core/*.cpp core/*.hpp bindings/*.cpp)
    add_test(NAME Format COMMAND ${CLANG_FORMAT} --dry-run -Werror ${_sources}
             WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
  endif()
  add_executable(trajopt_bench core/bench/bench.cpp)
  target_link_libraries(trajopt_bench PRIVATE trajopt)
endif()
