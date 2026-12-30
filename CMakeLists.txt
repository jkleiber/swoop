cmake_minimum_required(VERSION 3.22)
if(POLICY CMP0135)
  cmake_policy(SET CMP0135 NEW)  # a changed download URL rebuilds what was made from the old one
endif()
project(swoop VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)  # for clangd and clang-tidy
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "" FORCE)
endif()

option(SWOOP_BUILD_TESTS "Build the C++ tests and benchmark" ${PROJECT_IS_TOP_LEVEL})
option(SWOOP_REQUIRE_LINT "Fail if a tool for the C++ format and naming checks is missing" OFF)
option(SWOOP_BUILD_JNI "Build the JNI library for the Java package" OFF)

# Java users may not have Microsoft's C++ runtime, so build it into the library.
if(SWOOP_BUILD_JNI)
  set(CMAKE_MSVC_RUNTIME_LIBRARY MultiThreaded)
endif()

# Header-only dependencies are pinned and fetched so every target (desktop,
# WebAssembly, embedded cross builds) compiles exactly the same code.
include(FetchContent)
set(_eigen_url https://gitlab.com/libeigen/eigen/-/archive/3.4.0/eigen-3.4.0.tar.gz)
set(_json_url https://github.com/nlohmann/json/releases/download/v3.12.0/json.tar.xz)
FetchContent_Declare(eigen
  URL ${_eigen_url}
  SOURCE_SUBDIR do-not-configure)
FetchContent_Declare(json
  URL ${_json_url}
  SOURCE_SUBDIR do-not-configure)
FetchContent_MakeAvailable(eigen json)

add_library(swoop STATIC
  core/src/attempts.cpp
  core/src/clearance.cpp
  core/src/config.cpp
  core/src/diagnose.cpp
  core/src/distance.cpp
  core/src/limits.cpp
  core/src/model.cpp
  core/src/optimizer.cpp
  core/src/path_search.cpp
  core/src/planner.cpp
  core/src/request.cpp
  core/src/seeds.cpp
  core/src/trajectory.cpp)
add_library(swoop::swoop ALIAS swoop)
target_include_directories(swoop PUBLIC core/include)
target_include_directories(swoop SYSTEM PUBLIC ${eigen_SOURCE_DIR})
target_include_directories(swoop SYSTEM PRIVATE ${json_SOURCE_DIR}/include)
if(NOT MSVC)
  target_compile_options(swoop PRIVATE -Wall -Wextra -Wshadow)
endif()

if(EMSCRIPTEN)
  # Writes into visualizer/src/wasm, so projects that embed this one do not build it.
  if(PROJECT_IS_TOP_LEVEL)
    add_subdirectory(bindings/wasm)
  endif()
elseif(SWOOP_BUILD_JNI)
  add_subdirectory(bindings/jni)
endif()

if(SWOOP_BUILD_TESTS AND NOT EMSCRIPTEN)
  enable_testing()

  # Everything that contains these libraries is published with their licenses and the address of their source.
  file(READ licenses/planner.txt _notices)
  foreach(_library eigen json)
    string(FIND "${_notices}" "Source code: ${_${_library}_url}\n" _found)
    if(_found EQUAL -1)
      message(FATAL_ERROR "Update licenses/planner.txt for ${_${_library}_url}")
    endif()
  endforeach()
  FetchContent_Declare(googletest
    URL https://github.com/google/googletest/archive/refs/tags/v1.17.0.tar.gz)
  set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)
  FetchContent_MakeAvailable(googletest)
  add_executable(swoop_tests core/tests/geometry_test.cpp core/tests/model_test.cpp
                               core/tests/config_test.cpp core/tests/planner_test.cpp
                               core/tests/solver_test.cpp core/tests/trajectory_test.cpp)
  target_link_libraries(swoop_tests PRIVATE swoop GTest::gtest_main)
  target_compile_definitions(swoop_tests PRIVATE ROBOTS_DIR="${PROJECT_SOURCE_DIR}/core/tests/robots")
  include(GoogleTest)
  gtest_discover_tests(swoop_tests)

  # Without a tool, its checks are left out of ctest. Pull requests must not pass that way.
  set(_missing_tool WARNING)
  if(SWOOP_REQUIRE_LINT)
    set(_missing_tool FATAL_ERROR)
  endif()
  include(cmake/ide.cmake)
  include(cmake/lint.cmake)

  add_executable(swoop_bench core/bench/bench.cpp)
  target_link_libraries(swoop_bench PRIVATE swoop)
endif()
