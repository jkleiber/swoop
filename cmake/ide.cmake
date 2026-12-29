# Adds bindings/ to build/compile_commands.json, for clangd and clang-tidy. These targets are
# never built: Gradle builds the JNI library and scripts/build-wasm.sh the WebAssembly module.
include(cmake/jni.cmake)
if(TARGET swoop_jni_headers)
  add_library(swoop_jni_ide OBJECT EXCLUDE_FROM_ALL bindings/jni/jni.cpp)
  target_link_libraries(swoop_jni_ide PRIVATE swoop swoop_jni_headers)
else()
  message(${_missing_tool} "No jni.h: set JAVA_HOME to a JDK for code completion and checks in bindings/jni")
endif()

set(_sysroot ${PROJECT_SOURCE_DIR}/.tools/emsdk/upstream/emscripten/cache/sysroot)
if(APPLE)
  # On Apple Silicon, CMake adds -arch arm64 to every compile command, and clang rejects that option
  # for WebAssembly. Clearing OSX_ARCHITECTURES does not remove it.
  message(STATUS "No code completion or checks for bindings/wasm on macOS")
elseif(EXISTS ${_sysroot})
  add_library(swoop_wasm_ide OBJECT EXCLUDE_FROM_ALL bindings/wasm/wasm.cpp)
  target_link_libraries(swoop_wasm_ide PRIVATE swoop)
  target_include_directories(swoop_wasm_ide SYSTEM PRIVATE ${json_SOURCE_DIR}/include ${_sysroot}/include/compat)
  target_compile_options(swoop_wasm_ide PRIVATE
    --target=wasm32-unknown-emscripten --sysroot=${_sysroot} -fexceptions)
else()
  message(${_missing_tool} "No Emscripten: run scripts/setup-emsdk.sh for code completion and checks in bindings/wasm")
endif()
