# Adds bindings/ to build/compile_commands.json, for clangd and clang-tidy. These targets are
# never built: Gradle builds the JNI library and scripts/build-wasm.sh the WebAssembly module.
file(GLOB _wpilib_jdks $ENV{HOME}/wpilib/*/jdk/include)
find_path(SWOOP_JNI_INCLUDE jni.h
          PATHS $ENV{JAVA_HOME}/include ${_wpilib_jdks} /usr/lib/jvm/default-java/include)
if(SWOOP_JNI_INCLUDE)
  file(GLOB _jni_platform ${SWOOP_JNI_INCLUDE}/*/jni_md.h)
  get_filename_component(_jni_platform "${_jni_platform}" DIRECTORY)
  add_library(swoop_jni_ide OBJECT EXCLUDE_FROM_ALL bindings/jni/jni.cpp)
  target_link_libraries(swoop_jni_ide PRIVATE swoop)
  target_include_directories(swoop_jni_ide SYSTEM PRIVATE ${SWOOP_JNI_INCLUDE} ${_jni_platform})
else()
  message(WARNING "No jni.h: set JAVA_HOME to a JDK for code completion and checks in bindings/jni")
endif()

set(_sysroot ${CMAKE_SOURCE_DIR}/.tools/emsdk/upstream/emscripten/cache/sysroot)
if(EXISTS ${_sysroot})
  add_library(swoop_wasm_ide OBJECT EXCLUDE_FROM_ALL bindings/wasm/wasm.cpp)
  target_link_libraries(swoop_wasm_ide PRIVATE swoop)
  target_include_directories(swoop_wasm_ide SYSTEM PRIVATE ${json_SOURCE_DIR}/include ${_sysroot}/include/compat)
  target_compile_options(swoop_wasm_ide PRIVATE
    --target=wasm32-unknown-emscripten --sysroot=${_sysroot} -fexceptions)
else()
  message(WARNING "No Emscripten: run scripts/setup-emsdk.sh for code completion and checks in bindings/wasm")
endif()
