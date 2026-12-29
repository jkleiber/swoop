# Tests that check the C++ code against .clang-format and .clang-tidy.
# scripts/setup-clang-tools.sh installs both tools. Other versions may disagree with these.
set(_clang_tools ${CMAKE_SOURCE_DIR}/.tools/clang/bin)
find_program(SWOOP_CLANG_FORMAT clang-format PATHS ${_clang_tools} NO_DEFAULT_PATH)
find_program(SWOOP_CLANG_TIDY clang-tidy PATHS ${_clang_tools} NO_DEFAULT_PATH)
if(NOT SWOOP_CLANG_FORMAT OR NOT SWOOP_CLANG_TIDY)
  message(WARNING "C++ formatting and naming will not be checked. "
                  "Run scripts/setup-clang-tools.sh, then run CMake again.")
  return()
endif()

file(GLOB_RECURSE _formatted CONFIGURE_DEPENDS core/*.cpp core/*.hpp bindings/*.cpp)
add_test(NAME Format COMMAND ${SWOOP_CLANG_FORMAT} --dry-run -Werror ${_formatted})

# One test per file, so that `ctest --parallel` runs them side by side.
function(add_tidy_test source)
  file(RELATIVE_PATH _name ${CMAKE_SOURCE_DIR} ${source})
  add_test(NAME Tidy.${_name}
           COMMAND ${SWOOP_CLANG_TIDY} --quiet --experimental-custom-checks
                   -p ${CMAKE_BINARY_DIR} ${ARGN} ${source})
endfunction()

file(GLOB_RECURSE _checked CONFIGURE_DEPENDS core/*.cpp)
foreach(_source ${_checked})
  add_tidy_test(${_source})
endforeach()

# The bindings are not part of this build, so their include folders are given here.
set(_includes --extra-arg=-I${CMAKE_SOURCE_DIR}/core/include
              --extra-arg=-isystem${eigen_SOURCE_DIR} --extra-arg=-isystem${json_SOURCE_DIR}/include)
find_path(SWOOP_JNI_INCLUDE jni.h PATHS $ENV{JAVA_HOME}/include /usr/lib/jvm/default-java/include)
if(SWOOP_JNI_INCLUDE)
  file(GLOB _jni_platform ${SWOOP_JNI_INCLUDE}/*/jni_md.h)
  get_filename_component(_jni_platform "${_jni_platform}" DIRECTORY)
  add_tidy_test(${CMAKE_SOURCE_DIR}/bindings/jni/jni.cpp ${_includes}
                --extra-arg=-isystem${SWOOP_JNI_INCLUDE} --extra-arg=-isystem${_jni_platform})
else()
  message(STATUS "No jni.h: set JAVA_HOME to check bindings/jni")
endif()

set(_sysroot ${CMAKE_SOURCE_DIR}/.tools/emsdk/upstream/emscripten/cache/sysroot)
if(EXISTS ${_sysroot})
  add_tidy_test(${CMAKE_SOURCE_DIR}/bindings/wasm/wasm.cpp ${_includes}
                --extra-arg=--target=wasm32-unknown-emscripten --extra-arg=--sysroot=${_sysroot}
                --extra-arg=-isystem${_sysroot}/include/compat --extra-arg=-fexceptions)
else()
  message(STATUS "No Emscripten: run scripts/setup-emsdk.sh to check bindings/wasm")
endif()
