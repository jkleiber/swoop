# Tests that check the C++ code against .clang-format and .clang-tidy.
# scripts/setup-clang-tools.sh installs both tools. Other versions may disagree with these.
set(_clang_tools ${PROJECT_SOURCE_DIR}/.tools/clang/bin)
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
  file(RELATIVE_PATH _name ${PROJECT_SOURCE_DIR} ${source})
  add_test(NAME Tidy.${_name}
           COMMAND ${SWOOP_CLANG_TIDY} --quiet --experimental-custom-checks
                   -p ${CMAKE_BINARY_DIR} ${source})
endfunction()

file(GLOB_RECURSE _checked CONFIGURE_DEPENDS core/*.cpp)
foreach(_source ${_checked})
  add_tidy_test(${_source})
endforeach()

# cmake/ide.cmake adds these to the compile commands if it finds the headers they need.
if(TARGET swoop_jni_ide)
  add_tidy_test(${PROJECT_SOURCE_DIR}/bindings/jni/jni.cpp)
endif()
if(TARGET swoop_wasm_ide)
  add_tidy_test(${PROJECT_SOURCE_DIR}/bindings/wasm/wasm.cpp)
endif()
