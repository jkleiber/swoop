# Emits an ES module plus .wasm straight into the visualizer's source tree.
add_executable(trajopt_wasm wasm.cpp)
target_link_libraries(trajopt_wasm PRIVATE trajopt embind)
target_include_directories(trajopt_wasm SYSTEM PRIVATE ${json_SOURCE_DIR}/include)
target_compile_options(trajopt PUBLIC -fwasm-exceptions -sWASM_LEGACY_EXCEPTIONS=1)
target_link_options(trajopt_wasm PRIVATE -fwasm-exceptions -sWASM_LEGACY_EXCEPTIONS=1 -sMODULARIZE=1 -sEXPORT_ES6=1
  -sEXPORT_NAME=createTrajopt -sENVIRONMENT=web,worker,node -sALLOW_MEMORY_GROWTH=1 -sSTACK_SIZE=1MB)
set_target_properties(trajopt_wasm PROPERTIES OUTPUT_NAME trajopt
  RUNTIME_OUTPUT_DIRECTORY ${CMAKE_SOURCE_DIR}/visualizer/src/wasm)
