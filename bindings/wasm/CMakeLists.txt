# Emits an ES module plus .wasm straight into the visualizer's source tree.
add_executable(swoop_wasm wasm.cpp)
target_link_libraries(swoop_wasm PRIVATE swoop embind)
target_include_directories(swoop_wasm SYSTEM PRIVATE ${json_SOURCE_DIR}/include)
target_compile_options(swoop PUBLIC -fwasm-exceptions -sWASM_LEGACY_EXCEPTIONS=1)
target_link_options(swoop_wasm PRIVATE -fwasm-exceptions -sWASM_LEGACY_EXCEPTIONS=1 -sMODULARIZE=1 -sEXPORT_ES6=1
  -sEXPORT_NAME=createSwoop -sENVIRONMENT=web,worker,node -sALLOW_MEMORY_GROWTH=1 -sSTACK_SIZE=1MB)
set_target_properties(swoop_wasm PROPERTIES OUTPUT_NAME swoop
  RUNTIME_OUTPUT_DIRECTORY ${PROJECT_SOURCE_DIR}/visualizer/src/wasm)
