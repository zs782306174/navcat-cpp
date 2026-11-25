cmake_minimum_required(VERSION 3.16)
project(navcat_cpp LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
# compile_commands.json for clangd / VS Code; scripts/build.mjs copies the native one to build/
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

file(GLOB_RECURSE NAVCAT_SOURCES CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/src/*.cpp)

add_library(navcat_core STATIC ${NAVCAT_SOURCES})
target_include_directories(navcat_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_compile_options(navcat_core PRIVATE -Wall -Wextra)
# Deterministic float results across compilers and targets: no fused multiply-add
# and no value-changing float optimisations.
target_compile_options(navcat_core PUBLIC -ffp-contract=off -fno-fast-math -fno-exceptions -fno-rtti)

if(EMSCRIPTEN)
    # -O3 is fastest; -Oz shrinks the .wasm by about a third, at ~5-10% slower crowd
    # updates and ~50% slower navmesh generation.
    option(NAVCAT_OPTIMIZE_SIZE "Optimize the wasm build for size (-Oz) instead of speed (-O3)" OFF)
    if(NAVCAT_OPTIMIZE_SIZE)
        set(NAVCAT_WASM_OPT -Oz)
    else()
        set(NAVCAT_WASM_OPT -O3)
    endif()

    add_executable(navcat_wasm ${CMAKE_CURRENT_SOURCE_DIR}/wasm/c_api.cpp)
    target_link_libraries(navcat_wasm PRIVATE navcat_core)
    # emits navcat-wasm.js (loader + API) and navcat-wasm.wasm, loaded from next to the .js
    set_target_properties(navcat_wasm PROPERTIES OUTPUT_NAME navcat-wasm SUFFIX .js)
    set(NAVCAT_POST_JS ${CMAKE_CURRENT_SOURCE_DIR}/wasm/api.post.js)
    set_property(TARGET navcat_wasm APPEND PROPERTY LINK_DEPENDS ${NAVCAT_POST_JS})
    target_link_options(navcat_wasm PRIVATE
        -sMODULARIZE=1
        -sEXPORT_NAME=createNavcatWasm
        -sENVIRONMENT=web,node
        -sALLOW_MEMORY_GROWTH=1
        -sFILESYSTEM=0
        # smaller than the default dlmalloc; allocation is off the hot paths
        -sMALLOC=emmalloc
        -sEXPORTED_FUNCTIONS=_malloc,_free
        -sEXPORTED_RUNTIME_METHODS=HEAPU8,HEAP32,HEAPU32,HEAPF32,HEAPF64,UTF8ToString
        --post-js ${NAVCAT_POST_JS}
    )
    if(CMAKE_BUILD_TYPE STREQUAL "Release")
        # NDEBUG also keeps libc++'s printf-based abort messages out of the binary
        set(CMAKE_CXX_FLAGS_RELEASE "-DNDEBUG")
        target_compile_options(navcat_core PUBLIC ${NAVCAT_WASM_OPT})
        target_link_options(navcat_wasm PRIVATE ${NAVCAT_WASM_OPT})
    else()
        target_link_options(navcat_wasm PRIVATE -sASSERTIONS=1)
    endif()
else()
    enable_testing()
    add_executable(navcat_smoke ${CMAKE_CURRENT_SOURCE_DIR}/tests/smoke.cpp)
    target_link_libraries(navcat_smoke PRIVATE navcat_core)
    add_test(NAME smoke COMMAND navcat_smoke)
endif()
