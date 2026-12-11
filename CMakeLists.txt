cmake_minimum_required(VERSION 3.19)

project(
    ChronosRT
    VERSION 0.1.0
    DESCRIPTION "DEVS-Based Real-Time Embedded System and FPGA RTL Co-Simulation Framework"
    LANGUAGES CXX
)

# Enforce C++17 across all targets (aligned with Cadmium v2)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

option(CHRONOS_STRICT_WARNINGS "Enable strict compiler warning flags" ON)
option(CHRONOS_WARNINGS_AS_ERRORS "Treat compiler warnings as errors" ON)
option(CHRONOS_ENABLE_SANITIZERS "Enable ASan and UBSan on supported compilers" OFF)
option(CHRONOS_BUILD_TESTS "Build automated test targets" ON)
option(CHRONOS_EVAL_RT_CADMIUM "Fetch and evaluate RT-Cadmium dev-rt branch" ON)

add_library(chronos_project_options INTERFACE)
target_compile_features(chronos_project_options INTERFACE cxx_std_17)
target_compile_definitions(
    chronos_project_options
    INTERFACE
        CHRONOS_COMPILER_VERSION_STR="${CMAKE_CXX_COMPILER_ID} ${CMAKE_CXX_COMPILER_VERSION}"
)

if(CHRONOS_STRICT_WARNINGS)
    if(CMAKE_CXX_COMPILER_ID MATCHES "Clang|GNU")
        target_compile_options(
            chronos_project_options
            INTERFACE
                -Wall
                -Wextra
                -Wpedantic
                -Wconversion
                -Wsign-conversion
                -Wshadow
                -Wnon-virtual-dtor
                -Wold-style-cast
        )
        if(CHRONOS_WARNINGS_AS_ERRORS)
            target_compile_options(chronos_project_options INTERFACE -Werror)
        endif()
    endif()
endif()

if(CHRONOS_ENABLE_SANITIZERS)
    if(CMAKE_CXX_COMPILER_ID MATCHES "Clang|GNU")
        target_compile_options(
            chronos_project_options
            INTERFACE -fsanitize=address,undefined -fno-omit-frame-pointer
        )
        target_link_options(
            chronos_project_options
            INTERFACE -fsanitize=address,undefined
        )
    endif()
endif()

# Optional pre-installed dependencies detected at configure time
find_package(nlohmann_json QUIET)
if(NOT nlohmann_json_FOUND)
    include(FetchContent)
    set(FETCHCONTENT_BASE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/third_party/_deps"
        CACHE PATH "Shared FetchContent cache across presets")
    FetchContent_Declare(
        nlohmann_json
        URL https://github.com/nlohmann/json/releases/download/v3.11.3/json.tar.xz
        DOWNLOAD_EXTRACT_TIMESTAMP TRUE
    )
    FetchContent_MakeAvailable(nlohmann_json)
endif()
find_package(Boost CONFIG QUIET)
find_package(Eigen3 QUIET)
find_package(fmt QUIET)

# On Apple Silicon macOS, Apple Clang pairs with Homebrew libomp for OpenMP support.
if(APPLE AND CMAKE_CXX_COMPILER_ID MATCHES "Clang" AND EXISTS "/opt/homebrew/opt/libomp")
    if(NOT DEFINED OpenMP_ROOT)
        set(OpenMP_ROOT "/opt/homebrew/opt/libomp")
    endif()
endif()
find_package(OpenMP QUIET)

message(STATUS "ChronosRT CMake configuration:")
message(STATUS "  Host system       : ${CMAKE_HOST_SYSTEM_NAME} (${CMAKE_HOST_SYSTEM_PROCESSOR})")
message(STATUS "  C++ compiler      : ${CMAKE_CXX_COMPILER_ID} ${CMAKE_CXX_COMPILER_VERSION}")
message(STATUS "  nlohmann_json     : ${nlohmann_json_FOUND}")
message(STATUS "  Boost             : ${Boost_FOUND}")
message(STATUS "  Eigen3            : ${Eigen3_FOUND}")
message(STATUS "  fmt               : ${fmt_FOUND}")
message(STATUS "  OpenMP (C++)      : ${OpenMP_CXX_FOUND}")

add_subdirectory(core)
add_subdirectory(models/thermal_plant)
add_subdirectory(models/sensors)
add_subdirectory(models/actuators)
add_subdirectory(models/controllers)
add_subdirectory(models/safety_reference)
add_subdirectory(realtime)
add_subdirectory(network)
add_subdirectory(experiments/thermal)
add_subdirectory(experiments/control)
add_subdirectory(experiments/scheduling)
add_subdirectory(experiments/communication)

# Pin SimulationEverywhere/cadmium_v2 (main branch, header-only PDEVS)
include(FetchContent)
set(FETCHCONTENT_BASE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/third_party/_deps"
    CACHE PATH "Shared FetchContent cache across presets")
FetchContent_Declare(
    cadmium_v2
    URL https://github.com/SimulationEverywhere/cadmium_v2/archive/f0f3ed248f4f847b819a0e07e5865136b1d23cc9.tar.gz
    DOWNLOAD_EXTRACT_TIMESTAMP TRUE
    SOURCE_SUBDIR cmake_disabled_unused
)
FetchContent_MakeAvailable(cadmium_v2)
add_library(chronos_cadmium_v2 INTERFACE)
target_include_directories(chronos_cadmium_v2 SYSTEM INTERFACE "${cadmium_v2_SOURCE_DIR}/include")
target_link_libraries(chronos_cadmium_v2 INTERFACE nlohmann_json::nlohmann_json)
if(OpenMP_CXX_FOUND)
    target_link_libraries(chronos_cadmium_v2 INTERFACE OpenMP::OpenMP_CXX)
endif()

if(CHRONOS_EVAL_RT_CADMIUM)
    FetchContent_Declare(
        cadmium_dev_rt
        URL https://github.com/SimulationEverywhere/cadmium_v2/archive/f7d8409b8c8afb9e8d1a021cbe08501d84cc6e3b.tar.gz
        DOWNLOAD_EXTRACT_TIMESTAMP TRUE
        SOURCE_SUBDIR cmake_disabled_unused
    )
    FetchContent_MakeAvailable(cadmium_dev_rt)
    set(CHRONOS_CADMIUM_DEV_RT_INCLUDE_DIR "${cadmium_dev_rt_SOURCE_DIR}/include")
endif()

add_subdirectory(devs)
add_subdirectory(fault_injection)
add_subdirectory(cosimulation)
if(CHRONOS_HAS_VERILATOR)
    add_subdirectory(experiments/cosimulation)
endif()
add_subdirectory(experiments/fault_tolerance)
add_subdirectory(experiments/realtime)
add_subdirectory(experiments/scalability)
add_subdirectory(experiments/integrated)
add_subdirectory(visualization/server)

if(CHRONOS_BUILD_TESTS)
    find_package(Catch2 3 QUIET)
    if(NOT Catch2_FOUND)
        include(FetchContent)
        set(FETCHCONTENT_BASE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/third_party/_deps"
            CACHE PATH "Shared FetchContent cache across presets")
        FetchContent_Declare(
            Catch2
            URL https://github.com/catchorg/Catch2/archive/refs/tags/v3.16.1.tar.gz
            DOWNLOAD_EXTRACT_TIMESTAMP TRUE
        )
        FetchContent_MakeAvailable(Catch2)
        list(APPEND CMAKE_MODULE_PATH "${catch2_SOURCE_DIR}/extras")
    endif()
    include(CTest)
    include(Catch)
    enable_testing()
    add_subdirectory(tests/unit)
endif()
