add_library(chronos_cosim_time STATIC
    time_synchronization/src/virtual_time_sync.cpp
)
target_include_directories(chronos_cosim_time
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/time_synchronization/include
)
target_link_libraries(chronos_cosim_time
    PUBLIC
        chronos_project_options
)

add_library(chronos_cosim_reg STATIC
    register_interface/src/rtl_register_map.cpp
)
target_include_directories(chronos_cosim_reg
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/register_interface/include
)
target_link_libraries(chronos_cosim_reg
    PUBLIC
        chronos_safety_reference
        chronos_project_options
)

find_package(verilator QUIET HINTS
    "${CMAKE_SOURCE_DIR}/third_party/oss-cad-suite/share/verilator"
    "/opt/homebrew/opt/verilator/share/verilator"
    "/usr/share/verilator"
)

option(CHRONOS_REQUIRE_VERILATOR "Require Verilator instead of skipping co-simulation targets" OFF)

set(CHRONOS_HAS_VERILATOR FALSE PARENT_SCOPE)

if(verilator_FOUND)
    set(CHRONOS_HAS_VERILATOR TRUE PARENT_SCOPE)
    message(STATUS "  Verilator CMake   : FOUND (${VERILATOR_ROOT})")
    find_program(CHRONOS_VERILATOR_BIN verilator HINTS "${CMAKE_SOURCE_DIR}/third_party/oss-cad-suite/bin" "${VERILATOR_ROOT}/bin")
    if(CHRONOS_VERILATOR_BIN)
        execute_process(
            COMMAND "${CHRONOS_VERILATOR_BIN}" --version
            OUTPUT_VARIABLE _verilator_ver_out
            ERROR_QUIET
            OUTPUT_STRIP_TRAILING_WHITESPACE
        )
        string(REGEX REPLACE "\r?\n.*" "" _verilator_ver_line "${_verilator_ver_out}")
        target_compile_definitions(chronos_project_options INTERFACE CHRONOS_VERILATOR_VERSION_STR="${_verilator_ver_line}")
    endif()

    set(CHRONOS_RTL_SOURCES
        "${CMAKE_SOURCE_DIR}/fpga/rtl/reset_sync.sv"
        "${CMAKE_SOURCE_DIR}/fpga/rtl/clock_enable.sv"
        "${CMAKE_SOURCE_DIR}/fpga/rtl/counter.sv"
        "${CMAKE_SOURCE_DIR}/fpga/rtl/pwm.sv"
        "${CMAKE_SOURCE_DIR}/fpga/rtl/watchdog.sv"
        "${CMAKE_SOURCE_DIR}/fpga/rtl/deadline_monitor.sv"
        "${CMAKE_SOURCE_DIR}/fpga/rtl/threshold_comparator.sv"
        "${CMAKE_SOURCE_DIR}/fpga/rtl/fault_latch.sv"
        "${CMAKE_SOURCE_DIR}/fpga/rtl/safety_fsm.sv"
        "${CMAKE_SOURCE_DIR}/fpga/rtl/spi_slave.sv"
        "${CMAKE_SOURCE_DIR}/fpga/rtl/register_bank.sv"
        "${CMAKE_SOURCE_DIR}/fpga/rtl/top.sv"
    )

    set(_chronos_verilator_trace_arg TRACE)
    if(EXISTS "${VERILATOR_ROOT}/verilator-config.cmake")
        file(READ "${VERILATOR_ROOT}/verilator-config.cmake" _verilator_cmake_cfg)
        if(_verilator_cmake_cfg MATCHES "VERILATE_TRACE_VCD")
            set(_chronos_verilator_trace_arg TRACE_VCD)
        endif()
    elseif(DEFINED verilator_VERSION AND verilator_VERSION VERSION_GREATER_EQUAL "5.036")
        set(_chronos_verilator_trace_arg TRACE_VCD)
    endif()
    message(STATUS "  Verilator trace   : ${_chronos_verilator_trace_arg}")

    add_library(chronos_vtop_cycle STATIC)
    target_compile_features(chronos_vtop_cycle PRIVATE cxx_std_17)
    if(CHRONOS_ENABLE_SANITIZERS AND CMAKE_CXX_COMPILER_ID MATCHES "Clang|GNU")
        target_compile_options(chronos_vtop_cycle PRIVATE -fsanitize=address,undefined -fno-omit-frame-pointer)
        target_link_options(chronos_vtop_cycle PUBLIC -fsanitize=address,undefined)
    endif()
    verilate(chronos_vtop_cycle
        PREFIX Vtop_cycle
        ${_chronos_verilator_trace_arg}
        TOP_MODULE top
        INCLUDE_DIRS "${CMAKE_SOURCE_DIR}/fpga/rtl"
        VERILATOR_ARGS
            -DCHRONOS_COSIM
            --assert
            -Wall
            -Wno-DECLFILENAME
            -GTICK_CE_DIV=25000
            -GPWM_CE_DIV=1
            -GINIT_SETTLE_CYCLES=2
        SOURCES ${CHRONOS_RTL_SOURCES}
    )

    add_library(chronos_vtop_hybrid STATIC)
    target_compile_features(chronos_vtop_hybrid PRIVATE cxx_std_17)
    if(CHRONOS_ENABLE_SANITIZERS AND CMAKE_CXX_COMPILER_ID MATCHES "Clang|GNU")
        target_compile_options(chronos_vtop_hybrid PRIVATE -fsanitize=address,undefined -fno-omit-frame-pointer)
        target_link_options(chronos_vtop_hybrid PUBLIC -fsanitize=address,undefined)
    endif()
    verilate(chronos_vtop_hybrid
        PREFIX Vtop_hybrid
        ${_chronos_verilator_trace_arg}
        TOP_MODULE top
        INCLUDE_DIRS "${CMAKE_SOURCE_DIR}/fpga/rtl"
        VERILATOR_ARGS
            -DCHRONOS_COSIM
            --assert
            -Wall
            -Wno-DECLFILENAME
            -GTICK_CE_DIV=100
            -GPWM_CE_DIV=1
            -GINIT_SETTLE_CYCLES=2
        SOURCES ${CHRONOS_RTL_SOURCES}
    )

    add_library(chronos_cosim STATIC
        verilator_bridge/src/verilator_safety_bridge.cpp
        equivalence_tests/src/equivalence_checker.cpp
    )
    target_include_directories(chronos_cosim
        SYSTEM PRIVATE
            "${CMAKE_CURRENT_BINARY_DIR}/CMakeFiles/chronos_vtop_cycle.dir/Vtop_cycle.dir"
            "${CMAKE_CURRENT_BINARY_DIR}/CMakeFiles/chronos_vtop_hybrid.dir/Vtop_hybrid.dir"
            "${VERILATOR_ROOT}/include"
            "${VERILATOR_ROOT}/include/vltstd"
    )
    target_include_directories(chronos_cosim
        PUBLIC
            ${CMAKE_CURRENT_SOURCE_DIR}/verilator_bridge/include
            ${CMAKE_CURRENT_SOURCE_DIR}/equivalence_tests/include
    )
    target_link_libraries(chronos_cosim
        PUBLIC
            chronos_cosim_time
            chronos_cosim_reg
            chronos_devs
            chronos_project_options
        PRIVATE
            chronos_vtop_cycle
            chronos_vtop_hybrid
    )
    if(APPLE)
        target_link_options(chronos_cosim
            PUBLIC
                -Wl,-U,__Z15vl_time_stamp64v,-U,__Z13sc_time_stampv,-U,_vlog_startup_routines
        )
    endif()
else()
    if(CHRONOS_REQUIRE_VERILATOR)
        message(FATAL_ERROR "Verilator is required (CHRONOS_REQUIRE_VERILATOR=ON) but was not found")
    endif()
    message(STATUS "  Verilator CMake   : NOT FOUND (skipping chronos_cosim target)")
endif()
