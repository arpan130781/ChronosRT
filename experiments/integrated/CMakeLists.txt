add_executable(chronos_exp_integrated
    src/run_integrated_experiments.cpp
)

target_link_libraries(chronos_exp_integrated
    PRIVATE
        chronos_devs
        chronos_fault_injection
        nlohmann_json::nlohmann_json
)

if(CHRONOS_HAS_VERILATOR)
    target_link_libraries(chronos_exp_integrated PRIVATE chronos_cosim)
    target_compile_definitions(chronos_exp_integrated PRIVATE CHRONOS_HAS_VERILATOR=1)
else()
    target_compile_definitions(chronos_exp_integrated PRIVATE CHRONOS_HAS_VERILATOR=0)
endif()
