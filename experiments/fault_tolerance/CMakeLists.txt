add_executable(chronos_exp_faults
    src/run_fault_experiments.cpp
)

target_link_libraries(chronos_exp_faults
    PRIVATE
        chronos_fault_injection
        chronos_project_options
)

if(CHRONOS_HAS_VERILATOR)
    target_link_libraries(chronos_exp_faults PRIVATE chronos_cosim)
    target_compile_definitions(chronos_exp_faults PRIVATE CHRONOS_HAS_VERILATOR=1)
else()
    target_compile_definitions(chronos_exp_faults PRIVATE CHRONOS_HAS_VERILATOR=0)
endif()
