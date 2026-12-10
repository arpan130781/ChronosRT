add_executable(chronos_exp_cosimulation
    src/run_cosim_experiments.cpp
)

target_link_libraries(chronos_exp_cosimulation
    PRIVATE
        chronos_cosim
        nlohmann_json::nlohmann_json
        chronos_project_options
)
