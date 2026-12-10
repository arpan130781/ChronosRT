add_executable(chronos_exp_network
    src/run_network_experiments.cpp
)

target_link_libraries(chronos_exp_network
    PRIVATE
        chronos_devs
        chronos_network
        chronos_project_options
)
