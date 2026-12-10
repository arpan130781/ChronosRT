add_executable(chronos_exp_scalability
    src/run_scalability_benchmarks.cpp
)

target_link_libraries(chronos_exp_scalability
    PRIVATE
        chronos_devs
        chronos_realtime
        chronos_project_options
        nlohmann_json::nlohmann_json
)
