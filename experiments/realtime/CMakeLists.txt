add_executable(chronos_exp_realtime
    src/run_realtime_experiments.cpp
)

target_link_libraries(chronos_exp_realtime
    PRIVATE
        chronos_devs
        chronos_realtime
        chronos_project_options
        nlohmann_json::nlohmann_json
)
