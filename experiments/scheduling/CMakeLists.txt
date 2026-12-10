add_executable(chronos_exp_scheduling
    src/run_scheduling_experiments.cpp
)

target_link_libraries(chronos_exp_scheduling
    PRIVATE
        chronos_realtime
        chronos_project_options
)

if(TARGET nlohmann_json::nlohmann_json)
    target_link_libraries(chronos_exp_scheduling PRIVATE nlohmann_json::nlohmann_json)
endif()
