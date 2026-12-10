add_executable(chronos_exp_control
    src/run_control_experiments.cpp
)

target_link_libraries(chronos_exp_control
    PRIVATE
        chronos_thermal_plant
        chronos_actuators
        chronos_controllers
        chronos_project_options
)

if(TARGET nlohmann_json::nlohmann_json)
    target_link_libraries(chronos_exp_control PRIVATE nlohmann_json::nlohmann_json)
endif()
