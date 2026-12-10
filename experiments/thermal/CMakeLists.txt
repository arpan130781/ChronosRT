add_executable(chronos_exp_thermal
    src/run_thermal_experiments.cpp
)

target_link_libraries(chronos_exp_thermal
    PRIVATE
        chronos_core
        chronos_thermal_plant
        chronos_project_options
)

if(TARGET nlohmann_json::nlohmann_json)
    target_link_libraries(chronos_exp_thermal PRIVATE nlohmann_json::nlohmann_json)
endif()
