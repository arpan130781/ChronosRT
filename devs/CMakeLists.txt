add_library(chronos_devs INTERFACE)

target_include_directories(chronos_devs
    INTERFACE
        ${CMAKE_CURRENT_SOURCE_DIR}/adapters/include
        ${CMAKE_CURRENT_SOURCE_DIR}/atomic/include
        ${CMAKE_CURRENT_SOURCE_DIR}/coupled/include
)

target_link_libraries(chronos_devs
    INTERFACE
        chronos_cadmium_v2
        chronos_core
        chronos_thermal_plant
        chronos_sensors
        chronos_actuators
        chronos_controllers
        chronos_safety_reference
        chronos_project_options
)

add_executable(chronos_devs_runner
    runners/chronos_devs_runner.cpp
)
target_link_libraries(chronos_devs_runner
    PRIVATE
        chronos_devs
)
