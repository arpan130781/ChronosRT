add_library(chronos_actuators STATIC
    src/cooling_actuator.cpp
)

target_include_directories(chronos_actuators
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_link_libraries(chronos_actuators
    PUBLIC
        chronos_project_options
)
