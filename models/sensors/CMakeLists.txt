add_library(chronos_sensors STATIC
    src/temperature_sensor.cpp
)

target_include_directories(chronos_sensors
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_link_libraries(chronos_sensors
    PUBLIC
        chronos_project_options
)
