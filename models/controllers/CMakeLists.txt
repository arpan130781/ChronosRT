add_library(chronos_controllers STATIC
    src/controllers.cpp
)

target_include_directories(chronos_controllers
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_link_libraries(chronos_controllers
    PUBLIC
        chronos_sensors
        chronos_project_options
)
