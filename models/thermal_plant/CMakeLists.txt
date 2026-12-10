add_library(chronos_thermal_plant STATIC
    src/thermal_plant.cpp
)

target_include_directories(chronos_thermal_plant
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_link_libraries(chronos_thermal_plant
    PUBLIC
        chronos_project_options
)
