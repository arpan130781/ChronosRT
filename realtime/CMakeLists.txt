add_library(chronos_realtime STATIC
    tasks/src/task_types.cpp
    response_time_analysis/src/response_time_analysis.cpp
    scheduler/src/virtual_cpu_scheduler.cpp
    wall_clock/src/wall_clock_pacer.cpp
)

target_include_directories(chronos_realtime
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/tasks/include
        ${CMAKE_CURRENT_SOURCE_DIR}/response_time_analysis/include
        ${CMAKE_CURRENT_SOURCE_DIR}/scheduler/include
        ${CMAKE_CURRENT_SOURCE_DIR}/wall_clock/include
)

target_link_libraries(chronos_realtime
    PUBLIC
        chronos_core
        chronos_project_options
)
