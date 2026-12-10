add_library(chronos_safety_reference STATIC
    src/safety_supervisor_ref.cpp
)

target_include_directories(chronos_safety_reference
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_link_libraries(chronos_safety_reference
    PUBLIC
        chronos_project_options
)
