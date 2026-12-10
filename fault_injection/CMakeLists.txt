add_library(chronos_fault_injection STATIC
    src/fault_framework.cpp
)

target_include_directories(chronos_fault_injection
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_link_libraries(chronos_fault_injection
    PUBLIC
        chronos_devs
        nlohmann_json::nlohmann_json
        chronos_project_options
)
