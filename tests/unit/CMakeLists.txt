add_executable(test_phase0_environment
    test_phase0_environment.cpp
)

target_link_libraries(test_phase0_environment
    PRIVATE
        chronos_project_options
)

if(nlohmann_json_FOUND)
    target_link_libraries(test_phase0_environment PRIVATE nlohmann_json::nlohmann_json)
    target_compile_definitions(test_phase0_environment PRIVATE CHRONOS_HAS_NLOHMANN_JSON=1)
else()
    target_compile_definitions(test_phase0_environment PRIVATE CHRONOS_HAS_NLOHMANN_JSON=0)
endif()

add_test(NAME phase0_environment COMMAND test_phase0_environment)
