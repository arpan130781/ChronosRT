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

add_executable(test_thermal_plant
    test_thermal_plant.cpp
)
target_link_libraries(test_thermal_plant
    PRIVATE
        chronos_thermal_plant
        Catch2::Catch2WithMain
)
catch_discover_tests(test_thermal_plant)

add_executable(test_event_engine
    test_event_engine.cpp
)
target_link_libraries(test_event_engine
    PRIVATE
        chronos_core
        Catch2::Catch2WithMain
)
catch_discover_tests(test_event_engine)

add_executable(test_control_system
    test_control_system.cpp
)
target_link_libraries(test_control_system
    PRIVATE
        chronos_thermal_plant
        chronos_actuators
        chronos_controllers
        Catch2::Catch2WithMain
)
catch_discover_tests(test_control_system)

add_executable(test_safety_reference
    test_safety_reference.cpp
)
target_link_libraries(test_safety_reference
    PRIVATE
        chronos_safety_reference
        Catch2::Catch2WithMain
)
catch_discover_tests(test_safety_reference)

add_executable(test_devs_system
    test_devs_system.cpp
)
target_link_libraries(test_devs_system
    PRIVATE
        chronos_devs
        Catch2::Catch2WithMain
)
catch_discover_tests(test_devs_system)

add_executable(test_realtime_scheduler
    test_realtime_scheduler.cpp
)
target_link_libraries(test_realtime_scheduler
    PRIVATE
        chronos_realtime
        Catch2::Catch2WithMain
)
catch_discover_tests(test_realtime_scheduler)

add_executable(test_network_models
    test_network_models.cpp
)
target_link_libraries(test_network_models
    PRIVATE
        chronos_network
        Catch2::Catch2WithMain
)
catch_discover_tests(test_network_models)

if(CHRONOS_HAS_VERILATOR)
    add_executable(test_cosimulation
        test_cosimulation.cpp
    )
    target_link_libraries(test_cosimulation
        PRIVATE
            chronos_cosim
            Catch2::Catch2WithMain
    )
    catch_discover_tests(test_cosimulation)
endif()

add_executable(test_fault_injection
    test_fault_injection.cpp
)
target_link_libraries(test_fault_injection
    PRIVATE
        chronos_fault_injection
        Catch2::Catch2WithMain
)
catch_discover_tests(test_fault_injection)

add_executable(test_wall_clock
    test_wall_clock.cpp
)
target_link_libraries(test_wall_clock
    PRIVATE
        chronos_devs
        chronos_realtime
        Catch2::Catch2WithMain
)
catch_discover_tests(test_wall_clock)

add_executable(test_live_server
    test_live_server.cpp
)
target_link_libraries(test_live_server
    PRIVATE
        chronos_vis_server
        Catch2::Catch2WithMain
)
catch_discover_tests(test_live_server)

add_executable(test_scalability
    test_scalability.cpp
)
target_link_libraries(test_scalability
    PRIVATE
        chronos_devs
        Catch2::Catch2WithMain
)
catch_discover_tests(test_scalability)
