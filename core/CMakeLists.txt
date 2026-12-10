add_library(chronos_core STATIC
    simulation_clock/src/simulation_clock.cpp
    event_queue/src/event_queue.cpp
    message_bus/src/message_bus.cpp
    logging/src/event_logger.cpp
    event_engine/src/event_engine.cpp
)

target_include_directories(chronos_core
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/simulation_clock/include
        ${CMAKE_CURRENT_SOURCE_DIR}/event_queue/include
        ${CMAKE_CURRENT_SOURCE_DIR}/message_bus/include
        ${CMAKE_CURRENT_SOURCE_DIR}/logging/include
        ${CMAKE_CURRENT_SOURCE_DIR}/event_engine/include
)

target_link_libraries(chronos_core
    PUBLIC
        chronos_project_options
)
