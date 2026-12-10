add_library(chronos_vis_server STATIC
    src/live_session.cpp
    src/tcp_server.cpp
)

target_include_directories(chronos_vis_server
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_link_libraries(chronos_vis_server
    PUBLIC
        chronos_devs
        chronos_realtime
        chronos_project_options
        nlohmann_json::nlohmann_json
)

add_executable(chronos_live_server
    src/main_live_server.cpp
)

target_link_libraries(chronos_live_server
    PRIVATE
        chronos_vis_server
)
