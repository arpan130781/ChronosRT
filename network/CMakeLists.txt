add_library(chronos_network STATIC
    can/src/virtual_can_bus.cpp
    spi/src/virtual_spi_bus.cpp
    uart/src/virtual_uart_channel.cpp
)

target_include_directories(chronos_network
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/can/include
        ${CMAKE_CURRENT_SOURCE_DIR}/spi/include
        ${CMAKE_CURRENT_SOURCE_DIR}/uart/include
)

target_link_libraries(chronos_network
    PUBLIC
        chronos_core
        chronos_safety_reference
        chronos_project_options
)
