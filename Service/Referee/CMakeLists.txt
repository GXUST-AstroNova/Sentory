set(_referee_ioc "${PROJECT_SOURCE_DIR}/Dm_02_Bsp_V2.ioc")
set(_referee_uart_header "${PROJECT_SOURCE_DIR}/Core/Inc/usart.h")
set(_referee_uart_source "${PROJECT_SOURCE_DIR}/Core/Src/usart.c")
if(NOT EXISTS "${_referee_ioc}" OR NOT EXISTS "${_referee_uart_header}" OR
   NOT EXISTS "${_referee_uart_source}")
    message(FATAL_ERROR
        "Referee UART validation requires the CubeMX .ioc and generated USART sources")
endif()

file(STRINGS "${_referee_uart_header}" _referee_handle_decls
    REGEX "^extern UART_HandleTypeDef huart[0-9]+;")
set(_referee_uart_traits "")
foreach(_referee_handle_decl IN LISTS _referee_handle_decls)
    string(REGEX MATCH "huart[0-9]+" _referee_handle "${_referee_handle_decl}")
    string(REGEX REPLACE "^huart" "" _referee_uart_number "${_referee_handle}")
    if(_referee_uart_number STREQUAL "1" OR _referee_uart_number STREQUAL "2" OR
       _referee_uart_number STREQUAL "3" OR _referee_uart_number STREQUAL "6" OR
       _referee_uart_number STREQUAL "10")
        set(_referee_peripheral "USART${_referee_uart_number}")
    else()
        set(_referee_peripheral "UART${_referee_uart_number}")
    endif()

    file(STRINGS "${_referee_ioc}" _referee_ioc_uart
        REGEX "^Mcu\\.IP[0-9]+=${_referee_peripheral}$")
    if(NOT _referee_ioc_uart)
        continue()
    endif()

    file(STRINGS "${_referee_uart_source}" _referee_baud_line
        REGEX "${_referee_handle}\\.Init\\.BaudRate[ \t]*=[ \t]*[0-9]+;")
    if(NOT _referee_baud_line)
        message(FATAL_ERROR
            "Cannot read ${_referee_handle} baud rate from Core/Src/usart.c")
    endif()
    string(REGEX REPLACE "^.*\\.Init\\.BaudRate[ \t]*=[ \t]*" ""
        _referee_baud_tail "${_referee_baud_line}")
    string(REGEX REPLACE "[^0-9].*$" "" _referee_baud "${_referee_baud_tail}")
    string(APPEND _referee_uart_traits
        "template <> struct ConfiguredUartBaud<&${_referee_handle}> : std::integral_constant<std::uint32_t, ${_referee_baud}U> {};\n")
endforeach()

if(NOT _referee_uart_traits)
    message(FATAL_ERROR "No enabled UART handles with generated baud rates were found")
endif()

set(_referee_generated_dir "${PROJECT_BINARY_DIR}/generated/Referee")
file(MAKE_DIRECTORY "${_referee_generated_dir}")
configure_file(
    "${CMAKE_CURRENT_SOURCE_DIR}/referee_build_config.hpp.in"
    "${_referee_generated_dir}/referee_build_config.hpp"
    @ONLY)

target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    referee_protocol.cpp
    referee_service.cpp)
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}"
    "${_referee_generated_dir}")
