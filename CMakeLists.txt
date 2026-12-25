cmake_minimum_required(VERSION 3.12)

# Copy program to ram during boot
set(PICO_COPY_TO_RAM 1)

# Check for custom cross environment settings
if(EXISTS $ENV{HOME}/cross-env.cmake)
  message(STATUS "Custom cross environment detected")
  include($ENV{HOME}/cross-env.cmake)
else()
  message(STATUS "Custom cross environment is not detected")
endif()

set(PICO_SDK_PATH ${CMAKE_CURRENT_SOURCE_DIR}/pico-sdk)

include(pico_sdk_import.cmake)

project(usb2n64_adapter)

pico_sdk_init()

add_executable(usb2n64_adapter)

pico_generate_pio_header(usb2n64_adapter ${CMAKE_CURRENT_LIST_DIR}/n64send.pio)

target_sources(usb2n64_adapter PUBLIC
        ${CMAKE_CURRENT_LIST_DIR}/main.c
        ${CMAKE_CURRENT_LIST_DIR}/hid_app.c
        ${CMAKE_CURRENT_LIST_DIR}/hid_parser.c
        ${CMAKE_CURRENT_LIST_DIR}/ota.c
        )

add_custom_target(generate_git_version ALL
        COMMAND ${CMAKE_COMMAND}
                -DSRC_DIR=${CMAKE_CURRENT_SOURCE_DIR}
                -DOUT_FILE=${CMAKE_CURRENT_BINARY_DIR}/generated/git_version.h
                -P ${CMAKE_CURRENT_SOURCE_DIR}/cmake/git_version.cmake
        BYPRODUCTS ${CMAKE_CURRENT_BINARY_DIR}/generated/git_version.h
        )
add_dependencies(usb2n64_adapter generate_git_version)

# Make sure TinyUSB can find tusb_config.h and firmware can find git_version.h
target_include_directories(usb2n64_adapter PUBLIC
        ${CMAKE_CURRENT_LIST_DIR}
        ${CMAKE_CURRENT_BINARY_DIR}/generated)

target_compile_options(usb2n64_adapter PRIVATE -Wall -Wextra)

target_link_libraries(usb2n64_adapter PUBLIC pico_stdlib pico_multicore pico_bootrom hardware_pio hardware_dma hardware_flash hardware_watchdog tinyusb_host tinyusb_board)

pico_enable_stdio_usb(usb2n64_adapter 0)
pico_enable_stdio_uart(usb2n64_adapter 1)

pico_add_extra_outputs(usb2n64_adapter)
