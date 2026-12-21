cmake_minimum_required(VERSION 3.13)

if(NOT DEFINED PICO_SDK_PATH AND DEFINED ENV{PICO_SDK_PATH})
    set(PICO_SDK_PATH "$ENV{PICO_SDK_PATH}")
endif()
if(NOT PICO_SDK_PATH)
    message(FATAL_ERROR "Set PICO_SDK_PATH to a Raspberry Pi Pico SDK checkout")
endif()

include("${PICO_SDK_PATH}/external/pico_sdk_import.cmake")

project(adxl355_native C CXX ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

pico_sdk_init()

add_executable(adxl355_native
    main.c
    usb_descriptors.c
)

target_include_directories(adxl355_native PRIVATE
    "${CMAKE_CURRENT_LIST_DIR}"
)

target_compile_options(adxl355_native PRIVATE
    -Wall
    -Wextra
)

target_link_libraries(adxl355_native PRIVATE
    pico_stdlib
    pico_unique_id
    hardware_spi
    hardware_dma
    tinyusb_device
)

pico_enable_stdio_uart(adxl355_native 0)
pico_enable_stdio_usb(adxl355_native 0)
pico_add_extra_outputs(adxl355_native)
