# Generated Cmake Pico project file

cmake_minimum_required(VERSION 3.13)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Initialise pico_sdk from installed location
# (note this can come from environment, CMake cache etc)

# == DO NOT EDIT THE FOLLOWING LINES for the Raspberry Pi Pico VS Code Extension to work ==
if(WIN32)
    set(USERHOME $ENV{USERPROFILE})
else()
    set(USERHOME $ENV{HOME})
endif()
set(sdkVersion 2.3.1)
set(toolchainVersion 15_2_Rel1)
set(picotoolVersion 2.3.1)
set(picoVscode ${USERHOME}/.pico-sdk/cmake/pico-vscode.cmake)
if (EXISTS ${picoVscode})
    include(${picoVscode})
endif()
# ====================================================================================
set(PICO_BOARD pico2_w CACHE STRING "Board type")

# Pull in Raspberry Pi Pico SDK (must be before project)
include(pico_sdk_import.cmake)

project(wifi_LocalPositioning C CXX ASM)

# Initialise the Raspberry Pi Pico SDK
pico_sdk_init()

# ----------------------------------------------------------------------------
# FreeRTOS SMP (same kernel version and setup style as ZumoCAN)
#   Kernel source : FreeRTOS-Kernel/ (git submodule: raspberrypi/FreeRTOS-Kernel,
#                   which adds the RP2350 port the Pico 2 W needs)
#   Configuration : config/FreeRTOSConfig.h
#   Port / heap   : GCC RP2350_ARM_NTZ port, heap_4
# ----------------------------------------------------------------------------
set(FREERTOS_HEAP 4 CACHE STRING "")

include(
    FreeRTOS-Kernel/portable/ThirdParty/GCC/RP2350_ARM_NTZ/FreeRTOS_Kernel_import.cmake
)

add_library(freertos_config INTERFACE)
target_include_directories(freertos_config
    INTERFACE
        ${CMAKE_CURRENT_LIST_DIR}/config
)

# Add executable. Default name is the project name, version 0.1

add_executable(wifi_LocalPositioning
        wifi_LocalPositioning.c   # tasks "can" + "wifi" (core 0), main()
        mcp2515.c                 # CAN controller driver
        tone_detector.c           # task "tone" (core 1): microphone detection (from DSP_microphone)
        fir.c iir.c               # filters used by the detector
        freertos_hooks.c)         # stack overflow / out-of-heap hooks

pico_set_program_name(wifi_LocalPositioning "wifi_LocalPositioning")
pico_set_program_version(wifi_LocalPositioning "0.1")

# Modify the below lines to enable/disable output over UART/USB
pico_enable_stdio_uart(wifi_LocalPositioning 0)
pico_enable_stdio_usb(wifi_LocalPositioning 1)

# Add the standard library to the build
target_link_libraries(wifi_LocalPositioning
        pico_stdlib
        hardware_spi
        hardware_adc
        hardware_dma
        FreeRTOS-Kernel
        FreeRTOS-Kernel-Heap4)

# Add the standard include files to the build
target_include_directories(wifi_LocalPositioning PRIVATE
        ${CMAKE_CURRENT_LIST_DIR}
        ${CMAKE_CURRENT_LIST_DIR}/config     # FreeRTOSConfig.h
)

# Add any user requested libraries
target_link_libraries(wifi_LocalPositioning
        pico_cyw43_arch_lwip_sys_freertos   # Wi-Fi + lwIP running as FreeRTOS tasks
        )

pico_add_extra_outputs(wifi_LocalPositioning)

