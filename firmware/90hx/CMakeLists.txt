cmake_minimum_required(VERSION 3.13)

# Build from firmware/90hx:
#   PICO_SDK_PATH=/path/to/pico-sdk cmake -S firmware/90hx -B build -G Ninja
#   ninja -C build
# Defaults to the local pwmvid_2350b board header (RP2350B, 16 MiB flash).
# Pass -DPICO_BOARD=... to override (e.g. pico2 for an RP2350A board).
if(NOT DEFINED PICO_SDK_PATH AND DEFINED ENV{PICO_SDK_PATH})
    set(PICO_SDK_PATH $ENV{PICO_SDK_PATH})
endif()
if(NOT DEFINED PICO_SDK_PATH)
    message(FATAL_ERROR "PICO_SDK_PATH is not set (pass -DPICO_SDK_PATH=... or export it)")
endif()

# Board selection must be resolved before pico_sdk_import.cmake: that include
# runs the SDK's pre-load step.  Default to the local RP2350B header.
set(PICO_BOARD_HEADER_DIRS ${CMAKE_CURRENT_LIST_DIR}/boards
    CACHE STRING "Pico board header directories" FORCE)
if(NOT DEFINED PICO_BOARD)
    set(PICO_BOARD pwmvid_2350b CACHE STRING "Pico board" FORCE)
endif()

include(${PICO_SDK_PATH}/external/pico_sdk_import.cmake)

project(pwmvid_90hx C CXX ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
pico_sdk_init()

add_executable(pwmvid pwmvid.c)
# Optional ADC pin override, e.g. -DPIN_NVVDD_ADC=43 when the board does not
# break out GP42.  Must be an ADC pin for the package (GP26-29 / GP40-47).
if(DEFINED PIN_NVVDD_ADC)
    target_compile_definitions(pwmvid PRIVATE PIN_NVVDD_ADC=${PIN_NVVDD_ADC})
    message(STATUS "ADC pin override: PIN_NVVDD_ADC=${PIN_NVVDD_ADC}")
endif()
# Second rail sense for the rail-edge trigger (default GP27 / GP43).
if(DEFINED PIN_MSVDD_ADC)
    target_compile_definitions(pwmvid PRIVATE PIN_MSVDD_ADC=${PIN_MSVDD_ADC})
    message(STATUS "ADC pin override: PIN_MSVDD_ADC=${PIN_MSVDD_ADC}")
endif()
# 1V8 FB injector polarity: 0 (default) = series diode or N-MOS driven high
# (active-high), 1 = high-side PNP/P-MOS (active-low).
set(FB_INJ_ACTIVE_LOW 0 CACHE STRING "FB injector active-low: 0=series diode/N-MOS (bench), 1=high-side PNP/P-MOS")
target_compile_definitions(pwmvid PRIVATE FB_INJ_ACTIVE_LOW=${FB_INJ_ACTIVE_LOW})
message(STATUS "FB injector active-low: ${FB_INJ_ACTIVE_LOW}")
# REFIN pull-down wiring: 0 (default) = the pin drives the gate of an N-MOS/NPN;
# 1 = no transistor, pin -> R_pd -> REFIN (pad interlocked: low or high-Z only).
set(FIX90_PD_DIRECT 0 CACHE STRING "REFIN pull-down: 0=gate of N-MOS/NPN, 1=direct GPIO through R_pd")
target_compile_definitions(pwmvid PRIVATE PD_DIRECT=${FIX90_PD_DIRECT})
message(STATUS "REFIN pull-down direct: ${FIX90_PD_DIRECT}")
target_link_libraries(pwmvid
    pico_stdlib
    hardware_pwm
    hardware_adc
    hardware_dma
    hardware_flash
    hardware_i2c
    hardware_sync
)

pico_enable_stdio_usb(pwmvid 1)
pico_enable_stdio_uart(pwmvid 0)
pico_add_extra_outputs(pwmvid)