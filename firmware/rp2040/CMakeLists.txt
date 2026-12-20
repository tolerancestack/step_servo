cmake_minimum_required(VERSION 3.13)

# Pico SDK: uses $PICO_SDK_PATH, else the VS Code Pico extension install.
if(NOT DEFINED ENV{PICO_SDK_PATH} OR NOT EXISTS "$ENV{PICO_SDK_PATH}/pico_sdk_init.cmake")
    set(ENV{PICO_SDK_PATH} "$ENV{HOME}/.pico-sdk/sdk/2.1.1")
endif()
if(NOT DEFINED PICO_TOOLCHAIN_PATH AND EXISTS "$ENV{HOME}/.pico-sdk/toolchain/14_2_Rel1")
    set(PICO_TOOLCHAIN_PATH "$ENV{HOME}/.pico-sdk/toolchain/14_2_Rel1")
endif()
if(EXISTS "$ENV{HOME}/.pico-sdk/tools/2.1.1/pioasm")
    set(pioasm_DIR "$ENV{HOME}/.pico-sdk/tools/2.1.1/pioasm")
endif()
if(EXISTS "$ENV{HOME}/.pico-sdk/picotool/2.1.1/picotool")
    set(picotool_DIR "$ENV{HOME}/.pico-sdk/picotool/2.1.1/picotool")
endif()

set(PICO_BOARD pico CACHE STRING "Board")   # W25Q16 (2 MB), 12 MHz crystal: Pico-compatible
include($ENV{PICO_SDK_PATH}/external/pico_sdk_import.cmake)

project(step_servo C CXX ASM)
set(CMAKE_C_STANDARD 11)
pico_sdk_init()

set(CORE ${CMAKE_CURRENT_LIST_DIR}/../core)

add_executable(step_servo
    main.c bus.c usb.c drv.c enc.c stepgen.c nv_flash.c
    ${CORE}/sts_protocol.c ${CORE}/control_table.c ${CORE}/dispatch.c
    ${CORE}/mt6701.c ${CORE}/tmc2209.c ${CORE}/servo_units.c
    ${CORE}/nvstore.c ${CORE}/motion.c ${CORE}/torque_test.c ${CORE}/servo.c
)
target_include_directories(step_servo PRIVATE
    ${CMAKE_CURRENT_LIST_DIR} ${CORE} ${CMAKE_CURRENT_LIST_DIR}/..)
target_compile_options(step_servo PRIVATE -Wall -Wextra -Werror -Wno-unused-parameter)
# W25Q16JV = 2 MB; the last two sectors hold the EEPROM records.
target_compile_definitions(step_servo PRIVATE
    PICO_FLASH_SIZE_BYTES=2097152
    # servo_tick + the torque-test mode (core/torque_test.c) nest ~0.6 KB of locals plus
    # libm soft-float; the 2 KB default core-1 stack is too tight for that.
    PICO_CORE1_STACK_SIZE=0x1000
    # Never let a USB terminal that isn't reading stall core0 (the bus core).
    # Default is 500 ms per blocked write; this is how the MicroPython bench hung.
    PICO_STDIO_USB_STDOUT_TIMEOUT_US=2000
    # RP2040-E5 workaround (off by default in SDK 2.1.1). Bus-powered boot followed by a
    # later USB plug-in never enumerated (bench 2026-11-07); see also usb.c reconnect.
    PICO_RP2040_USB_DEVICE_ENUMERATION_FIX=1)

pico_generate_pio_header(step_servo ${CMAKE_CURRENT_LIST_DIR}/step_servo.pio)

target_link_libraries(step_servo
    pico_stdlib pico_multicore pico_flash pico_unique_id tinyusb_device
    hardware_pio hardware_spi hardware_uart hardware_adc hardware_flash hardware_watchdog hardware_sync)

pico_enable_stdio_usb(step_servo 1)
pico_enable_stdio_uart(step_servo 0)     # UART0 is the Feetech bus
pico_add_extra_outputs(step_servo)
