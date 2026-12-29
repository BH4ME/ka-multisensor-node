cmake_minimum_required(VERSION 3.20)

if(NOT DEFINED CMAKE_TOOLCHAIN_FILE OR CMAKE_TOOLCHAIN_FILE STREQUAL "")
    message(FATAL_ERROR
        "Configure this directory with "
        "-DCMAKE_TOOLCHAIN_FILE=../arm/toolchain-arm-none-eabi.cmake")
endif()

project(stm32u073_cubemx_sensor_node C ASM)

get_filename_component(_firmware_root "${CMAKE_CURRENT_LIST_DIR}/../../.." ABSOLUTE)
get_filename_component(_board_dir "${CMAKE_CURRENT_LIST_DIR}/.." ABSOLUTE)

set(_board_version_file "${_firmware_root}/BOARD_VERSION")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${_board_version_file}")
file(READ "${_board_version_file}" _board_version)
string(STRIP "${_board_version}" _board_version)

set(_release_version_file "${_firmware_root}/VERSION")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${_release_version_file}")
file(READ "${_release_version_file}" _release_version)
string(STRIP "${_release_version}" _release_version)

set(_hal_dir "${CMAKE_CURRENT_LIST_DIR}/Drivers/STM32U0xx_HAL_Driver")
set(_cmsis_core "${CMAKE_CURRENT_LIST_DIR}/Drivers/CMSIS/Core/Include")
set(_cmsis_device "${CMAKE_CURRENT_LIST_DIR}/Drivers/CMSIS/Device/ST/STM32U0xx/Include")
set(_firmware_include "${_firmware_root}/include")
set(_bmp5_include "${_firmware_root}/vendor/bmp5")

set(_hal_sources
    "${_hal_dir}/Src/stm32u0xx_hal.c"
    "${_hal_dir}/Src/stm32u0xx_hal_cortex.c"
    "${_hal_dir}/Src/stm32u0xx_hal_dma.c"
    "${_hal_dir}/Src/stm32u0xx_hal_dma_ex.c"
    "${_hal_dir}/Src/stm32u0xx_hal_flash.c"
    "${_hal_dir}/Src/stm32u0xx_hal_flash_ex.c"
    "${_hal_dir}/Src/stm32u0xx_hal_gpio.c"
    "${_hal_dir}/Src/stm32u0xx_hal_i2c.c"
    "${_hal_dir}/Src/stm32u0xx_hal_i2c_ex.c"
    "${_hal_dir}/Src/stm32u0xx_hal_lptim.c"
    "${_hal_dir}/Src/stm32u0xx_hal_pcd.c"
    "${_hal_dir}/Src/stm32u0xx_hal_pcd_ex.c"
    "${_hal_dir}/Src/stm32u0xx_hal_pwr.c"
    "${_hal_dir}/Src/stm32u0xx_hal_pwr_ex.c"
    "${_hal_dir}/Src/stm32u0xx_hal_rcc.c"
    "${_hal_dir}/Src/stm32u0xx_hal_rcc_ex.c"
    "${_hal_dir}/Src/stm32u0xx_hal_spi.c"
    "${_hal_dir}/Src/stm32u0xx_hal_spi_ex.c"
    "${_hal_dir}/Src/stm32u0xx_hal_uart.c"
    "${_hal_dir}/Src/stm32u0xx_hal_uart_ex.c"
    "${_hal_dir}/Src/stm32u0xx_ll_usb.c"
)

set(_firmware_sources
    "${_firmware_root}/vendor/bmp5/bmp5.c"
    "${_firmware_root}/src/bmp585.c"
    "${_firmware_root}/src/bq25798.c"
    "${_firmware_root}/src/max17205.c"
    "${_firmware_root}/src/ina3221.c"
    "${_firmware_root}/src/debug_service.c"
    "${_firmware_root}/src/gas_module.c"
    "${_firmware_root}/src/internal_flash.c"
    "${_firmware_root}/src/mx25r6435.c"
    "${_firmware_root}/src/node_app.c"
    "${_firmware_root}/src/node_config.c"
    "${_firmware_root}/src/node_crypto.c"
    "${_firmware_root}/src/node_chirpstack_telemetry.c"
    "${_firmware_root}/src/node_lorawan_fragment.c"
    "${_firmware_root}/src/node_protocol.c"
    "${_firmware_root}/src/nor_flash.c"
    "${_firmware_root}/src/power_manager.c"
    "${_firmware_root}/src/rak3172_at.c"
    "${_firmware_root}/src/rak3172_lorawan.c"
    "${_firmware_root}/src/sdp33.c"
    "${_firmware_root}/src/sps30.c"
    "${_firmware_root}/src/sht40.c"
    "${_firmware_root}/src/ws302_modbus.c"
)

add_executable(stm32u073_cubemx_sensor_node.elf
    "${CMAKE_CURRENT_LIST_DIR}/Core/Startup/startup_stm32u073xx.s"
    "${CMAKE_CURRENT_LIST_DIR}/Core/Src/system_stm32u0xx.c"
    "${CMAKE_CURRENT_LIST_DIR}/Core/Src/main.c"
    "${CMAKE_CURRENT_LIST_DIR}/Core/Src/stm32u0xx_hal_msp.c"
    "${CMAKE_CURRENT_LIST_DIR}/Core/Src/stm32u0xx_it.c"
    "${CMAKE_CURRENT_LIST_DIR}/Core/Src/stm32u073_board_bindings.c"
    "${CMAKE_CURRENT_LIST_DIR}/Core/Src/stm32u073_peripherals.c"
    "${CMAKE_CURRENT_LIST_DIR}/Core/Src/stm32u073_storage.c"
    "${CMAKE_CURRENT_LIST_DIR}/Core/Src/stm32u073_usb_cdc_debug.c"
    ${_hal_sources}
    ${_firmware_sources}
    "${_board_dir}/stm32u073_board.c"
    "${_board_dir}/stm32u073_node_runtime.c"
    "${_board_dir}/stm32u073_lptim1_stop.c"
)

target_compile_features(stm32u073_cubemx_sensor_node.elf PRIVATE c_std_11)
target_compile_definitions(stm32u073_cubemx_sensor_node.elf PRIVATE
    STM32U073xx
    USE_HAL_DRIVER
    NODE_RELEASE_VERSION="${_release_version}"
    NODE_BOARD_VERSION="${_board_version}"
    STM32U073_ENABLE_USB_CDC_DEBUG)
option(NODE_DIAGNOSTIC_SKIP_BOOT_PROBE
    "Disable boot probing for isolated module diagnostics"
    OFF)
option(NODE_DIAGNOSTIC_DISABLE_LORAWAN
    "Disable LoRaWAN transactions for isolated module diagnostics"
    OFF)
option(NODE_DIAGNOSTIC_SKIP_THP_WINDOW
    "Skip the environmental window for isolated module diagnostics"
    OFF)
set(NODE_DIAGNOSTIC_ONLY_MODULE "" CACHE STRING
    "Optional node module id for one-module hardware diagnostics")
if(NODE_DIAGNOSTIC_SKIP_BOOT_PROBE)
    target_compile_definitions(stm32u073_cubemx_sensor_node.elf PRIVATE
        NODE_DIAGNOSTIC_SKIP_BOOT_PROBE)
endif()
if(NODE_DIAGNOSTIC_DISABLE_LORAWAN)
    target_compile_definitions(stm32u073_cubemx_sensor_node.elf PRIVATE
        NODE_DIAGNOSTIC_DISABLE_LORAWAN)
endif()
if(NODE_DIAGNOSTIC_SKIP_THP_WINDOW)
    target_compile_definitions(stm32u073_cubemx_sensor_node.elf PRIVATE
        NODE_DIAGNOSTIC_SKIP_THP_WINDOW)
endif()
if(NOT NODE_DIAGNOSTIC_ONLY_MODULE STREQUAL "")
    target_compile_definitions(stm32u073_cubemx_sensor_node.elf PRIVATE
        NODE_DIAGNOSTIC_ONLY_MODULE=${NODE_DIAGNOSTIC_ONLY_MODULE}
        NODE_DIAGNOSTIC_SKIP_BOOT_PROBE
        NODE_DIAGNOSTIC_DISABLE_LORAWAN)
    # Module 0 is the always-on environmental path. Keep its THP window so a
    # BMP585/SHT40-only image can validate the actual telemetry path. Switched
    # sensor diagnostics remain THP-free to keep their power-domain gate
    # isolated.
    if(NOT NODE_DIAGNOSTIC_ONLY_MODULE STREQUAL "0")
        target_compile_definitions(stm32u073_cubemx_sensor_node.elf PRIVATE
            NODE_DIAGNOSTIC_SKIP_THP_WINDOW)
    endif()
endif()
target_include_directories(stm32u073_cubemx_sensor_node.elf PRIVATE
    "${CMAKE_CURRENT_LIST_DIR}/Core/Inc"
    "${_hal_dir}/Inc"
    "${_cmsis_device}"
    "${_cmsis_core}"
    "${_firmware_include}"
    "${_bmp5_include}"
    "${_board_dir}")
target_compile_options(stm32u073_cubemx_sensor_node.elf PRIVATE
    -mcpu=cortex-m0plus
    -mthumb
    -Os
    -ffunction-sections
    -fdata-sections
    -fno-common
    -Wall
    -Wextra
    -Wpedantic
    -Wshadow)
target_link_options(stm32u073_cubemx_sensor_node.elf PRIVATE
    -mcpu=cortex-m0plus
    -mthumb
    "LINKER:-T,${CMAKE_CURRENT_LIST_DIR}/STM32U073CBT6_sensor_node.ld"
    "LINKER:-Map,${CMAKE_CURRENT_BINARY_DIR}/stm32u073_cubemx_sensor_node.map"
    "LINKER:--gc-sections"
    "LINKER:--print-memory-usage"
    --specs=nano.specs
    --specs=nosys.specs)
set_property(TARGET stm32u073_cubemx_sensor_node.elf APPEND PROPERTY
    LINK_DEPENDS "${CMAKE_CURRENT_LIST_DIR}/STM32U073CBT6_sensor_node.ld")

get_filename_component(_arm_bin_dir "${CMAKE_C_COMPILER}" DIRECTORY)
find_program(_arm_objcopy
    NAMES arm-none-eabi-objcopy arm-none-eabi-objcopy.exe
    HINTS "${_arm_bin_dir}"
    NO_DEFAULT_PATH)
find_program(_arm_size
    NAMES arm-none-eabi-size arm-none-eabi-size.exe
    HINTS "${_arm_bin_dir}"
    NO_DEFAULT_PATH)
if(NOT _arm_objcopy OR NOT _arm_size)
    message(FATAL_ERROR "arm-none-eabi-objcopy and size are required")
endif()

add_custom_command(TARGET stm32u073_cubemx_sensor_node.elf POST_BUILD
    COMMAND "${_arm_size}" "$<TARGET_FILE:stm32u073_cubemx_sensor_node.elf>"
    COMMAND "${_arm_objcopy}" -O ihex
        "$<TARGET_FILE:stm32u073_cubemx_sensor_node.elf>"
        "${CMAKE_CURRENT_BINARY_DIR}/stm32u073_cubemx_sensor_node.hex"
    COMMAND "${_arm_objcopy}" -O binary
        "$<TARGET_FILE:stm32u073_cubemx_sensor_node.elf>"
        "${CMAKE_CURRENT_BINARY_DIR}/stm32u073_cubemx_sensor_node.bin"
    VERBATIM)
