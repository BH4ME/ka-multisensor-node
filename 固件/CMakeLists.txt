cmake_minimum_required(VERSION 3.20)
project(sensor_node_firmware C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)

add_library(bmp5_vendor STATIC
    vendor/bmp5/bmp5.c
)
target_include_directories(bmp5_vendor PUBLIC vendor/bmp5)
target_compile_definitions(bmp5_vendor PUBLIC BMP5_USE_FIXED_POINT)

set(SENSOR_NODE_CORE_SOURCES
    src/bmp585.c
    src/node_config.c
    src/node_crypto.c
    src/node_chirpstack_telemetry.c
    src/node_lorawan_fragment.c
    src/node_protocol.c
    src/debug_service.c
    src/power_manager.c
    src/node_app.c
    src/ws302_modbus.c
    src/sps30.c
    src/sdp33.c
    src/gas_module.c
    src/bq25798.c
    src/max17205.c
    src/ina3221.c
    src/sht40.c
    src/rak3172_at.c
    src/rak3172_lorawan.c
    src/nor_flash.c
    src/internal_flash.c
    src/mx25r6435.c
    src/board_port_stub.c
)

add_library(sensor_node_core STATIC ${SENSOR_NODE_CORE_SOURCES})
target_include_directories(sensor_node_core PUBLIC include)
target_link_libraries(sensor_node_core PUBLIC bmp5_vendor)

if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(sensor_node_core PRIVATE -Wall -Wextra -Wpedantic -Wshadow)
endif()

option(NODE_BUILD_TESTS "Build firmware core tests" ON)
if(NODE_BUILD_TESTS)
    enable_testing()
    add_executable(sensor_node_ina3221_tests tests/test_ina3221.c)
    target_link_libraries(sensor_node_ina3221_tests PRIVATE sensor_node_core)
    add_test(NAME sensor_node_ina3221_tests COMMAND sensor_node_ina3221_tests)

    add_executable(sensor_node_core_tests tests/test_core.c)
    target_link_libraries(sensor_node_core_tests PRIVATE sensor_node_core)
    if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(sensor_node_core_tests PRIVATE -Wall -Wextra -Wpedantic -Wshadow)
    endif()
    add_test(NAME sensor_node_core_tests COMMAND sensor_node_core_tests)

    add_executable(sensor_node_ws302_tests tests/test_ws302.c)
    target_link_libraries(sensor_node_ws302_tests PRIVATE sensor_node_core)
    if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(sensor_node_ws302_tests PRIVATE -Wall -Wextra -Wpedantic -Wshadow)
    endif()
    add_test(NAME sensor_node_ws302_tests COMMAND sensor_node_ws302_tests)

    add_executable(sensor_node_gas_tests tests/test_gas_module.c)
    target_link_libraries(sensor_node_gas_tests PRIVATE sensor_node_core)
    if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(sensor_node_gas_tests PRIVATE -Wall -Wextra -Wpedantic -Wshadow)
    endif()
    add_test(NAME sensor_node_gas_tests COMMAND sensor_node_gas_tests)

    add_executable(sensor_node_bq25798_tests tests/test_bq25798.c)
    target_link_libraries(sensor_node_bq25798_tests PRIVATE sensor_node_core)
    if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(sensor_node_bq25798_tests PRIVATE -Wall -Wextra -Wpedantic -Wshadow)
    endif()
    add_test(NAME sensor_node_bq25798_tests COMMAND sensor_node_bq25798_tests)

    add_executable(sensor_node_max17205_tests tests/test_max17205.c)
    target_link_libraries(sensor_node_max17205_tests PRIVATE sensor_node_core)
    if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(sensor_node_max17205_tests PRIVATE
            -Wall -Wextra -Wpedantic -Wshadow)
    endif()
    add_test(NAME sensor_node_max17205_tests COMMAND sensor_node_max17205_tests)

    add_executable(sensor_node_schematic_contract_tests
        tests/test_schematic_contract.c
    )
    target_link_libraries(sensor_node_schematic_contract_tests
        PRIVATE sensor_node_core
    )
    if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(sensor_node_schematic_contract_tests
            PRIVATE -Wall -Wextra -Wpedantic -Wshadow
        )
    endif()
    add_test(NAME sensor_node_schematic_contract_tests
        COMMAND sensor_node_schematic_contract_tests
    )

    add_executable(sensor_node_power_manager_tests
        tests/test_power_manager.c
    )
    target_link_libraries(sensor_node_power_manager_tests
        PRIVATE sensor_node_core
    )
    if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(sensor_node_power_manager_tests PRIVATE
            -Wall -Wextra -Wpedantic -Wshadow
        )
    endif()
    add_test(NAME sensor_node_power_manager_tests
        COMMAND sensor_node_power_manager_tests
    )

    add_executable(sensor_node_sps30_tests tests/test_sps30.c)
    target_link_libraries(sensor_node_sps30_tests PRIVATE sensor_node_core)
    if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(sensor_node_sps30_tests PRIVATE
            -Wall -Wextra -Wpedantic -Wshadow
        )
    endif()
    add_test(NAME sensor_node_sps30_tests COMMAND sensor_node_sps30_tests)

    add_executable(sensor_node_sdp33_tests tests/test_sdp33.c)
    target_link_libraries(sensor_node_sdp33_tests PRIVATE sensor_node_core)
    if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(sensor_node_sdp33_tests PRIVATE
            -Wall -Wextra -Wpedantic -Wshadow
        )
    endif()
    add_test(NAME sensor_node_sdp33_tests COMMAND sensor_node_sdp33_tests)

    add_executable(sensor_node_sht40_tests tests/test_sht40.c)
    target_link_libraries(sensor_node_sht40_tests PRIVATE sensor_node_core)
    if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(sensor_node_sht40_tests PRIVATE
            -Wall -Wextra -Wpedantic -Wshadow
        )
    endif()
    add_test(NAME sensor_node_sht40_tests COMMAND sensor_node_sht40_tests)

    add_executable(sensor_node_rak3172_tests tests/test_rak3172_at.c)
    target_link_libraries(sensor_node_rak3172_tests PRIVATE sensor_node_core)
    if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(sensor_node_rak3172_tests PRIVATE
            -Wall -Wextra -Wpedantic -Wshadow
        )
    endif()
    add_test(NAME sensor_node_rak3172_tests COMMAND sensor_node_rak3172_tests)

    add_executable(sensor_node_rak3172_lorawan_tests
        tests/test_rak3172_lorawan.c
    )
    target_link_libraries(sensor_node_rak3172_lorawan_tests
        PRIVATE sensor_node_core
    )
    if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(sensor_node_rak3172_lorawan_tests PRIVATE
            -Wall -Wextra -Wpedantic -Wshadow
        )
    endif()
    add_test(NAME sensor_node_rak3172_lorawan_tests
        COMMAND sensor_node_rak3172_lorawan_tests
    )

    add_executable(sensor_node_lorawan_fragment_tests
        tests/test_node_lorawan_fragment.c
    )
    target_link_libraries(sensor_node_lorawan_fragment_tests
        PRIVATE sensor_node_core
    )
    if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(sensor_node_lorawan_fragment_tests PRIVATE
            -Wall -Wextra -Wpedantic -Wshadow
        )
    endif()
    add_test(NAME sensor_node_lorawan_fragment_tests
        COMMAND sensor_node_lorawan_fragment_tests
    )

    add_executable(sensor_node_chirpstack_telemetry_tests
        tests/test_chirpstack_telemetry.c
    )
    target_link_libraries(sensor_node_chirpstack_telemetry_tests
        PRIVATE sensor_node_core
    )
    if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(sensor_node_chirpstack_telemetry_tests PRIVATE
            -Wall -Wextra -Wpedantic -Wshadow
        )
    endif()
    add_test(NAME sensor_node_chirpstack_telemetry_tests
        COMMAND sensor_node_chirpstack_telemetry_tests
    )

    add_executable(sensor_node_hal_port_abi_tests
        tests/test_hal_port_abi.c
    )
    target_include_directories(sensor_node_hal_port_abi_tests
        PRIVATE include
    )
    if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(sensor_node_hal_port_abi_tests PRIVATE
            -Wall -Wextra -Wpedantic -Wshadow
        )
    endif()
    add_test(NAME sensor_node_hal_port_abi_tests
        COMMAND sensor_node_hal_port_abi_tests
    )

    add_executable(sensor_node_stm32u073_board_tests
        tests/test_stm32u073_board.c
        tests/stm32_hal_mock/stm32_hal_mock.c
        board/stm32u073/stm32u073_board.c
    )
    target_include_directories(sensor_node_stm32u073_board_tests
        PRIVATE
            tests/stm32_hal_mock
            include
            board/stm32u073
    )
    target_link_libraries(sensor_node_stm32u073_board_tests
        PRIVATE sensor_node_core
    )
    if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(sensor_node_stm32u073_board_tests PRIVATE
            -Wall -Wextra -Wpedantic -Wshadow
        )
    endif()
    add_test(NAME sensor_node_stm32u073_board_tests
        COMMAND sensor_node_stm32u073_board_tests
    )

    add_library(sensor_node_core_skip_thp STATIC
        ${SENSOR_NODE_CORE_SOURCES}
    )
    target_include_directories(sensor_node_core_skip_thp PUBLIC include)
    target_link_libraries(sensor_node_core_skip_thp PUBLIC bmp5_vendor)
    target_compile_definitions(sensor_node_core_skip_thp PRIVATE
        NODE_DIAGNOSTIC_SKIP_THP_WINDOW
        NODE_DIAGNOSTIC_DISABLE_LORAWAN
        NODE_DIAGNOSTIC_ONLY_MODULE=NODE_MODULE_WS302
    )
    if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(sensor_node_core_skip_thp PRIVATE
            -Wall -Wextra -Wpedantic -Wshadow
        )
    endif()

    add_executable(sensor_node_skip_thp_tests
        tests/test_diagnostic_skip_thp.c
    )
    target_link_libraries(sensor_node_skip_thp_tests PRIVATE
        sensor_node_core_skip_thp
    )
    if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(sensor_node_skip_thp_tests PRIVATE
            -Wall -Wextra -Wpedantic -Wshadow
        )
    endif()
    add_test(NAME sensor_node_skip_thp_tests
        COMMAND sensor_node_skip_thp_tests
    )

    # Test setup and checks use assert(), including in optimized test builds.
    get_property(_node_test_targets DIRECTORY PROPERTY TESTS)
    foreach(_node_test_target IN LISTS _node_test_targets)
        if(MSVC)
            target_compile_options(${_node_test_target} PRIVATE /UNDEBUG)
        elseif(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
            target_compile_options(${_node_test_target} PRIVATE -UNDEBUG)
        endif()
    endforeach()
endif()

add_executable(sensor_node_app src/main.c)
target_link_libraries(sensor_node_app PRIVATE sensor_node_core)

# Replace board_port_stub.c and this target with the CubeMX-generated STM32 target. 
