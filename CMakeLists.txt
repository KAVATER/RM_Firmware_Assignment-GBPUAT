cmake_minimum_required(VERSION 3.13)

project(rm_firmware C)

set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

add_compile_options(-Wall -Wextra -Werror)

add_executable(rm_firmware
    main.c
    src/app_rm_core.c
    src/sample_ring.c
    src/fault_det.c
    src/median_filter.c
    src/pt100.c
    src/alarm_sm.c
    src/modbus_ctx.c
    hal/hal_wsl_mock.c
)
target_include_directories(rm_firmware PRIVATE inc)

add_executable(run_tests
    test/test_main.c
    test/test_rm_core.c
    test/unity/unity.c
    src/app_rm_core.c
    src/sample_ring.c
    src/fault_det.c
    src/median_filter.c
    src/pt100.c
    src/alarm_sm.c
    src/modbus_ctx.c
    stretch/S1_partial_discharge/pd_proc.c
    hal/hal_wsl_mock.c
)
target_include_directories(run_tests PRIVATE inc test/unity stretch/S1_partial_discharge)

add_executable(pd_analyzer
    stretch/S1_partial_discharge/pd_cli.c
    stretch/S1_partial_discharge/pd_proc.c
)
target_include_directories(pd_analyzer PRIVATE inc stretch/S1_partial_discharge)

enable_testing()
add_test(NAME rm_core_tests COMMAND run_tests WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
