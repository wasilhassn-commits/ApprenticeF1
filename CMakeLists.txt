cmake_minimum_required(VERSION 3.16)
project(ApprenticeF1 C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

# FreeRTOS POSIX + SimPort lockstep
add_library(freertos_posix STATIC
    Sim/freertos_posix/croutine.c
    Sim/freertos_posix/event_groups.c
    Sim/freertos_posix/heap_3.c
    Sim/freertos_posix/list.c
    Sim/freertos_posix/port.c
    Sim/freertos_posix/queue.c
    Sim/freertos_posix/sim_idle_hook.c
    Sim/freertos_posix/stream_buffer.c
    Sim/freertos_posix/tasks.c
    Sim/freertos_posix/timers.c
    Sim/freertos_posix/utils/wait_for_event.c
)
target_include_directories(freertos_posix PUBLIC
    Sim/freertos_posix
    Sim/freertos_posix/include
    Sim/freertos_posix/cmsis
    Sim/freertos_posix/utils
    App/Inc
)
target_link_libraries(freertos_posix PUBLIC pthread)
target_compile_definitions(freertos_posix PUBLIC
    USE_SIL_MOCK
    _POSIX_C_SOURCE=200809L
    "traceISR_EXIT_TO_SCHEDULER()="
    "traceISR_EXIT()="
)

# simulator  protocol
add_library(sim_proto STATIC
    Sim/sim_proto.c
)
target_include_directories(sim_proto PUBLIC Sim)
target_compile_options(sim_proto PRIVATE -Wall -Wextra -Wshadow)
target_link_libraries(sim_proto PUBLIC m)
target_compile_definitions(sim_proto PRIVATE _POSIX_C_SOURCE=200809L)

# Mocks
add_library(sim_mocks STATIC
    Sim/Mocks/mock_cmsis.c
    Sim/Mocks/mock_hal.c
    Sim/Mocks/mock_gpio.c
    Sim/Mocks/mock_qei.c
    Sim/Mocks/mock_uart.c
)
target_include_directories(sim_mocks PUBLIC Sim/Mocks)
target_link_libraries(sim_mocks PUBLIC freertos_posix)
target_compile_options(sim_mocks PRIVATE -Wall -Wextra -g -O0)

# pure C modules
add_library(app_core STATIC
    App/Src/profiler.c
    App/Src/telemetry.c
    App/Src/cmd_parser.c
)
target_include_directories(app_core PUBLIC App/Inc)
target_link_libraries(app_core PUBLIC m)
target_compile_options(app_core PRIVATE -Wall -Wextra -Wshadow -g -O0)

# EMA module (isolated)
add_library(app_ema STATIC
    App/Modules/ema/ema.c
)
target_include_directories(app_ema PUBLIC App/Modules/ema)
target_link_libraries(app_ema PUBLIC m)
target_compile_options(app_ema PRIVATE -Wall -Wextra -Wshadow -Werror -g -O0)

# PID module
add_library(app_pid STATIC
    App/Modules/pid/pid.c
)
target_include_directories(app_pid PUBLIC App/Modules/pid)
target_link_libraries(app_pid PUBLIC m)
target_compile_options(app_pid PRIVATE -Wall -Wextra -Wshadow -Werror -g -O0)

# Encoder driver (isolated)
add_library(app_encoder STATIC
    App/Drivers/encoder/encoder.c
)
target_include_directories(app_encoder PUBLIC App/Drivers/encoder App/BSP)
target_link_libraries(app_encoder PRIVATE m)
target_include_directories(app_encoder PRIVATE Sim/Mocks)
target_compile_options(app_encoder PRIVATE -Wall -Wextra -Wshadow -Werror -g -O0)


# Apprentice application
add_library(app STATIC
    App/Src/app_main.c
)
target_include_directories(app PUBLIC App/Inc App/BSP)
target_link_libraries(app PUBLIC app_core app_ema app_pid app_encoder freertos_posix sim_mocks)
target_compile_options(app PRIVATE -Wall -Wextra -g -O0)

# driver stubs
add_library(sim_stubs STATIC
    Sim/Stubs/sim_gpio_ext.c
    Sim/Stubs/sim_servo.c
    Sim/Stubs/sim_motor.c
    Sim/Stubs/sim_uart_tx.c
    Sim/Stubs/sim_uart_rx.c
)
target_include_directories(sim_stubs PUBLIC Sim/Stubs)
target_include_directories(sim_stubs PRIVATE App/Inc App/BSP Sim Sim/Mocks)
target_link_libraries(sim_stubs PUBLIC sim_mocks sim_proto freertos_posix)
target_compile_options(sim_stubs PRIVATE -Wall -Wextra -g -O0)

# Active plant wiring (swap this single line for future scenes/tasks)
set(SIM_PLANT_SRC Sim/Plants/plant_encoder.c CACHE FILEPATH "Selected sim plant source")

# Simulator executable
add_executable(sim_app
    Sim/sim_main.c
    Sim/sim_bridge.c
    Sim/Stubs/sim_qei.c
    tests/sim_plant_uart_stub.c
    ${SIM_PLANT_SRC}
)
target_include_directories(sim_app PRIVATE Sim Sim/Mocks Sim/Stubs App/Inc)
target_link_libraries(sim_app PRIVATE app sim_stubs sim_proto sim_mocks freertos_posix pthread m)
target_compile_options(sim_app PRIVATE -Wall -Wextra -g -O0)

# Host unit tests (ASan + UBSan enabled by default)
option(ENABLE_SANITIZERS "Enable ASan/UBSan on host unit tests" ON)
enable_testing()

add_executable(test_sim_proto tests/test_sim_proto.c)
target_link_libraries(test_sim_proto PRIVATE sim_proto)
target_compile_options(test_sim_proto PRIVATE -Wall -Wextra -Wshadow -g -O0)
if(ENABLE_SANITIZERS)
    target_compile_options(test_sim_proto PRIVATE -fsanitize=address,undefined)
    target_link_options(test_sim_proto PRIVATE -fsanitize=address,undefined)
endif()
add_test(NAME test_sim_proto COMMAND test_sim_proto)

add_executable(test_profiler tests/test_profiler.c)
target_link_libraries(test_profiler PRIVATE app_core)
target_compile_options(test_profiler PRIVATE -Wall -Wextra -Wshadow -g -O0)
if(ENABLE_SANITIZERS)
    target_compile_options(test_profiler PRIVATE -fsanitize=address,undefined)
    target_link_options(test_profiler PRIVATE -fsanitize=address,undefined)
endif()
add_test(NAME test_profiler COMMAND test_profiler)

add_executable(test_telemetry tests/test_telemetry.c)
target_link_libraries(test_telemetry PRIVATE app_core)
target_compile_options(test_telemetry PRIVATE -Wall -Wextra -Wshadow -g -O0)
if(ENABLE_SANITIZERS)
    target_compile_options(test_telemetry PRIVATE -fsanitize=address,undefined)
    target_link_options(test_telemetry PRIVATE -fsanitize=address,undefined)
endif()
add_test(NAME test_telemetry COMMAND test_telemetry)

add_executable(test_encoder tests/test_encoder.c tests/mock_qei_sync.c)
target_include_directories(test_encoder PRIVATE tests Sim/Mocks)
target_link_libraries(test_encoder PRIVATE app_encoder m)
target_compile_options(test_encoder PRIVATE -Wall -Wextra -Wshadow -g -O0)
if(ENABLE_SANITIZERS)
    target_compile_options(test_encoder PRIVATE -fsanitize=address,undefined -fno-omit-frame-pointer)
    target_link_options(test_encoder PRIVATE -fsanitize=address,undefined)
endif()
add_test(NAME test_encoder COMMAND test_encoder)

add_executable(test_ema tests/test_ema.c)
target_include_directories(test_ema PRIVATE tests Sim/Mocks)
target_link_libraries(test_ema PRIVATE app_ema m)
target_compile_options(test_ema PRIVATE -Wall -Wextra -Wshadow -g -O0)
if(ENABLE_SANITIZERS)
    target_compile_options(test_ema PRIVATE -fsanitize=address,undefined -fno-omit-frame-pointer)
    target_link_options(test_ema PRIVATE -fsanitize=address,undefined)
endif()
add_test(NAME test_ema COMMAND test_ema)

add_executable(test_pid tests/test_pid.c)
target_link_libraries(test_pid PRIVATE app_pid)
target_compile_options(test_pid PRIVATE -Wall -Wextra -Wshadow -g -O0)
if(ENABLE_SANITIZERS)
    target_compile_options(test_pid PRIVATE -fsanitize=address,undefined -fno-omit-frame-pointer)
    target_link_options(test_pid PRIVATE -fsanitize=address,undefined)
endif()
add_test(NAME test_pid COMMAND test_pid)
add_executable(test_cmd_parser tests/test_cmd_parser.c)
target_link_libraries(test_cmd_parser PRIVATE app_core)
target_compile_options(test_cmd_parser PRIVATE -Wall -Wextra -Wshadow -g -O0)
if(ENABLE_SANITIZERS)
    target_compile_options(test_cmd_parser PRIVATE -fsanitize=address,undefined)
    target_link_options(test_cmd_parser PRIVATE -fsanitize=address,undefined)
endif()
add_test(NAME test_cmd_parser COMMAND test_cmd_parser)