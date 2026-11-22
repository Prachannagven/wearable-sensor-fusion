cmake_minimum_required(VERSION 3.16)
project(wearable_host_tests C)
enable_testing()
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)
add_library(wearable_host
    ../Src/algorithms/filters.c ../Src/algorithms/step_detection.c
    ../Src/algorithms/altitude.c ../Src/algorithms/activity_fsm.c
    ../Src/algorithms/fall_fsm.c ../Src/algorithms/orientation.c
    ../Src/algorithms/feature_extraction.c ../Src/algorithms/heart_rate.c
    ../Src/app/scheduler.c ../Src/app/telemetry.c ../Src/app/state_manager.c
    ../Src/sensor-drivers/neo6m.c ../Src/sensor-drivers/bmp280.c)
target_include_directories(wearable_host PUBLIC ../Inc)
if(NOT MSVC)
    target_link_libraries(wearable_host PUBLIC m)
    target_compile_options(wearable_host PUBLIC -Wall -Wextra -Werror -UNDEBUG)
else()
    target_compile_options(wearable_host PUBLIC /UNDEBUG)
endif()
foreach(name filters step_detection altitude activity_fsm fall_fsm integration)
    add_executable(test_${name} test_${name}.c)
    target_link_libraries(test_${name} PRIVATE wearable_host)
    add_test(NAME ${name} COMMAND test_${name})
endforeach()
