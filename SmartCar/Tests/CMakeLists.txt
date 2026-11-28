cmake_minimum_required(VERSION 3.22)
project(SmartCarHostTests LANGUAGES C)
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
enable_testing()

foreach(variant IN ITEMS locked verified)
    add_executable(test_${variant} test_smartcar.c mock/mock_hal.c
        ../User/app.c ../User/motor.c ../User/infrared.c ../User/ultrasonic.c
        ../User/tracking.c ../User/target.c ../User/debug.c)
    target_include_directories(test_${variant} PRIVATE mock ../User)
    if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(test_${variant} PRIVATE -Wall -Wextra -Wformat=2 -Werror -UNDEBUG)
        target_link_libraries(test_${variant} PRIVATE m)
    elseif(MSVC)
        target_compile_options(test_${variant} PRIVATE /UNDEBUG /utf-8)
    endif()
endforeach()

target_compile_definitions(test_verified PRIVATE
    SMARTCAR_MOTOR_INTERLOCK_VERIFIED=1 SMARTCAR_OPTICAL_MODULE_VERIFIED=1)
add_test(NAME 默认输出锁定 COMMAND test_locked locked)
foreach(scenario IN ITEMS infrared tracking encoder ranging parking debug serial target_geometry target_failures target_mission signal_timing)
    add_test(NAME ${scenario} COMMAND test_verified ${scenario})
endforeach()
