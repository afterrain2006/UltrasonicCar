cmake_minimum_required(VERSION 3.22)
project(SmartCarHostTests LANGUAGES C)
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
enable_testing()

add_executable(test_smartcar test_smartcar.c mock/mock_hal.c
    ../User/app.c ../User/motor.c ../User/infrared.c ../User/ultrasonic.c
    ../User/tracking.c ../User/speed_control.c ../User/target.c)
target_include_directories(test_smartcar PRIVATE mock ../User)
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(test_smartcar PRIVATE -Wall -Wextra -Wformat=2 -Werror -UNDEBUG)
    target_link_libraries(test_smartcar PRIVATE m)
elseif(MSVC)
    target_compile_options(test_smartcar PRIVATE /UNDEBUG /utf-8)
endif()

foreach(scenario IN ITEMS startup infrared tracking encoder motor_pwm motor_brake_modes ranging parking
        tracking_without_ultrasonic_stop encoder_progress_timeout
        speed_tracking speed_control speed_brake_dynamic speed_brake_reverse speed_application
        tracking_rejects_all_black straight_speed_application step_test_application
        default_speed_application calibration calibration_abort
        target_geometry target_failures target_mission optical_interlock full_probe signal_timing)
    add_test(NAME ${scenario} COMMAND test_smartcar ${scenario})
endforeach()
