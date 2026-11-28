cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME SmartCar)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    User/app.c
    User/motor.c
    User/infrared.c
    User/ultrasonic.c
    User/tracking.c
    User/target.c
    User/debug.c
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    User
)

option(SMARTCAR_MOTOR_INTERLOCK_VERIFIED "已实测电机及异步制动联锁，允许正常行驶" OFF)
option(SMARTCAR_ENABLE_BENCH_MOTOR_TEST "允许受限架空电机测试" OFF)
option(SMARTCAR_OPTICAL_MODULE_VERIFIED "已确认课程指示激光功率与封闭光路" OFF)

if(SMARTCAR_OPTICAL_MODULE_VERIFIED AND NOT SMARTCAR_MOTOR_INTERLOCK_VERIFIED)
    message(FATAL_ERROR "Optical authorization also requires motor interlock verification")
endif()

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    SMARTCAR_MOTOR_INTERLOCK_VERIFIED=$<BOOL:${SMARTCAR_MOTOR_INTERLOCK_VERIFIED}>
    SMARTCAR_ENABLE_BENCH_MOTOR_TEST=$<BOOL:${SMARTCAR_ENABLE_BENCH_MOTOR_TEST}>
    SMARTCAR_OPTICAL_MODULE_VERIFIED=$<BOOL:${SMARTCAR_OPTICAL_MODULE_VERIFIED}>
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    m
)

set_source_files_properties(User/app.c User/motor.c User/infrared.c User/ultrasonic.c
    User/tracking.c User/target.c User/debug.c
    PROPERTIES COMPILE_OPTIONS "-Wall;-Wextra;-Wformat=2;-Wshadow;-Wdouble-promotion")
