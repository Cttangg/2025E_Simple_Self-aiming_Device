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
set(CMAKE_PROJECT_NAME stm32_Integrated_Track_Tracking_Car)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

option(MOTOR_SPIN_TEST "双轮反向串口采集测试版" OFF)
if(MOTOR_SPIN_TEST)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE MOTOR_SPIN_TEST=1)
    add_custom_command(TARGET ${CMAKE_PROJECT_NAME} POST_BUILD
        COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:${CMAKE_PROJECT_NAME}>
            $<TARGET_FILE_DIR:${CMAKE_PROJECT_NAME}>/${CMAKE_PROJECT_NAME}.bin
        VERBATIM)
endif()

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
    Core/Lib/can_bus/can_bus.c
    Core/Lib/can_bus/can_bus_port.c
    Core/Lib/uart.c
    Core/Lib/grayscale/grayscale.c
    Core/Lib/grayscale/grayscale_port.c
    Core/Lib/chassis/chassis.c
    Core/Lib/line_track/line_track.c
    Core/Lib/heading_hold/heading_hold.c
    Core/Lib/ac_test/ac_test.c
    Core/Lib/imu/icm45686.c
    Core/Lib/imu/imu_attitude.c
    Core/Lib/imu/icm45686_port.c
    Core/Lib/debug/debug_serial.c
    Core/Lib/display/display.c
    Core/Lib/task_app/task_app.c
    Core/Lib/task_app/questions.c
    Core/Lib/motor/motor.c
    Core/Lib/motor/motor_port.c
    Core/Lib/key/key.c
    Core/Lib/indicator/indicator.c
    Core/Lib/indicator/indicator_port.c
    Core/Lib/key/key_port.c
    Core/Lib/oled/oled.c
    Core/Lib/oled/oled_port.c
    Core/Lib/imu/vendor/ICM45686_SPI/ICM45686/inv_imu_driver.c
    Core/Lib/imu/vendor/ICM45686_SPI/ICM45686/inv_imu_transport.c
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
    Core/Lib
    Core/Lib/grayscale
    Core/Lib/chassis
    Core/Lib/line_track
    Core/Lib/heading_hold
    Core/Lib/ac_test
    Core/Lib/imu
    Core/Lib/oled
    Core/Lib/key
    Core/Lib/indicator
    Core/Lib/motor
    Core/Lib/debug
    Core/Lib/display
    Core/Lib/task_app
    Core/Lib/can_bus
    Core/Lib/imu/vendor/ICM45686_SPI/ICM45686
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx
    m

    # Add user defined libraries
)
