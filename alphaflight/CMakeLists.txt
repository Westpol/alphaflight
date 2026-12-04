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

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME alphaflight)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME} LANGUAGES C CXX ASM)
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
    "devices/Src/gps.c"
    "devices/Src/lsm6dso.c"
    "devices/Src/bmp390.c"
    "devices/Src/status_led.c"
    "devices/Src/crossfire.c"
    "devices/Src/mmc5983ma.c"
    "devices/Src/power_measurement.c"
    "utils/Src/timer.c"
    "utils/Src/scheduler.c"
    "utils/Src/utils.c"
    "utils/Src/serial_passthrough.c"
    "peripherals/Src/servo.c"
    "peripherals/Src/spi.c"
    "peripherals/Src/sd.c"
    "peripherals/Src/usb.c"
    "peripherals/Src/dshot.c"
    "peripherals/Src/osd.c"
    "peripherals/Src/independent_watchdog.c"
    "other/Src/serial_parser.c"
    "other/Src/config.c"
    "other/Src/filesystem.c"
    "other/Src/logger.c"
    "other/Src/flight_control.c"
    "other/Src/mixer.c"
    "other/Src/flight_state.c"
    "other/Src/test.cpp"
    # Add user sources here
)

set_source_files_properties(
    devices/Src/gps.c
    devices/Src/lsm6dso.c
    devices/Src/bmp390.c
    devices/Src/status_led.c
    devices/Src/crossfire.c
    devices/Src/mmc5983ma.c
    devices/Src/power_measurement.c
    utils/Src/timer.c
    utils/Src/scheduler.c
    utils/Src/utils.c
    utils/Src/serial_passthrough.c
    peripherals/Src/servo.c
    peripherals/Src/spi.c
    peripherals/Src/sd.c
    peripherals/Src/usb.c
    peripherals/Src/dshot.c
    peripherals/Src/osd.c
    other/Src/serial_parser.c
    other/Src/config.c
    other/Src/filesystem.c
    other/Src/logger.c
    other/Src/flight_control.c
    other/Src/mixer.c
    other/Src/flight_state.c
    PROPERTIES LANGUAGE CXX
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    "devices/Inc"
    "utils/Inc"
    "peripherals/Inc"
    "other/Inc"
    # Add user defined include paths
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

    # Add user defined libraries
)
