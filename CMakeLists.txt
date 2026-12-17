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
set(CMAKE_PROJECT_NAME Gimbal_Main_Controller)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME}
        HLY/driver/Inc/drv_pwm.h
        HLY/driver/Src/drv_pwm.c
        HLY/driver/Inc/drv_spi.h
        HLY/driver/Src/drv_spi.c
        HLY/application/Inc/app_IMU.h
        HLY/application/Src/app_IMU.c
        HLY/application/Inc/app_gimbal.h
        HLY/application/Inc/app_motor.h
        HLY/application/Inc/app_data_exchange.h
        HLY/application/Src/app_data_exchange.c
        HLY/device/Inc/dvc_RobStride_RS05.h
        HLY/device/Src/dvc_RobStride_RS05.c
        HLY/device/Inc/dvc_CRSF.h
        HLY/device/Src/dvc_CRSF.c
        HLY/driver/Inc/drv_uart.h
        HLY/driver/Src/drv_uart.c
        HLY/application/Src/app_remote_control.c
        HLY/application/Inc/app_remote_control.h
)

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
        HLY/algorithm/Src/alg_clear_malfunction.c
        HLY/algorithm/Src/alg_filter.c
        HLY/algorithm/Src/alg_finite_state_machine.c
        HLY/algorithm/Src/alg_gimbal_compensation.c
        HLY/algorithm/Src/alg_gimbal_stabilization.c
        HLY/algorithm/Src/alg_gimbal_with_IMU.c
        HLY/algorithm/Src/alg_heat_control.c
        HLY/algorithm/Src/alg_heat_control_no_referee_system.c
        HLY/algorithm/Src/alg_launching_mechanism.c
        HLY/algorithm/Src/alg_PID.c
        HLY/algorithm/Src/alg_queue.c
        HLY/algorithm/Src/alg_rotation_matrix.c
        HLY/algorithm/Src/alg_slope_constrained_planner.c
        HLY/algorithm/Src/alg_timer.c
        HLY/application/Src/app_control_logic.c
        HLY/application/Src/app_gimbal.c
        HLY/application/Src/app_keyboard_control.c
        HLY/application/Src/app_launch_system.c
        HLY/application/Src/app_motor.c
        HLY/device/Src/dvc_BMI088.c
        HLY/device/Src/dvc_DJI_GM6020.c
        HLY/device/Src/dvc_DJI_M2006.c
        HLY/device/Src/dvc_DJI_M3508.c
        HLY/device/Src/dvc_YHorizon_JM.c
        HLY/driver/Src/drv_can.c
        HLY/driver/Src/drv_math.c
        HLY/driver/Src/drv_wdg.c
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
        HLY/algorithm/Inc
        HLY/application/Inc
        HLY/device/Inc
        HLY/driver/Inc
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
