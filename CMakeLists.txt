cmake_minimum_required(VERSION 3.22)

if(NOT DEFINED CMAKE_TOOLCHAIN_FILE)
    set(CMAKE_TOOLCHAIN_FILE
        "${CMAKE_SOURCE_DIR}/cmake/arm-gcc-toolchain.cmake"
        CACHE FILEPATH "Toolchain file")
endif()

project(embedded)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(TARGET_BOARD "base_station" CACHE STRING "Target embedded board")

add_subdirectory(libs)
add_subdirectory(apps)

# adding support for choosing to build either base_station or main_board

# BUILD
# mkdir build
# cd build
# cmake ..
# make -j$(nproc)

# FLASH
# STM32_Programmer_CLI --connect port=swd mode=UR --download apps/main_board/main_board.elf -hardRst -rst --start