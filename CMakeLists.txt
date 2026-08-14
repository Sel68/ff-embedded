cmake_minimum_required(VERSION 3.22)

if(NOT DEFINED CMAKE_TOOLCHAIN_FILE)
    set(
        CMAKE_TOOLCHAIN_FILE
        "${CMAKE_SOURCE_DIR}/cmake/arm-gcc-toolchain.cmake"
        CACHE FILEPATH "Toolchain file"
    )

endif()

project(embedded)

# C++20 has the designator initialize (.member = value) for struct
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

set(TARGET_BOARD "base_station" CACHE STRING "Target embedded board")
set(DEVICE_ID 0 CACHE STRING "Robot ID to use for the build")
set(FLASH_POWER_BOARD 0 CACHE STRING "Can flash other boards using main board")

<<<<<<< HEAD
option(Dribbler "Build dribbler firmware instead of normal motor firmware" OFF)

add_definitions(-DBUILD_ON_STM)  
=======
add_definitions(-DBUILD_ON_STM)
>>>>>>> main

add_compile_definitions(
    -DDEVICE_ID=${DEVICE_ID}
    -DFLASH_POWER_BOARD=${FLASH_POWER_BOARD}
)

add_subdirectory(libs)
add_subdirectory(apps)
