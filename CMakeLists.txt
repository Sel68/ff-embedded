cmake_minimum_required(VERSION 3.22)

if(NOT DEFINED CMAKE_TOOLCHAIN_FILE)
    set(CMAKE_TOOLCHAIN_FILE
        "${CMAKE_SOURCE_DIR}/cmake/arm-gcc-toolchain.cmake"
        CACHE FILEPATH "Toolchain file")
endif()

project(embedded)

# C++20 has the designator initialize (.member = value) for struct
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# set(TARGET_BOARD "motor_controller" CACHE STRING "Target embedded board")

set(TARGET_BOARD "main_board" CACHE STRING "Target embedded board")
set(DEVICE_ID 1 CACHE STRING "Robot ID to use for the build")
set(FLASH_POWER_BOARD 0 CACHE STRING "Can flash other boards using main board")

add_compile_definitions(
    -DDEVICE_ID=${DEVICE_ID}
    -DFLASH_POWER_BOARD=${FLASH_POWER_BOARD}
)

add_subdirectory(libs)
add_subdirectory(apps)

# BUILD
# mkdir build
# cd build
# cmake ..
# make -j$(nproc)

# FLASH
# STM32_Programmer_CLI --connect port=swd mode=UR --download apps/main_board/main_board.elf -hardRst -rst --start

# FLASHING USING THE USB (OPENOCD)
# sudo apt install openocd
# openocd -f ../apps/main_board/ft2232-swd.cfg -f target/stm32h7x.cfg   -c "program apps/main_board/main_board.elf verify reset exit"