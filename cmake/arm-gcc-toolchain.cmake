set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR arm)

if(CMAKE_HOST_SYSTEM_NAME STREQUAL "Darwin")
    # macOS specific settings
    message(STATUS "Running on macOS")
    set(CMAKE_C_COMPILER /Applications/ArmGNUToolchain/14.2.rel1/arm-none-eabi/bin/arm-none-eabi-gcc)
    set(CMAKE_CXX_COMPILER /Applications/ArmGNUToolchain/14.2.rel1/arm-none-eabi/bin/arm-none-eabi-g++)
    set(CMAKE_ASM_COMPILER /Applications/ArmGNUToolchain/14.2.rel1/arm-none-eabi/bin/arm-none-eabi-gcc)
elseif(CMAKE_HOST_SYSTEM_NAME STREQUAL "Linux")
    # Ubuntu specific settings
    message(STATUS "Running on Ubuntu")
    
    # Check if the ARM toolchain compilers are installed using find_program()
    find_program(ARM_C_COMPILER arm-none-eabi-gcc REQUIRED)
    find_program(ARM_CXX_COMPILER arm-none-eabi-g++ REQUIRED)
    
    if(NOT ARM_C_COMPILER OR NOT ARM_CXX_COMPILER)
        # Fallback to using a predefined path if the toolchain is not found
        message(STATUS "ARM toolchain not found in PATH. Falling back to predefined toolchain paths.")
        
        set(CMAKE_C_COMPILER /opt/st/stm32cubeclt_1.18.0/GNU-tools-for-STM32/bin/arm-none-eabi-gcc)
        set(CMAKE_CXX_COMPILER /opt/st/stm32cubeclt_1.18.0/GNU-tools-for-STM32/bin/arm-none-eabi-g++)
        set(CMAKE_ASM_COMPILER /opt/st/stm32cubeclt_1.18.0/GNU-tools-for-STM32/bin/arm-none-eabi-gcc)
    else()
        # If ARM toolchain is found, use it
        message("heyyyyyyyyyyyyyyy")
        set(CMAKE_C_COMPILER ${ARM_C_COMPILER})
        set(CMAKE_CXX_COMPILER ${ARM_CXX_COMPILER})
        set(CMAKE_ASM_COMPILER ${ARM_C_COMPILER})
    endif()
elseif(CMAKE_HOST_SYSTEM_NAME STREQUAL "Windows")
    message(STATUS "Running on Windows")

    find_program(ARM_C_COMPILER arm-none-eabi-gcc REQUIRED)
    find_program(ARM_CXX_COMPILER arm-none-eabi-g++ REQUIRED)

    if(NOT ARM_C_COMPILER OR NOT ARM_CXX_COMPILER)
        message(FATAL_ERROR
            "arm-none-eabi-gcc not found. Please install the ARM toolchain and add it to PATH.")
    endif()

    set(CMAKE_C_COMPILER ${ARM_C_COMPILER})
    set(CMAKE_CXX_COMPILER ${ARM_CXX_COMPILER})
    set(CMAKE_ASM_COMPILER ${ARM_C_COMPILER})
else()
    message(FATAL_ERROR "Unsupported operating system")
endif()

# Essential flags for bare metal
set(CMAKE_EXE_LINKER_FLAGS_INIT "--specs=nosys.specs")
# You might also need these depending on your target
# set(CMAKE_EXE_LINKER_FLAGS_INIT "${CMAKE_EXE_LINKER_FLAGS_INIT} --specs=nano.specs")

# For ARM Cortex-M targets, specify the processor type (adjust according to your target)
set(CMAKE_C_FLAGS_INIT "-mcpu=cortex-m7 -mthumb") # TODO: m7 or m4
set(CMAKE_CXX_FLAGS_INIT "-mcpu=cortex-m7 -mthumb")

# Search for programs only in the build host directories
set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)

# Search for libraries and headers only in the target directories
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)