# ##################### TOOLCHAIN #######################
set(CMAKE_SYSTEM_NAME               Generic)
set(CMAKE_SYSTEM_PROCESSOR          arm)

set(CMAKE_C_COMPILER_ID GNU)
set(CMAKE_CXX_COMPILER_ID GNU)

##################### TOOLCHAIN EXECUTABLES ###################
set(TOOLCHAIN_PREFIX                arm-none-eabi-)

if(NOT CMAKE_C_COMPILER)
    set(CMAKE_C_COMPILER ${TOOLCHAIN_PREFIX}gcc)
endif()
if(NOT CMAKE_CXX_COMPILER)
    set(CMAKE_CXX_COMPILER ${TOOLCHAIN_PREFIX}g++)
endif()
if(NOT CMAKE_ASM_COMPILER)
    set(CMAKE_ASM_COMPILER ${CMAKE_C_COMPILER})
endif()

set(CMAKE_LINKER                    ${TOOLCHAIN_PREFIX}g++)
set(CMAKE_OBJCOPY                   ${TOOLCHAIN_PREFIX}objcopy)
set(CMAKE_SIZE                      ${TOOLCHAIN_PREFIX}size)

set(CMAKE_EXECUTABLE_SUFFIX_ASM     ".elf")
set(CMAKE_EXECUTABLE_SUFFIX_C       ".elf")
set(CMAKE_EXECUTABLE_SUFFIX_CXX     ".elf")

set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

# MCU specific flags
############################# COMPILER FLAGS ##################################
set(TARGET_FLAGS "-mcpu=cortex-m0 -mthumb")
set(OPTIMIZATION_LEVEL "-Ofast")

# TODO:
set(COMMON_FLAGS "${TARGET_FLAGS} -Wdouble-promotion -Wextra -Wall -fdata-sections -ffunction-sections")

# BUILD TYPE FLAGS
set(CMAKE_C_FLAGS_RELEASE "${OPTIMIZATION_LEVEL} -g0 -flto")
set(CMAKE_CXX_FLAGS_RELEASE "${OPTIMIZATION_LEVEL} -g0 -flto")
set(CMAKE_INTERPROCEDURAL_OPTIMIZATION_RELEASE TRUE)

# C SPECIFIC
set(CMAKE_C_FLAGS "${COMMON_FLAGS} -fstack-usage")

# ASSEMBLY
set(CMAKE_ASM_FLAGS "${COMMON_FLAGS} -x assembler-with-cpp -MMD -MP")

# C++ SPECIFIC
set(CMAKE_CXX_FLAGS "${COMMON_FLAGS} -fno-rtti -fno-exceptions -fno-threadsafe-statics -fno-use-cxa-atexit -finline-functions")

# The cyclomatic-complexity parameter must be defined for the Cyclomatic complexity feature in STM32CubeIDE to work.
# However, most GCC toolchains do not support this option, which causes a compilation error; for this reason, the feature is disabled by default.
# set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -fcyclomatic-complexity")

########################## LINKER FLAGS ##################################
set(CMAKE_EXE_LINKER_FLAGS "${TARGET_FLAGS}")

# Linker script location
set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} -T \"${CMAKE_SOURCE_DIR}/apps/motor_controller/STM32F031XX_FLASH.ld\"")

# Does something with heavy standard library implementations. Uses lightweight ones. HOW?
set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} --specs=nano.specs --specs=nosys.specs")

# -Wl,--gc-sections Strips unused function sections created by -ffunction-sections
set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} -Wl,--gc-sections ${OPTIMIZATION_LEVEL}")

# Outputs memory map
set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} -Wl,-Map=${CMAKE_PROJECT_NAME}.map")

# Print memory utilization
set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} -Wl,--print-memory-usage")

# Link-time optimzation
set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} -flto")

# Merge identical constants across entire binary to save space
set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} -fmerge-all-constants")

# Link math library
set(TOOLCHAIN_LINK_LIBRARIES "m")
