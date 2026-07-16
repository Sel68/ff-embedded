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
# TODO:
# what is thumb?
# what are data and function sections?
set(COMMON_FLAGS "-mcpu=cortex-m0 -mthumb -Wall -fdata-sections -ffunction-sections")

# BUILD TYPE FLAGS
# fast?
# g 0?
# lto = link-time optimization. study
set(CMAKE_C_FLAGS_RELEASE "-Ofast -g0 -flto")
set(CMAKE_CXX_FLAGS_RELEASE "-Ofast -g0 -flto")

# C SPECIFIC
# stack-usage? study
set(CMAKE_C_FLAGS "${COMMON_FLAGS} -fstack-usage")
# what???
set(CMAKE_ASM_FLAGS ${CMAKE_C_FLAGS} -x assembler-with-cpp -MMD -MP)

# C++ SPECIFIC
# no-threadsafe-statics: There will be no threading safety for static member variable of a function
# no-use-cxa-atexit: Do not use destructors on exit. There won't be any destructor code for global objects!
# inline-functions: Force inlines the functions that we label as FORCE_INLINE
set(CMAKE_CXX_FLAGS "${COMMON_FLAGS} -fno-rtti -fno-exception -fno-threadsafe-statics -fno-use-cxa-atexit -finline-functions")

set(TARGET_FLAGS "-mcpu=cortex-m0 ")

set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} ${TARGET_FLAGS}")
set(CMAKE_ASM_FLAGS "${CMAKE_C_FLAGS} -x assembler-with-cpp -MMD -MP")
set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -Wall -fdata-sections -ffunction-sections -fstack-usage")

# The cyclomatic-complexity parameter must be defined for the Cyclomatic complexity feature in STM32CubeIDE to work.
# However, most GCC toolchains do not support this option, which causes a compilation error; for this reason, the feature is disabled by default.
# set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -fcyclomatic-complexity")

# Enable lto (link-time optimization) for C++ as well
set(CMAKE_INTERPROCEDURAL_OPTIMIZATION_RELEASE TRUE)

set(CMAKE_CXX_FLAGS "${CMAKE_C_FLAGS} -fno-rtti -fno-exceptions -fno-threadsafe-statics")

set(CMAKE_EXE_LINKER_FLAGS "${TARGET_FLAGS}")
set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} -T \"${CMAKE_SOURCE_DIR}/apps/motor_controller/STM32F031XX_FLASH.ld\"")
set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} --specs=nano.specs --specs=nosys.specs")
set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} -Wl,-Map=${CMAKE_PROJECT_NAME}.map -Wl,--gc-sections -O3")
set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} -Wl,--print-memory-usage")
set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} -flto -fmerge-all-constants")
set(TOOLCHAIN_LINK_LIBRARIES "m")
