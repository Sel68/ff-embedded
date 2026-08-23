cmake_minimum_required(VERSION 3.22)
# Enable CMake support for ASM and C languages
enable_language(C ASM)
# STM32CubeMX generated symbols (macros)
set(MX_Defines_Syms 
	USE_PWR_LDO_SUPPLY 
	USE_HAL_DRIVER 
	STM32H743xx
    $<$<CONFIG:Debug>:DEBUG>
)

# STM32CubeMX generated include paths
set(MX_Include_Dirs
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Core/Inc
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Drivers/STM32H7xx_HAL_Driver/Inc
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Drivers/STM32H7xx_HAL_Driver/Inc/Legacy
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Middlewares/Third_Party/FreeRTOS/Source/include
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS_V2
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Drivers/CMSIS/RTOS2/Include
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Drivers/CMSIS/Device/ST/STM32H7xx/Include
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Drivers/CMSIS/Include

    # BINARIES
    ${CMAKE_CURRENT_SOURCE_DIR}/../../power_board/binary/motorfw
)

# STM32CubeMX generated application sources
# file(GLOB MX_Application_Src CONFIGURE_DEPENDS
#     ${CMAKE_CURRENT_SOURCE_DIR}/../../Core/Src/*.cpp
#     ${CMAKE_CURRENT_SOURCE_DIR}/../../Core/Src/*.c
#     ${CMAKE_CURRENT_SOURCE_DIR}/../../startup_stm32h743xx.s
# )
set(MX_Application_Src
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Core/Src/Main.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Core/Src/Robot.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Core/Src/UartComm.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Core/Src/RobotTask.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Core/Src/Radio.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Core/Src/MotorTask.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Core/Src/RobotMotors.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Core/Src/ColorSensor.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Core/Src/ColorSensorTask.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Core/Src/ImuTask.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Core/Src/LoggingTask.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Core/Src/SpiComm.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Core/Src/tim.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Core/Src/IMU.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Core/Src/MagnetometerPort.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Core/Src/Position.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Core/Src/Sx1280Port.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Core/Src/CommTask.cpp 
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Core/Src/Timer.cpp   
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Core/Src/Clock.cpp   
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Core/Src/GPIO.cpp   
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Core/Src/DMA.cpp    
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Core/Src/Peripherals.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Core/Src/freertos.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Core/Src/TaskManager.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Core/Src/FlashBoards.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Core/Src/bootloader.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Core/Src/tca9539.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Core/Src/usart.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Core/Src/KickerBoard.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Core/Src/KickerTask.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Core/Src/RobotMotors.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Core/Src/IrSensor.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Core/Src/irTask.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Core/Src/i2c.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Core/Src/SPI.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Core/Src/stm32h7xx_it.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Core/Src/stm32h7xx_hal_msp.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Core/Src/stm32h7xx_hal_timebase_tim.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Core/Src/sysmem.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Core/Src/syscalls.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../startup_stm32h743xx.s
)

# STM32 HAL/LL Drivers
set(STM32_Drivers_Src
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Core/Src/system_stm32h7xx.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_tim.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_tim_ex.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_cortex.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_rcc.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_rcc_ex.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_flash.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_flash_ex.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_gpio.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_hsem.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_dma.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_dma_ex.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_mdma.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_pwr.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_pwr_ex.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_i2c.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_i2c_ex.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_exti.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_spi.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_spi_ex.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_uart_ex.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_uart.c
    # stm32h7xx_ll_lpuart
)

# Drivers Midllewares
message(STATUS "Main Board FreeRTOS Src: ${CMAKE_CURRENT_SOURCE_DIR}")

set(FreeRTOS_Src
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Middlewares/Third_Party/FreeRTOS/Source/portable/Common/mpu_wrappers_v2.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Middlewares/Third_Party/FreeRTOS/Source/croutine.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Middlewares/Third_Party/FreeRTOS/Source/event_groups.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Middlewares/Third_Party/FreeRTOS/Source/list.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Middlewares/Third_Party/FreeRTOS/Source/queue.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Middlewares/Third_Party/FreeRTOS/Source/stream_buffer.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Middlewares/Third_Party/FreeRTOS/Source/tasks.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Middlewares/Third_Party/FreeRTOS/Source/timers.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS_V2/cmsis_os2.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Middlewares/Third_Party/FreeRTOS/Source/portable/MemMang/heap_4.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F/port.c
)

# Link directories setup
set(MX_LINK_DIRS

)
# Project static libraries
set(MX_LINK_LIBS 
    STM32_Drivers_MainBoard
    ${TOOLCHAIN_LINK_LIBRARIES}
    FreeRTOS_MainBoard
	
)
# Interface library for includes and symbols
add_library(stm32cubemx INTERFACE)
target_include_directories(stm32cubemx INTERFACE ${MX_Include_Dirs})
target_compile_definitions(stm32cubemx INTERFACE ${MX_Defines_Syms})

# Create STM32_Drivers static library
add_library(STM32_Drivers_MainBoard OBJECT)
target_sources(STM32_Drivers_MainBoard PRIVATE ${STM32_Drivers_Src})
target_link_libraries(STM32_Drivers_MainBoard PUBLIC stm32cubemx)


# Create FreeRTOS static library
add_library(FreeRTOS_MainBoard OBJECT)
target_sources(FreeRTOS_MainBoard PRIVATE ${FreeRTOS_Src})
target_link_libraries(FreeRTOS_MainBoard PUBLIC stm32cubemx)

# Add STM32CubeMX generated application sources to the project
target_sources(${CMAKE_PROJECT_NAME} PRIVATE ${MX_Application_Src})

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE ${MX_LINK_DIRS})

# Add libraries to the project
target_link_libraries(${CMAKE_PROJECT_NAME} ${MX_LINK_LIBS})

# Add the map file to the list of files to be removed with 'clean' target
set_target_properties(${CMAKE_PROJECT_NAME} PROPERTIES ADDITIONAL_CLEAN_FILES ${CMAKE_PROJECT_NAME}.map)

# Validate that STM32CubeMX code is compatible with C standard
if((CMAKE_C_STANDARD EQUAL 90) OR (CMAKE_C_STANDARD EQUAL 99))
    message(ERROR "Generated code requires C11 or higher")
endif()
