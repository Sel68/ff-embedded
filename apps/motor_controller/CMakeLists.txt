cmake_minimum_required(VERSION 3.22)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)

#option(Dribbler "Build firmware for the dribbler STM32F0" OFF)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release) # VERY VERY IMPORTANT!!! Saves around 15KB Flash
endif()

set(CMAKE_PROJECT_NAME motor_controller)
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

project(${CMAKE_PROJECT_NAME})

message("")
message("==============================================")
message("Building ${CMAKE_PROJECT_NAME}")
message("Build type: ${CMAKE_BUILD_TYPE}")
message("Dribbler: ${Dribbler}")
message("==============================================")
message("")

enable_language(C ASM)

add_executable(${CMAKE_PROJECT_NAME})

add_subdirectory(cmake/stm32cubemx)

target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/Interrupts.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/Motor.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/PidController.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/Logging.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/SystemTime.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/Motor.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/PidController.cpp
)


if(Dribbler)

    message(STATUS ">>> DRIBBLER FIRMWARE <<<")

    target_sources(${CMAKE_PROJECT_NAME} PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/Dribbler.cpp
    )

    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
        Dribbler=1
    )

else()

    message(STATUS ">>> NORMAL MOTOR FIRMWARE <<<")

    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
        Dribbler=0
    )

endif()

target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Inc
)

list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx
    uart_lib
    cfg_lib
)

target_link_options(${CMAKE_PROJECT_NAME} PRIVATE
    -Wl,-Map=${CMAKE_CURRENT_BINARY_DIR}/${CMAKE_PROJECT_NAME}.map
)

find_program(XXD_EXECUTABLE xxd REQUIRED)

if(Dribbler)
    set(BIN_NAME dribbler_motor_controller.bin)
    set(BLOB_NAME dribbler_motor_controller_bin.c)

else()
    set(BIN_NAME motor_controller.bin)
    set(BLOB_NAME motor_controller_bin.c)

endif()

set(BIN_FILE "${CMAKE_CURRENT_BINARY_DIR}/${BIN_NAME}")
set(BLOB_FILE "${CMAKE_CURRENT_BINARY_DIR}/${BLOB_NAME}")

add_custom_command(
    TARGET ${CMAKE_PROJECT_NAME}
    POST_BUILD

    # ELF -> binary
    COMMAND arm-none-eabi-objcopy
        -O binary
        $<TARGET_FILE:${CMAKE_PROJECT_NAME}>
        "${BIN_NAME}"

    # binary -> C array
    #
    # IMPORTANT:
    # xxd sees only the filename, not the absolute path.
    #
    COMMAND "${XXD_EXECUTABLE}"
        -i
        "${BIN_NAME}"
        "${BLOB_NAME}"

    WORKING_DIRECTORY
        "${CMAKE_CURRENT_BINARY_DIR}"

    COMMENT
        "Generating ${BIN_NAME} and ${BLOB_NAME}"
)