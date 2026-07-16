cmake_minimum_required(VERSION 3.22)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Release") # VERY VERY IMPORTANT!!! Saves around 15KB Flash
endif()

set(CMAKE_PROJECT_NAME motor_controller)
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

enable_language(C ASM)

add_executable(${CMAKE_PROJECT_NAME})

add_subdirectory(cmake/stm32cubemx)

target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/Interrupts.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/Motor.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/DmaUart.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/PidController.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/Logging.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/SystemTime.cpp
)

target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE)

target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE)

target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE)

list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

target_link_options(${CMAKE_PROJECT_NAME} PRIVATE
    -Wl,-Map=${CMAKE_CURRENT_BINARY_DIR}/${CMAKE_PROJECT_NAME}.map
)

target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx
    uart_lib
    cfg_lib
)

add_custom_command(TARGET ${CMAKE_PROJECT_NAME} POST_BUILD
    COMMAND arm-none-eabi-objcopy
        -O binary
        $<TARGET_FILE:${CMAKE_PROJECT_NAME}>
        ${CMAKE_CURRENT_BINARY_DIR}/${CMAKE_PROJECT_NAME}.bin
    COMMENT "Generating .bin file"
)

find_program(XXD_EXECUTABLE xxd REQUIRED)
set(BIN_FILE "${CMAKE_CURRENT_BINARY_DIR}/${CMAKE_PROJECT_NAME}.bin")
set(BLOB_FILE "${CMAKE_CURRENT_BINARY_DIR}/motor_controller_bin.c")
add_custom_command(
    TARGET ${CMAKE_PROJECT_NAME}
    POST_BUILD
    COMMAND arm-none-eabi-objcopy
        -O binary
        $<TARGET_FILE:${CMAKE_PROJECT_NAME}>
        "${BIN_FILE}"
    COMMAND "${XXD_EXECUTABLE}" -i "${CMAKE_PROJECT_NAME}.bin" > "${BLOB_FILE}"
    WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}"
    COMMENT "Generating .bin and motor_controller_bin.c"
)