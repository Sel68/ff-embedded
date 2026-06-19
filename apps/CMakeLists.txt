if(TARGET_BOARD STREQUAL "motor_controller") 
    include("motor_controller/cmake/gcc-arm-none-eabi.cmake")
    add_subdirectory(motor_controller)
endif()

if(TARGET_BOARD STREQUAL "ir_controller")
    include("ir_controller/cmake/gcc-arm-none-eabi.cmake")
    add_subdirectory(ir_controller)
endif()

if(TARGET_BOARD STREQUAL "main_board")
    include("main_board/cmake/gcc-arm-none-eabi.cmake")
    add_subdirectory(main_board)
endif()

if(TARGET_BOARD STREQUAL "base_station")
    include("base_station/cmake/gcc-arm-none-eabi.cmake")
    add_subdirectory(base_station)
endif()

