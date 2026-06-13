set(BUILD_ON_STM ON)
add_subdirectory(soccer)

if(TARGET_BOARD STREQUAL "base_station")
  include("../apps/base_station/cmake/gcc-arm-none-eabi.cmake")
elseif(TARGET_BOARD STREQUAL "main_board")
  include("../apps/main_board/cmake/gcc-arm-none-eabi.cmake")
elseif(TARGET_BOARD STREQUAL "motor_controller")
  include("../apps/motor_controller/cmake/gcc-arm-none-eabi.cmake")
else()
  message(FATAL_ERROR "Unknown TARGET_BOARD: ${TARGET_BOARD}")
endif()

add_subdirectory(embedded_libs)