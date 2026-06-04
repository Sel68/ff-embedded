# file(GLOB SUBDIRS CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/*")

# foreach(dir ${SUBDIRS})
#     if(IS_DIRECTORY ${dir})
#         add_subdirectory(${dir})
#     endif()
# endforeach()

# TODO: all in cmake


# add_subdirectory(main_board)
# add_subdirectory(base_station)
if(TARGET_BOARD STREQUAL "main_board")
    add_subdirectory(main_board)
elseif(TARGET_BOARD STREQUAL "base_station")
    add_subdirectory(base_station)
else()
    message(FATAL_ERROR "Unknown TARGET_BOARD: ${TARGET_BOARD}")
endif()
