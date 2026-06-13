# file(GLOB libs RELATIVE ${CMAKE_CURRENT_SOURCE_DIR} *)

# foreach(lib ${libs})
#     if(IS_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/${lib})
#         add_subdirectory(${lib})
#     endif()
# endforeach()

add_subdirectory(timing)
add_subdirectory(uart)
add_subdirectory(w5500)
add_subdirectory(sx1280)