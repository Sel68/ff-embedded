file(GLOB_RECURSE HEADERS "include/*.h")
file(GLOB_RECURSE SOURCES "src/*.cpp")

add_library(sx1280_lib ${SOURCES} ${HEADERS})
target_include_directories(sx1280_lib PUBLIC include)
target_link_libraries(sx1280_lib PRIVATE uart_lib cfg_lib timing_lib)
