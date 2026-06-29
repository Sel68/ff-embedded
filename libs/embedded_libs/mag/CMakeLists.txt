file(GLOB_RECURSE HEADERS "include/*.h")
file(GLOB_RECURSE SOURCES "src/*.cpp")

add_library(mag_lib ${SOURCES} ${HEADERS})
target_include_directories(mag_lib PUBLIC include)
target_link_libraries(mag_lib PRIVATE uart_lib)
