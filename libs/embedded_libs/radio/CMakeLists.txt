file(GLOB_RECURSE HEADERS "include/*.h")
file(GLOB_RECURSE SOURCES "src/*.cpp")

add_library(radio_lib ${SOURCES} ${HEADERS})
target_include_directories(radio_lib PUBLIC include)
target_link_libraries(radio_lib PRIVATE cfg_lib uart_lib)
