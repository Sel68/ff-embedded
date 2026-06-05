file(GLOB_RECURSE HEADERS "include/*.h")
file(GLOB_RECURSE SOURCES "src/*.cpp")

add_library(w5500_lib ${SOURCES} ${HEADERS})
target_link_libraries(w5500_lib PRIVATE uart_lib stm32cubemx)
target_include_directories(w5500_lib PUBLIC include)