# How to build???
Note that we have three boards right now, 
1. motor_controller
2. main_board
3. base_station

For each of the boards, 
## First time per board (or after CMakeLists changes):
cmake --preset main_board
cmake --preset motor_controller

## Afterwards,
cmake --build --preset main_board
cmake --build --preset motor_controller

With this setup, no need to remove build folder across builds of different boards.