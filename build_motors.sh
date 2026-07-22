#!/usr/bin/env bash

# Permission: chmod +x build_motors.sh

set -euo pipefail # To stop on build error

MOTORS_BUILD_DIR="$HOME/Desktop/robocup-pakistan/embedded/build"
MAIN_BOARD_BUILD_DIR="$HOME/Desktop/robocup-pakistan/embedded/build2"

echo "===== Building Motor Controller ====="

# 1. Build motor
mkdir -p "$MOTORS_BUILD_DIR"
cd "$MOTORS_BUILD_DIR"
rm -rf *
cmake .. -DTARGET_BOARD=motor_controller
make -j12

# 2. Build main board
echo "===== Building Main Board ====="
mkdir -p "$MAIN_BOARD_BUILD_DIR"
cd "$MAIN_BOARD_BUILD_DIR"
cmake .. \
    -DTARGET_BOARD=main_board \
    -DDEVICE_ID='1' \
    -DFLASH_POWER_BOARD='1'
make -j12

# 3. Flash main board
openocd -f ../apps/main_board/ft2232-swd.cfg \
        -f target/stm32h7x.cfg \
        -c 'program apps/main_board/main_board.elf verify reset exit'

echo "===== Done ====="