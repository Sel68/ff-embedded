#!/usr/bin/env bash

# Permission: chmod +x build_motors.sh

set -euo pipefail # To stop on build error

# Fair assumption
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="${SCRIPT_DIR}"
MOTOR_BUILD_DIR="$PROJECT_ROOT/build_motor"
DRIBBLER_BUILD_DIR="$PROJECT_ROOT/build_dribbler"
MAIN_BUILD_DIR="$PROJECT_ROOT/build_main"

echo ""
echo "============================================================"
echo " BUILDING Driver MOTOR"
echo "============================================================"
echo ""

# rm -rf "$MOTOR_BUILD_DIR"
mkdir -p "$MOTOR_BUILD_DIR"
cd "$MOTOR_BUILD_DIR"

echo "dfsfdsfdsfdsfdsfd"
cmake "$PROJECT_ROOT" \
    -DTARGET_BOARD=motor_controller \
    -DDribbler=OFF 

echo "dfsfdsfdsfdsfdsfd"
make -j4

echo ""
echo "============================================================"
echo " BUILDING DRIBBLER MOTOR"
echo "============================================================"
echo ""
echo "dfsfdsfdsfdsfdsfd"
# rm -rf "$DRIBBLER_BUILD_DIR"
mkdir -p "$DRIBBLER_BUILD_DIR"
cd "$DRIBBLER_BUILD_DIR"

cmake "$PROJECT_ROOT" \
    -DTARGET_BOARD=motor_controller \
    -DDribbler=OFF

make -j4

echo ""
echo "============================================================"
echo " BUILDING MAIN BOARD"
echo "============================================================"
echo ""

# rm -rf "$MAIN_BUILD_DIR"
mkdir -p "$MAIN_BUILD_DIR"
cd "$MAIN_BUILD_DIR"

cmake "$PROJECT_ROOT" \
    -DTARGET_BOARD=main_board \
    -DDEVICE_ID=1 \
    -DFLASH_POWER_BOARD='1'

make -j4


echo ""
echo "============================================================"
echo " FLASHING MAIN BOARD"
echo "============================================================"
echo ""

cd "$PROJECT_ROOT"

openocd \
    -f apps/main_board/ft2232-swd.cfg \
    -f target/stm32h7x.cfg \
    -c "program $MAIN_BUILD_DIR/apps/main_board/main_board.elf verify reset exit"