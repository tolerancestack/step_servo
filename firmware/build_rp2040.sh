#!/bin/zsh
# Build the RP2040 firmware. The CMake build tree lives OUTSIDE Google Drive
# (thousands of small files); only the final UF2 is copied back to firmware/build/.
set -e
HERE="${0:A:h}"
BUILD="${STEP_SERVO_BUILD_DIR:-${HOME}/.cache/step_servo_build}"
unset PICO_SDK_PATH   # the shell profile points at a non-existent ~/pico/pico-sdk; CMakeLists falls back to ~/.pico-sdk
cmake -S "$HERE/rp2040" -B "$BUILD" -G Ninja -DCMAKE_BUILD_TYPE=Release > /dev/null
ninja -C "$BUILD"
mkdir -p "$HERE/build"
cp "$BUILD/step_servo.uf2" "$HERE/build/step_servo.uf2"
echo "-> $HERE/build/step_servo.uf2"
