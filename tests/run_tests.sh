#!/bin/sh
# Host unit tests for the injection channels and the CAN-FD command layer.
# Needs a host gcc (Linux/WSL/macOS). Usage: tests/run_tests.sh
set -e
cd "$(dirname "$0")"
mkdir -p build
gcc -std=gnu11 -O1 -g -Wall -Wextra -Wno-unused-parameter -Wno-unused-function \
    -Istubs -I../src \
    test_injection_channels.c stubs/stubs_impl.c ../src/flexray_frame.c ../src/rx_parse.c \
    -o build/test_injection_channels
./build/test_injection_channels
