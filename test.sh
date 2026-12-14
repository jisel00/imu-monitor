#!/bin/bash
set -e
g++ -std=c++17 -Wall -Wextra -g -fsanitize=address,undefined \
    -fno-exceptions -fno-rtti -Iinclude \
    src/imu_mon.cpp tests/test_imu_mon.cpp -o test_imu_mon
./test_imu_mon
