#!/bin/bash
set -e
g++ -std=c++17 -Wall -Wextra -fno-exceptions -fno-rtti -Iinclude \
    src/imu_mon.cpp tools/imu_check.cpp -o imu_check
echo "build OK"
