#!/bin/bash
# Gamit: ./demo.sh path/to/flight.bin
set -e
if [ -z "$1" ]; then echo "usage: ./demo.sh flight.bin"; exit 1; fi
./build.sh
echo
echo "== patakbuhin ang tool =="
./imu_check "$1" --events /tmp/demo_events.csv --health-log
echo
echo "== bilang ng bawat uri ng event =="
cut -d, -f3 /tmp/demo_events.csv | tail -n +2 | sort | uniq -c
echo
echo "== unang 8 events =="
head -9 /tmp/demo_events.csv
