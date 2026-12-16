#!/bin/bash
# USE: ./demo.sh path/to/flight.bin
set -e
if [ -z "$1" ]; then echo "usage: ./demo.sh flight.bin"; exit 1; fi
./build.sh
echo
echo "== run the tool =="
./imu_check "$1" --events /tmp/demo_events.csv --health-log
echo
echo "== number (event) =="
cut -d, -f3 /tmp/demo_events.csv | tail -n +2 | sort | uniq -c
echo
echo "== first 8 events =="
head -9 /tmp/demo_events.csv
