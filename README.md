# IMU Stream Health Monitor

    ./build.sh                                      # builds ./imu_check
    ./imu_check flight.bin --events events.csv      # add --health-log to print health transitions
    ./test.sh                                       # unit tests with sanitizers
    ./demo.sh flight.bin                            # build, run, and summarize events and health

Core: `include/imu_mon.h`, `src/imu_mon.cpp` (no heap, no I/O). Tool: `tools/imu_check.cpp`.
Design notes: `DESIGN.md`. AI use: `AI_USAGE.md`. Output for the provided log: `events.csv`
(generated from `dirty.bin`). The input data files are not included in this repository.
