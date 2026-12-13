#include <cstdio>
#include "imu_mon.h"

int main(int argc, char** argv) {
    if (argc < 2) {
        printf("usage: %s file.bin\n", argv[0]);
        return 1;
    }
    FILE* f = fopen(argv[1], "rb");
    if (f == nullptr) {
        printf("Cannot open %s\n", argv[1]);
        return 1;
    }

    ImuMonitorConfig cfg;
    ImuMonitor mon(cfg);

    uint32_t samples = 0, events = 0;
    uint8_t chunk[64];
    size_t n;
    while ((n = fread(chunk, 1, sizeof chunk, f)) > 0) {
        mon.feed(chunk, n);

        ImuSample s;
        while (mon.popSample(s)) {
            if (samples < 3) {   // pansamantala, para sa pagsusuri
                printf("seq=%u t_us=%u ax=%d ay=%d az=%d gx=%d gy=%d gz=%d temp=%d\n",
                       s.seq, s.t_us, s.accel[0], s.accel[1], s.accel[2],
                       s.gyro[0], s.gyro[1], s.gyro[2], s.temp);
            }
            samples++;
        }

        ImuEvent ev[16];
        size_t k;
        while ((k = mon.popEvents(ev, 16)) > 0) {
            events += (uint32_t)k;
        }
    }
    fclose(f);
    printf("samples=%u events=%u\n", samples, events);
    return 0;
}