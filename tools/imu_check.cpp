#include <cstdio>
#include <cstring>
#include "imu_mon.h"

static const char* typeName(EventType t) {
    switch (t) {
        case EventType::CRC_ERROR:   return "CRC_ERROR";
        case EventType::SEQ_GAP:     return "SEQ_GAP";
        case EventType::NOISE_BURST: return "NOISE_BURST";
        case EventType::DUPLICATE:   return "DUPLICATE";
        case EventType::TIME_JUMP:   return "TIME_JUMP";
        case EventType::STUCK_AXIS:  return "STUCK_AXIS";
        case EventType::SATURATION:  return "SATURATION";
        case EventType::RATE_CHANGE: return "RATE_CHANGE";
    }
    return "UNKNOWN";
}

static const char* axisName(Axis a) {
    switch (a) {
        case Axis::AX:   return "ax";
        case Axis::AY:   return "ay";
        case Axis::AZ:   return "az";
        case Axis::GX:   return "gx";
        case Axis::GY:   return "gy";
        case Axis::GZ:   return "gz";
        case Axis::NONE: return "";
    }
    return "";
}

static void writeEvent(FILE* out, const ImuEvent& e) {
    char detail[64] = "";
    switch (e.type) {
        case EventType::SEQ_GAP:
            snprintf(detail, sizeof detail, "missing=%d", (int)e.value);
            break;
        case EventType::NOISE_BURST:
            snprintf(detail, sizeof detail, "bytes=%d", (int)e.value);
            break;
        case EventType::TIME_JUMP:
            snprintf(detail, sizeof detail, "dt_us=%+d", (int)e.value);
            break;
        case EventType::RATE_CHANGE:
            snprintf(detail, sizeof detail, "%d->%d Hz", (int)e.value, (int)e.aux);
            break;
        case EventType::STUCK_AXIS:
        case EventType::SATURATION:
            snprintf(detail, sizeof detail, "value=%d duration_ms=%u",
                     (int)e.value, (unsigned)e.duration_ms);
            break;
        default:
            break;
    }
    fprintf(out, "%u,%u,%s,%s,%s\n",
            (unsigned)e.t_us, (unsigned)e.seq,
            typeName(e.type), axisName(e.axis), detail);
}

static const char* healthName(Health h) {
    switch (h) {
        case Health::OK:       return "OK";
        case Health::DEGRADED: return "DEGRADED";
        case Health::FAILED:   return "FAILED";
    }
    return "?";
}

int main(int argc, char** argv) {
    if (argc < 2) {
        printf("usage: %s flight.bin [--events out.csv]\n", argv[0]);
        return 1;
    }
    FILE* in = fopen(argv[1], "rb");
    if (in == nullptr) {
        printf("Cannot open %s\n", argv[1]);
        return 1;
    }

    FILE* csv = nullptr;
    bool healthLog = false;
    for (int a = 2; a < argc; a++) {
        if (strcmp(argv[a], "--events") == 0 && a + 1 < argc) {
            csv = fopen(argv[a + 1], "w");
            if (csv == nullptr) {
                printf("Cannot write %s\n", argv[a + 1]);
                fclose(in);
                return 1;
            }
            fprintf(csv, "t_us,seq,type,axis,detail\n");
            a++;
        } else if (strcmp(argv[a], "--health-log") == 0) {
            healthLog = true;
        }
    }

    ImuMonitorConfig cfg;
    ImuMonitor mon(cfg);

    unsigned samples = 0, events = 0, transitions = 0;
    Health lastH = mon.health();
    uint32_t lastT = 0;
    uint8_t chunk[64];
    size_t n;
    while ((n = fread(chunk, 1, sizeof chunk, in)) > 0) {
        mon.feed(chunk, n);

        ImuSample s;
        while (mon.popSample(s)) {
            samples++;
            lastT = s.t_us;
        }

        if (mon.health() != lastH) {
            transitions++;
            if (healthLog) {
                printf("health %s -> %s at t_us=%u\n",
                       healthName(lastH), healthName(mon.health()), (unsigned)lastT);
            }
            lastH = mon.health();
        }

        ImuEvent ev[16];
        size_t k;
        while ((k = mon.popEvents(ev, 16)) > 0) {
            for (size_t i = 0; i < k; i++) {
                events++;
                if (csv != nullptr) {
                    writeEvent(csv, ev[i]);
                }
            }
        }
    }

    fclose(in);
    if (csv != nullptr) {
        fclose(csv);
    }
    printf("samples=%u events=%u\n", samples, events);
    printf("health_transitions=%u final=%s\n", transitions, healthName(mon.health()));
    return 0;
}