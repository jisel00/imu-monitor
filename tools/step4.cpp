#include <cstdio>
#include <cstdint>

static uint16_t rd_u16(const uint8_t* p) {
    return (uint16_t)(p[0] | (p[1] << 8));
}

static uint16_t crc16_ccitt(const uint8_t* d, size_t n) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < n; i++) {
        crc ^= (uint16_t)(d[i] << 8);
        for (int bit = 0; bit < 8; bit++) {
            if (crc & 0x8000) {
                crc = (uint16_t)((crc << 1) ^ 0x1021);
            } else {
                crc = (uint16_t)(crc << 1);
            }
        }
    }
    return crc;
}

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

    uint32_t good = 0;
    uint32_t bad  = 0;
    uint8_t buf[26];

    while (fread(buf, 1, 26, f) == 26) {
        bool sync_ok = (buf[0] == 0xA5 && buf[1] == 0x5A);
        bool len_ok  = (buf[2] == 21);
        uint16_t computed = crc16_ccitt(&buf[2], 22);
        uint16_t stored   = rd_u16(&buf[24]);

        if (sync_ok && len_ok && computed == stored) {
            good++;
        } else {
            bad++;
        }
    }

    

    fclose(f);
    printf("good=%u bad=%u\n", good, bad);
    return 0;
}