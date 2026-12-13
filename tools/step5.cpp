#include <cstdio>
#include <cstdint>
#include <cstring>   // memcpy, memmove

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

    uint8_t rx[128];      // fixed buffer, hindi lalampas
    size_t  len = 0;      // ilang bytes ang laman ng rx ngayon

    uint32_t good = 0, crc_fail = 0, skipped = 0;

    uint8_t chunk[64];
    size_t n;
    while ((n = fread(chunk, 1, sizeof chunk, f)) > 0) {
        // 1. idagdag ang chunk sa dulo ng rx
        memcpy(rx + len, chunk, n);
        len += n;

        // 2. iproseso hangga't may buong packet
        while (len >= 26) {
            if (rx[0] != 0xA5 || rx[1] != 0x5A || rx[2] != 21) {
                memmove(rx, rx + 1, len - 1);   // itulak pakaliwa ng 1
                len--;
                skipped++;
                continue;
            }

            uint16_t computed = crc16_ccitt(&rx[2], 22);
            uint16_t stored   = rd_u16(&rx[24]);

            if (computed == stored) {
                good++;
                memmove(rx, rx + 26, len - 26);   // tanggalin ang buong packet
                len -= 26;
            } else {
                crc_fail++;
                skipped++;
                memmove(rx, rx + 1, len - 1);     // 1 byte lang
                len--;
            }
        }
    }

    fclose(f);
    printf("good=%u crc_fail=%u skipped=%u leftover=%zu\n",
           good, crc_fail, skipped, len);
    printf("check: %u bytes accounted\n", good * 26 + skipped + (uint32_t)len);
    return 0;
}