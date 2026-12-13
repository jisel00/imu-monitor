#include <cstdio>
#include <cstdint>

static uint16_t rd_u16(const uint8_t* p) {
    return (uint16_t)(p[0] | (p[1] << 8));
}

// CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF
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

int main() {
    FILE* f = fopen("data/clean.bin", "rb");
    if (f == nullptr) {
        printf("Cannot open file\n");
        return 1;
    }

    for (int k = 0; k < 2; k++) {
        uint8_t buf[26];
        if (fread(buf, 1, 26, f) != 26) {
            break;
        }

        // Ang CRC ay sumasaklaw sa bytes 2 hanggang 23 (22 bytes)
        uint16_t computed = crc16_ccitt(&buf[2], 22);
        uint16_t stored   = rd_u16(&buf[24]);   // TODO: basahin ang bytes 24-25 gamit ang rd_u16

        // TODO: i-print ang "OK" kung magkapareho, "BAD" kung hindi
        printf("packet %d: computed=%04x stored=%04x %s\n",
       k, computed, stored, (computed == stored) ? "OK" : "BAD");
    }

    fclose(f);
    return 0;
}