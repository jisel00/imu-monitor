#include <cstdio>
#include <cstdint>

// Basahin ang 2 bytes (little-endian) simula sa p
static uint16_t rd_u16(const uint8_t* p) {
    return (uint16_t)(p[0] | (p[1] << 8));
}

// Basahin ang 4 bytes (little-endian) simula sa p
static uint32_t rd_u32(const uint8_t* p) {
    return (uint32_t)p[0]
         | ((uint32_t)p[1] << 8)
         | ((uint32_t)p[2] << 16)
         | ((uint32_t)p[3] << 24);
}

int main() {
    FILE* f = fopen("data/clean.bin", "rb");
    if (f == nullptr) {
        printf("Cannot open file\n");
        return 1;
    }

    uint8_t buf[26];
    size_t n = fread(buf, 1, 26, f);
    fclose(f);
    if (n != 26) {
        printf("Short read\n");
        return 1;
    }

    uint16_t seq  = rd_u16(&buf[3]);
    uint32_t t_us = rd_u32(&buf[5]);
    int16_t  ax   = (int16_t)rd_u16(&buf[9]);
    int16_t  ay   = (int16_t)rd_u16(&buf[11]);
    int16_t  az   = (int16_t)rd_u16(&buf[13]);
    int16_t  gx   = (int16_t)rd_u16(&buf[15]);
    int16_t  gy   = (int16_t)rd_u16(&buf[17]);
    int16_t  gz   = (int16_t)rd_u16(&buf[19]);
    int16_t  temp = (int16_t)rd_u16(&buf[21]);

    printf("seq=%u t_us=%u ax=%d ay=%d az=%d gx=%d gy=%d gz=%d temp=%d\n",
           seq, t_us, ax, ay, az, gx, gy, gz, temp);
    return 0;
}