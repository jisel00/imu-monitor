#include <cstdio>    // fopen, fread, printf
#include <cstdint>   // uint8_t

int main() {
    FILE* f = fopen("data/clean.bin", "rb");
    if (f == nullptr) {
        printf("Cannot open file\n");
        return 1;
    }

    uint8_t buf[26];
    size_t n = fread(buf, 1, 26, f);
    printf("Read %zu bytes\n", n);

    for (int i = 0; i < 26; i++) {
        printf("%02x ", buf[i]);
    }
    printf("\n");

    fclose(f);
    return 0;
}