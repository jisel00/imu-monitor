// Mga unit test para sa ImuMonitor. Walang external framework: simpleng CHECK macro.
// Ang mga test ay may kanya-kanyang layunin (tingnan ang komento sa bawat isa).
#include <cstdio>
#include <cstring>
#include "imu_mon.h"

static int g_checks = 0;
static int g_fail   = 0;
#define CHECK(cond) do { g_checks++; if (!(cond)) { g_fail++; \
    printf("  FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); } } while (0)

// ---------- tulong sa pagbuo ng stream ----------
static uint16_t crc16(const uint8_t* d, size_t n) {
    uint16_t c = 0xFFFF;
    for (size_t i = 0; i < n; i++) {
        c ^= (uint16_t)(d[i] << 8);
        for (int b = 0; b < 8; b++) {
            c = (c & 0x8000) ? (uint16_t)((c << 1) ^ 0x1021) : (uint16_t)(c << 1);
        }
    }
    return c;
}
static void put16(uint8_t* p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void put32(uint8_t* p, uint32_t v) {
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
}

struct Vals { int16_t ax, ay, az, gx, gy, gz, temp; };

// Walang magkasunod na parehong value sa bawat axis (para hindi aksidenteng "stuck")
static Vals varying(uint32_t i) {
    Vals v;
    v.ax = (int16_t)((i * 3) % 17) - 8;
    v.ay = (int16_t)((i * 5) % 19) - 9;
    v.az = (int16_t)(2048 + (int16_t)((i * 7) % 23) - 11);
    v.gx = (int16_t)((i * 3) % 11) - 5;
    v.gy = (int16_t)((i * 5) % 13) - 6;
    v.gz = (int16_t)((i * 7) % 11) - 5;
    v.temp = 3100;
    return v;
}

static void makePkt(uint8_t* p, uint16_t seq, uint32_t t, const Vals& v) {
    p[0] = 0xA5; p[1] = 0x5A; p[2] = 21;
    put16(p + 3, seq);  put32(p + 5, t);
    put16(p + 9,  (uint16_t)v.ax); put16(p + 11, (uint16_t)v.ay); put16(p + 13, (uint16_t)v.az);
    put16(p + 15, (uint16_t)v.gx); put16(p + 17, (uint16_t)v.gy); put16(p + 19, (uint16_t)v.gz);
    put16(p + 21, (uint16_t)v.temp);
    p[23] = 0;
    put16(p + 24, crc16(p + 2, 22));
}

struct Stream {
    static const size_t kCap = 400000;
    uint8_t buf[kCap];
    size_t  n;
    Stream() : n(0) {}
    void bytes(const uint8_t* b, size_t len) { if (n + len <= kCap) { memcpy(buf + n, b, len); n += len; } }
    void pkt(uint16_t seq, uint32_t t, const Vals& v) { uint8_t p[26]; makePkt(p, seq, t, v); bytes(p, 26); }
    // sunud-sunod na malinis na packets: count, simula sa seq0/t0, dt bawat sample
    void run(uint32_t count, uint16_t seq0, uint32_t t0, uint32_t dt, uint32_t idx0 = 0) {
        for (uint32_t i = 0; i < count; i++) {
            pkt((uint16_t)(seq0 + i), t0 + i * dt, varying(idx0 + i));
        }
    }
};

struct Result {
    unsigned  nSamples;
    ImuSample first[8];
    ImuSample last;
    unsigned  nEvents;
    ImuEvent  ev[512];
    unsigned  transitions;
    unsigned  downJumps;      // FAILED -> OK ng direkta (hindi dapat mangyari)
    Health    maxH;
    Health    finalH;
    unsigned  samplesNotOk;   // ilang sample ang lumabas habang hindi OK ang health
    unsigned  samplesFailed;  // ilang sample ang lumabas habang FAILED
};

static unsigned countType(const Result& r, EventType t) {
    unsigned c = 0;
    for (unsigned i = 0; i < r.nEvents; i++) { if (r.ev[i].type == t) { c++; } }
    return c;
}
static const ImuEvent* firstOf(const Result& r, EventType t) {
    for (unsigned i = 0; i < r.nEvents; i++) { if (r.ev[i].type == t) { return &r.ev[i]; } }
    return nullptr;
}

static void runStream(const Stream& s, size_t chunk, Result& r, const ImuMonitorConfig& cfg) {
    memset(&r, 0, sizeof r);
    ImuMonitor mon(cfg);
    Health lastH = mon.health();
    r.maxH = lastH;
    for (size_t off = 0; off < s.n; off += chunk) {
        size_t len = (s.n - off < chunk) ? (s.n - off) : chunk;
        mon.feed(s.buf + off, len);
        ImuSample sm;
        unsigned got = 0;
        while (mon.popSample(sm)) {
            if (r.nSamples < 8) { r.first[r.nSamples] = sm; }
            r.last = sm;
            r.nSamples++;
            got++;
        }
        ImuEvent e[16];
        size_t k;
        while ((k = mon.popEvents(e, 16)) > 0) {
            for (size_t i = 0; i < k; i++) { if (r.nEvents < 512) { r.ev[r.nEvents++] = e[i]; } }
        }
        Health h = mon.health();
        if (h != Health::OK) { r.samplesNotOk += got; }
        if (h == Health::FAILED) { r.samplesFailed += got; }
        if (h != lastH) {
            r.transitions++;
            if ((uint8_t)lastH == 2 && (uint8_t)h == 0) { r.downJumps++; }
            lastH = h;
        }
        if ((uint8_t)h > (uint8_t)r.maxH) { r.maxH = h; }
    }
    r.finalH = mon.health();
}
static void runStream(const Stream& s, size_t chunk, Result& r) {
    ImuMonitorConfig cfg;
    runStream(s, chunk, r, cfg);
}

static Stream S;     // static: walang malaking array sa stack
static Result R;

// ---------- mga test ----------

// 1. Totoong packet mula sa clean.bin: kumpirmahin ang byte layout, endianness, signed values, CRC
static void test_known_vector() {
    printf("test_known_vector\n");
    static const uint8_t p[26] = {
        0xa5,0x5a,0x15,0x7c,0x4e,0x73,0x29,0x9b,0x4e,0x0c,0x00,0xf5,0xff,0x1c,0x08,
        0xf5,0xff,0xf5,0xff,0x05,0x00,0x1c,0x0c,0x00,0x69,0x2b };
    S.n = 0; S.bytes(p, 26);
    runStream(S, 64, R);
    CHECK(R.nSamples == 1);
    CHECK(R.nEvents == 0);
    CHECK(R.first[0].seq == 20092);
    CHECK(R.first[0].t_us == 1318791539u);
    CHECK(R.first[0].accel[0] == 12);
    CHECK(R.first[0].accel[1] == -11);    // signed
    CHECK(R.first[0].accel[2] == 2076);
    CHECK(R.first[0].gyro[0] == -11);
    CHECK(R.first[0].gyro[2] == 5);
    CHECK(R.first[0].temp == 3100);
    CHECK(R.finalH == Health::OK);
}

// 2. Ingay sa unahan: hindi dapat mawala ang mabubuting packet; dapat may NOISE_BURST
static void test_resync_after_noise() {
    printf("test_resync_after_noise\n");
    S.n = 0;
    S.run(1, 100, 1000000, 2500, 0);
    static const uint8_t junk[7] = { 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77 };
    S.bytes(junk, 7);
    S.run(3, 101, 1002500, 2500, 1);
    runStream(S, 64, R);
    CHECK(R.nSamples == 4);
    CHECK(countType(R, EventType::NOISE_BURST) == 1);
    const ImuEvent* e = firstOf(R, EventType::NOISE_BURST);
    CHECK(e != nullptr && e->value == 7);
    CHECK(e != nullptr && e->seq == 101);      // nakalagay sa susunod na mabuting packet
}

// 3. Bit flip sa gitna: CRC_ERROR, hindi labas bilang sample, at hindi nawawala ang kasunod na packet
static void test_crc_error_and_recovery() {
    printf("test_crc_error_and_recovery\n");
    S.n = 0;
    S.run(1, 10, 1000000, 2500, 0);
    uint8_t bad[26]; makePkt(bad, 11, 1002500, varying(1));
    bad[18] ^= 0x02;
    S.bytes(bad, 26);
    S.run(2, 12, 1005000, 2500, 2);
    runStream(S, 64, R);
    CHECK(R.nSamples == 3);
    CHECK(countType(R, EventType::CRC_ERROR) == 1);
    CHECK(countType(R, EventType::SEQ_GAP) == 1);
    const ImuEvent* g = firstOf(R, EventType::SEQ_GAP);
    CHECK(g != nullptr && g->value == 1 && g->seq == 11);
    CHECK(countType(R, EventType::NOISE_BURST) == 0);   // ang sirang packet ay hindi "ingay"
}

// 4. Sweep: bit flip sa bawat byte (offset 3..25) ay dapat laging mahuli
static void test_every_bit_flip_detected() {
    printf("test_every_bit_flip_detected\n");
    unsigned missed = 0, total = 0;
    for (int off = 3; off <= 25; off++) {
        for (int bit = 0; bit < 8; bit++) {
            S.n = 0;
            uint8_t bad[26]; makePkt(bad, 50, 1000000, varying(0));
            bad[off] ^= (uint8_t)(1u << bit);
            S.bytes(bad, 26);
            S.run(1, 51, 1002500, 2500, 1);
            runStream(S, 64, R);
            total++;
            if (R.nSamples != 1 || countType(R, EventType::CRC_ERROR) < 1) { missed++; }
        }
    }
    CHECK(total == 184);
    CHECK(missed == 0);
}

// 5. Kahit paano ipakain ang bytes (1, 7, 64, 1000 bawat feed), pareho dapat ang resulta
static void test_chunk_size_independent() {
    printf("test_chunk_size_independent\n");
    S.n = 0;
    S.run(10, 200, 1000000, 2500, 0);
    uint8_t bad[26]; makePkt(bad, 210, 1025000, varying(10)); bad[22] ^= 0x40; S.bytes(bad, 26);
    static const uint8_t junk[9] = { 1, 2, 3, 4, 5, 6, 7, 8, 9 };
    S.bytes(junk, 9);
    S.run(10, 211, 1027500, 2500, 11);
    runStream(S, 1000, R);
    unsigned refSamples = R.nSamples, refEvents = R.nEvents;
    CHECK(refSamples == 20);
    static const size_t chunks[4] = { 1, 7, 26, 64 };
    for (int i = 0; i < 4; i++) {
        runStream(S, chunks[i], R);
        CHECK(R.nSamples == refSamples);
        CHECK(R.nEvents == refEvents);
    }
}

// 6. Wrap-safe: seq 65535 -> 0 at timestamp u32 wrap ay HINDI fault
static void test_wraparound() {
    printf("test_wraparound\n");
    S.n = 0;
    S.run(30, 65520, 0xFFFFFF00u, 2500, 0);    // dadaan sa seq wrap at timestamp wrap
    runStream(S, 64, R);
    CHECK(R.nSamples == 30);
    CHECK(R.nEvents == 0);
    CHECK(R.finalH == Health::OK);
}

// 7. Duplicate: hindi dapat bilangin bilang sample
static void test_duplicate() {
    printf("test_duplicate\n");
    S.n = 0;
    S.pkt(10, 1000000, varying(0));
    S.pkt(11, 1002500, varying(1));
    S.pkt(11, 1002500, varying(1));
    S.pkt(12, 1005000, varying(2));
    runStream(S, 64, R);
    CHECK(R.nSamples == 3);
    CHECK(countType(R, EventType::DUPLICATE) == 1);
    CHECK(countType(R, EventType::SEQ_GAP) == 0);
}

// 8. Nawawalang packets: tamang bilang ng "missing" at tamang seq/oras ng unang nawala
static void test_seq_gap() {
    printf("test_seq_gap\n");
    S.n = 0;
    S.pkt(10, 1000000, varying(0));
    S.pkt(11, 1002500, varying(1));
    S.pkt(15, 1012500, varying(5));
    runStream(S, 64, R);
    CHECK(R.nSamples == 3);
    const ImuEvent* g = firstOf(R, EventType::SEQ_GAP);
    CHECK(g != nullptr && g->value == 3);
    CHECK(g != nullptr && g->seq == 12);
    CHECK(g != nullptr && g->t_us == 1005000u);
    CHECK(countType(R, EventType::TIME_JUMP) == 0);   // may gap pero tama ang oras
}

// 9. Isang beses na pagtalon ng orasan = TIME_JUMP (hindi RATE_CHANGE), pasulong at paurong
static void test_time_jump() {
    printf("test_time_jump\n");
    S.n = 0;
    S.run(10, 100, 1000000, 2500, 0);
    S.run(10, 110, 1025000 + 500000, 2500, 10);       // tumalon ng +500 ms
    runStream(S, 64, R);
    CHECK(countType(R, EventType::TIME_JUMP) == 1);
    CHECK(countType(R, EventType::RATE_CHANGE) == 0);
    const ImuEvent* j = firstOf(R, EventType::TIME_JUMP);
    CHECK(j != nullptr && j->value == 502500);

    S.n = 0;
    S.run(10, 100, 5000000, 2500, 0);
    S.run(10, 110, 5025000 - 250000, 2500, 10);       // paurong
    runStream(S, 64, R);
    j = firstOf(R, EventType::TIME_JUMP);
    CHECK(j != nullptr && j->value == -247500);
    CHECK(countType(R, EventType::RATE_CHANGE) == 0);
}

// 10. Nanatiling bagong pagitan = RATE_CHANGE (400 -> 200 -> 400), hindi TIME_JUMP
static void test_rate_change() {
    printf("test_rate_change\n");
    S.n = 0;
    S.run(10, 100, 1000000, 2500, 0);       // 400 Hz
    S.run(20, 110, 1025000, 5000, 10);      // 200 Hz
    S.run(10, 130, 1025000 + 20 * 5000, 2500, 30);   // balik sa 400 Hz
    runStream(S, 64, R);
    CHECK(countType(R, EventType::RATE_CHANGE) == 2);
    CHECK(countType(R, EventType::TIME_JUMP) == 0);
    const ImuEvent* a = firstOf(R, EventType::RATE_CHANGE);
    CHECK(a != nullptr && a->value == 400 && a->aux == 200);
}

// helper: stuck/saturation stream
static void buildAxisRun(uint32_t runLen, int axis, int16_t value) {
    S.n = 0;
    uint32_t total = 20 + runLen + 20;
    for (uint32_t i = 0; i < total; i++) {
        Vals v = varying(i);
        if (i >= 20 && i < 20 + runLen) {
            if (axis == 0) { v.az = value; } else { v.gy = value; }
        }
        S.pkt((uint16_t)(100 + i), 1000000 + i * 2500, v);
    }
}

// 11. Stuck axis: 199 sample = wala; 200 sample = may event (hangganan ng threshold)
static void test_stuck_threshold() {
    printf("test_stuck_threshold\n");
    buildAxisRun(199, 1, -71);
    runStream(S, 64, R);
    CHECK(countType(R, EventType::STUCK_AXIS) == 0);
    CHECK(R.maxH != Health::FAILED);                   // 199 pa lang: hindi pa FAILED

    buildAxisRun(200, 1, -71);
    runStream(S, 64, R);
    CHECK(countType(R, EventType::STUCK_AXIS) == 1);
    const ImuEvent* e = firstOf(R, EventType::STUCK_AXIS);
    CHECK(e != nullptr && e->axis == Axis::GY && e->value == -71);
    CHECK(e != nullptr && e->duration_ms == 500);
    CHECK(e != nullptr && e->seq == 120);              // simula ng takbo
    CHECK(R.maxH == Health::FAILED);                   // 200 na: FAILED habang tumatagal
}

// 12. Saturation: 4 sample = wala; 5 = meron; pati negatibong dulo
static void test_saturation_threshold() {
    printf("test_saturation_threshold\n");
    buildAxisRun(4, 0, 32767);
    runStream(S, 64, R);
    CHECK(countType(R, EventType::SATURATION) == 0);
    CHECK(countType(R, EventType::STUCK_AXIS) == 0);   // hindi dapat magdoble ng uri

    buildAxisRun(5, 0, 32767);
    runStream(S, 64, R);
    CHECK(countType(R, EventType::SATURATION) == 1);
    CHECK(countType(R, EventType::STUCK_AXIS) == 0);

    buildAxisRun(5, 0, -32768);
    runStream(S, 64, R);
    const ImuEvent* e = firstOf(R, EventType::SATURATION);
    CHECK(e != nullptr && e->axis == Axis::AZ && e->value == -32768);
}

// 13. Health: isang fault -> DEGRADED lang, bumabalik sa OK, dalawang transition lang
static void test_health_single_fault() {
    printf("test_health_single_fault\n");
    S.n = 0;
    S.run(500, 100, 1000000, 2500, 0);
    uint8_t bad[26]; makePkt(bad, 600, 2250000, varying(500)); bad[18] ^= 1; S.bytes(bad, 26);
    S.run(3000, 601, 2252500, 2500, 501);
    runStream(S, 64, R);
    CHECK(R.maxH == Health::DEGRADED);
    CHECK(R.finalH == Health::OK);
    CHECK(R.transitions == 2);
    CHECK(R.samplesNotOk >= 1200);     // dwell: hindi agad bumabalik sa OK
    CHECK(R.samplesNotOk <= 2000);     // pero hindi rin habambuhay
}

// 14. Health: dalawang fault na magkalapit = ISANG episode (walang flicker)
static void test_health_no_flicker() {
    printf("test_health_no_flicker\n");
    S.n = 0;
    S.run(500, 100, 1000000, 2500, 0);
    uint8_t bad[26];
    makePkt(bad, 600, 2250000, varying(500)); bad[18] ^= 1; S.bytes(bad, 26);
    S.run(400, 601, 2252500, 2500, 501);
    makePkt(bad, 1001, 3252500, varying(901)); bad[18] ^= 1; S.bytes(bad, 26);
    S.run(3000, 1002, 3255000, 2500, 902);
    runStream(S, 64, R);
    CHECK(R.transitions == 2);
    CHECK(R.finalH == Health::OK);
}

// 15. Health: stuck axis = FAILED, tapos gumagaling ng isang hakbang lang bawat beses
static void test_health_stuck_fails_then_recovers() {
    printf("test_health_stuck_fails_then_recovers\n");
    S.n = 0;
    uint32_t total = 300 + 1000 + 4000;
    for (uint32_t i = 0; i < total; i++) {
        Vals v = varying(i);
        if (i >= 300 && i < 1300) { v.gy = -71; }
        S.pkt((uint16_t)(100 + i), 1000000 + i * 2500, v);
    }
    runStream(S, 64, R);
    CHECK(R.maxH == Health::FAILED);
    CHECK(R.finalH == Health::OK);
    CHECK(R.downJumps == 0);
    CHECK(R.transitions == 3);          // OK->FAILED, FAILED->DEGRADED, DEGRADED->OK
}

// 16. Health: sunud-sunod na sira ng packet = FAILED
static void test_health_burst_fails() {
    printf("test_health_burst_fails\n");
    S.n = 0;
    S.run(100, 100, 1000000, 2500, 0);
    for (int i = 0; i < 15; i++) {
        uint8_t bad[26]; makePkt(bad, (uint16_t)(200 + i), 1250000 + i * 2500, varying(100 + i));
        bad[18] ^= 1; S.bytes(bad, 26);
    }
    S.run(5000, 215, 1287500, 2500, 115);
    runStream(S, 64, R);
    CHECK(R.maxH == Health::FAILED);
    CHECK(R.finalH == Health::OK);
    CHECK(R.downJumps == 0);
    // Hysteresis: FAILED hanggang bumaba ang score sa ibaba ng 40 (hindi 100), dagdag ang 800-sample dwell
    CHECK(R.samplesFailed >= 1900);
    CHECK(R.samplesFailed <= 2400);
}

// 17. Hostile input: random bytes, puro header, puro 0xFF, puro 0xA5, hindi dapat mag-crash
static void test_hostile_input() {
    printf("test_hostile_input\n");
    uint32_t x = 12345;
    S.n = 0;
    for (size_t i = 0; i < 100000; i++) { x = x * 1664525u + 1013904223u; uint8_t b = (uint8_t)(x >> 24); S.bytes(&b, 1); }
    runStream(S, 64, R);
    CHECK(R.nSamples == 0);
    CHECK(R.finalH == Health::FAILED);

    S.n = 0;
    static const uint8_t hdr[3] = { 0xA5, 0x5A, 0x15 };
    for (int i = 0; i < 30000; i++) { S.bytes(hdr, 3); }
    runStream(S, 64, R);
    CHECK(R.nSamples == 0);
    CHECK(R.finalH == Health::FAILED);

    S.n = 0;
    for (int i = 0; i < 20000; i++) { uint8_t b = 0xA5; S.bytes(&b, 1); }
    runStream(S, 17, R);
    CHECK(R.nSamples == 0);

    S.n = 0;
    for (int i = 0; i < 20000; i++) { uint8_t b = 0xFF; S.bytes(&b, 1); }
    runStream(S, 64, R);
    CHECK(R.nSamples == 0);
}

// 18. Hindi nakakasunod ang consumer: bounded ang pila, itinatapon ang pinakaluma, walang crash
static void test_queue_overflow_is_bounded() {
    printf("test_queue_overflow_is_bounded\n");
    S.n = 0;
    S.run(200, 1000, 1000000, 2500, 0);
    ImuMonitorConfig cfg;
    ImuMonitor mon(cfg);
    mon.feed(S.buf, S.n);           // isang bagsak, walang drain
    unsigned n = 0; ImuSample s, lastS; lastS.seq = 0;
    while (mon.popSample(s)) { n++; lastS = s; }
    CHECK(n <= 64);
    CHECK(n > 0);
    CHECK(lastS.seq == (uint16_t)(1000 + 199));     // pinakabago ang natira
}

// 19. Maling gamit ng interface: nullptr, 0 haba, max=0, maling config
static void test_api_misuse() {
    printf("test_api_misuse\n");
    ImuMonitorConfig cfg;
    cfg.nominal_dt_us = 0;          // walang saysay na config
    cfg.dt_tol_pct = 0;
    ImuMonitor mon(cfg);
    mon.feed(nullptr, 10);
    uint8_t b = 0;
    mon.feed(&b, 0);
    CHECK(mon.popEvents(nullptr, 5) == 0);
    ImuEvent e[1];
    CHECK(mon.popEvents(e, 0) == 0);
    ImuSample s;
    CHECK(!mon.popSample(s));
    CHECK(mon.health() == Health::OK);

    S.n = 0;
    S.run(50, 1, 1000000, 2500, 0);
    runStream(S, 64, R, cfg);
    CHECK(R.nSamples == 50);
}

int main() {
    test_known_vector();
    test_resync_after_noise();
    test_crc_error_and_recovery();
    test_every_bit_flip_detected();
    test_chunk_size_independent();
    test_wraparound();
    test_duplicate();
    test_seq_gap();
    test_time_jump();
    test_rate_change();
    test_stuck_threshold();
    test_saturation_threshold();
    test_health_single_fault();
    test_health_no_flicker();
    test_health_stuck_fails_then_recovers();
    test_health_burst_fails();
    test_hostile_input();
    test_queue_overflow_is_bounded();
    test_api_misuse();
    printf("\n%d checks, %d failed\n", g_checks, g_fail);
    return g_fail == 0 ? 0 : 1;
}