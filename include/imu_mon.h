#pragma once
#include <cstddef>
#include <cstdint>

enum class Health : uint8_t { OK = 0, DEGRADED = 1, FAILED = 2 };

enum class EventType : uint8_t {
    CRC_ERROR, SEQ_GAP, NOISE_BURST, DUPLICATE,
    TIME_JUMP, STUCK_AXIS, SATURATION, RATE_CHANGE
};

enum class Axis : uint8_t { NONE, AX, AY, AZ, GX, GY, GZ };

struct ImuSample {
    uint16_t seq;
    uint32_t t_us;
    int16_t  accel[3];   // raw counts: x, y, z
    int16_t  gyro[3];    // raw counts: x, y, z
    int16_t  temp;       // raw counts
};

struct ImuEvent {
    uint32_t  t_us;
    uint16_t  seq;
    EventType type;
    Axis      axis;
    int32_t   value;        // SEQ_GAP: missing, NOISE_BURST: bytes,
                            // TIME_JUMP: dt_us, RATE_CHANGE: old Hz
    int32_t   aux;          // RATE_CHANGE: new Hz
    uint32_t  duration_ms;  // STUCK_AXIS, SATURATION (susunod)
};

struct ImuMonitorConfig {
    uint32_t nominal_dt_us   = 2500;  // 400 Hz
    uint32_t dt_tol_pct      = 25;    // +/- % para ituring na "normal" ang dt
    uint32_t noise_min_bytes = 1;     // pinakamaliit na junk na ituturing na burst
    uint32_t max_stale_run   = 8;     // ilang sunud-sunod na duplicate bago mag-rebase
    uint32_t stuck_min_samples = 200; // 0.5 s sa 400 Hz: parehong value sa isang axis
    uint32_t sat_min_samples   = 5;   // sunud-sunod na sample sa dulo ng range

    // Health: leaky-bucket score + hysteresis
    uint32_t failed_enter_score = 100;  // score >= ito  => FAILED
    uint32_t failed_exit_score  = 40;   // kailangang bumaba rito para makaalis sa FAILED
    uint32_t decay_samples      = 10;   // -1 ang score kada ganitong dami ng mabuting sample
    uint32_t fail_exit_samples  = 800;  // 2 s na tahimik bago FAILED -> DEGRADED (400 Hz)
    uint32_t ok_exit_samples    = 1200; // 3 s na tahimik bago DEGRADED -> OK
    uint32_t starve_bytes       = 1040; // itinapon na bytes na walang mabuting packet => FAILED
};

class ImuMonitor {
public:
    explicit ImuMonitor(const ImuMonitorConfig& cfg);
    void   feed(const uint8_t* buf, size_t len);
    bool   popSample(ImuSample& out);
    size_t popEvents(ImuEvent* out, size_t max);
    Health health() const;

private:
    void processRx();
    void dropFront(size_t n);
    void handleSample(const ImuSample& s);
    void checkTiming(const ImuSample& s, uint16_t diff);
    void flushNoise(uint32_t t_us, uint16_t seq);
    void trackRuns(const ImuSample& s);
    void closeRun(size_t axis);
    void addScore(EventType type, int32_t value);
    void evalHealth(bool goodSample);
    void emit(EventType type, uint32_t t_us, uint16_t seq, Axis axis,
              int32_t value, int32_t aux, uint32_t duration_ms = 0);
    void pushSample(const ImuSample& s);
    void pushEvent(const ImuEvent& e);

    static constexpr size_t kRxSize    = 128;
    static constexpr size_t kSampleCap = 64;
    static constexpr size_t kEventCap  = 64;

    ImuMonitorConfig cfg_;
    uint8_t   rx_[kRxSize];
    size_t    rxLen_;
    ImuSample samples_[kSampleCap];
    size_t    sHead_, sCount_;
    ImuEvent  events_[kEventCap];
    size_t    eHead_, eCount_;
    Health    health_;

    // paghahanap ng sunud-sunod na samples
    bool      haveLast_;
    uint16_t  lastSeq_;
    uint32_t  lastT_;
    uint32_t  staleRun_;

    // ingay (bytes na itinapon habang naghahanap ng sync)
    uint32_t  junk_;

    // timing: kasalukuyang dt at "suspect" na interval na hinihintay ang kumpirmasyon
    int32_t   curDt_;
    bool      pendingActive_;
    int32_t   pendingDt_;     // aktwal na dt (para sa TIME_JUMP detail)
    int32_t   pendingAvg_;    // dt bawat sample (para sa paghahambing)
    uint16_t  pendingPrevSeq_;
    uint32_t  pendingPrevT_;
    uint16_t  pendingSeq_;
    uint32_t  pendingT_;

    // sunud-sunod na parehong value bawat axis (ax, ay, az, gx, gy, gz)
    int16_t   runVal_[6];
    uint32_t  runCount_[6];
    uint32_t  runT_[6];
    uint16_t  runSeq_[6];

    // health
    uint32_t  score_;          // leaky bucket ng mga kamakailang fault
    uint32_t  decayCtr_;
    uint32_t  calmCount_;      // sunud-sunod na mabuting sample na mas maayos kaysa kasalukuyang state
    uint32_t  lostBytes_;      // itinapon na bytes mula sa huling mabuting packet
    bool      stuckActive_;    // may axis na kasalukuyang stuck
    bool      satActive_;      // may axis na kasalukuyang nasa dulo ng range
};