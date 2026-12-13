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
    int32_t   value;        // depende sa type: missing, dt_us, bytes, ...
    uint32_t  duration_ms;  // para sa STUCK_AXIS, SATURATION
};

struct ImuMonitorConfig {
    uint32_t nominal_dt_us = 2500;   // 400 Hz
    // dadagdagan natin ng thresholds sa susunod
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
};