#include "imu_mon.h"
#include <cstring>   // memcpy, memmove for fixed-buffer byte operations

namespace {

// Read a 16-bit unsigned integer in little-endian byte order (p[0] = LSB, p[1] = MSB)
uint16_t rd_u16(const uint8_t* p) {
    return (uint16_t)(p[0] | (p[1] << 8));
}

// Read a 32-bit unsigned integer in little-endian byte order (p[0] = lowest byte)
uint32_t rd_u32(const uint8_t* p) {
    return (uint32_t)p[0]
         | ((uint32_t)p[1] << 8)
         | ((uint32_t)p[2] << 16)
         | ((uint32_t)p[3] << 24);
}

// Compute CRC-16/CCITT-FALSE (init = 0xFFFF, poly = 0x1021, no input/output reflection)
uint16_t crc16_ccitt(const uint8_t* d, size_t n) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < n; i++) {
        // XOR the next byte into the upper 8 bits of the CRC register
        crc ^= (uint16_t)(d[i] << 8);
        for (int bit = 0; bit < 8; bit++) {
            // Shift left; if MSB (0x8000) is set, XOR with polynomial 0x1021
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021)
                                 : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

// Return true if interval 'a' is within +/- pct% of reference interval 'ref'
bool nearDt(int32_t a, int32_t ref, uint32_t pct) {
    // Use int64_t to avoid overflow during multiplication
    int64_t tol = (int64_t)ref * (int64_t)pct / 100;
    int64_t d   = (int64_t)a - (int64_t)ref;
    if (tol < 0) { tol = -tol; }
    if (d < 0)   { d = -d; }   // absolute difference |a - ref|
    return d <= tol;
}

// Convert sample interval in microseconds (dt) to rounded frequency in Hz
int32_t hzFromDt(int32_t dt) {
    if (dt <= 0) { return 0; }
    return (int32_t)((1000000 + dt / 2) / dt);
}

constexpr size_t   kPacketLen  = 26;        // Total byte length of one IMU packet
constexpr uint8_t  kPayloadLen = 21;        // Expected LEN header byte value (bytes 3..23)
constexpr int32_t  kMinDt      = 100;       // Fastest allowed period: 100 us (10 kHz)
constexpr int32_t  kMaxDt      = 1000000;   // Slowest allowed period: 1,000,000 us (1 Hz)
constexpr uint32_t kScoreCap   = 200;       // Cap fault score for bounded recovery time

}  // namespace

// Initialize fixed buffers, ring-buffer state, and monitor tracking variables without heap allocation
ImuMonitor::ImuMonitor(const ImuMonitorConfig& cfg)
    : cfg_(cfg), rx_{}, rxLen_(0),
      samples_{}, sHead_(0), sCount_(0),
      events_{}, eHead_(0), eCount_(0),
      health_(Health::OK),
      haveLast_(false), lastSeq_(0), lastT_(0), staleRun_(0),
      junk_(0),
      curDt_((int32_t)cfg.nominal_dt_us),
      pendingActive_(false), pendingDt_(0), pendingAvg_(0),
      pendingPrevSeq_(0), pendingPrevT_(0), pendingSeq_(0), pendingT_(0),
      runVal_{}, runCount_{}, runT_{}, runSeq_{},
      score_(0), decayCtr_(0), calmCount_(0), lostBytes_(0),
      stuckActive_(false), satActive_(false) {
    // Fall back to 2500 us (400 Hz) if configured nominal_dt_us is outside valid bounds
    if (curDt_ < kMinDt || curDt_ > kMaxDt) {
        curDt_ = 2500;   // do not trust invalid config
    }
}

// Accept incoming byte chunks, copy into fixed RX buffer, and parse available packets
void ImuMonitor::feed(const uint8_t* buf, size_t len) {
    if (buf == nullptr) {
        return;
    }
    while (len > 0) {
        size_t space = kRxSize - rxLen_;         // Available room in fixed RX buffer
        size_t take  = (len < space) ? len : space;
        memcpy(rx_ + rxLen_, buf, take);         // Copy chunk into RX buffer
        rxLen_ += take;
        buf    += take;
        len    -= take;
        processRx();   // Leaves rxLen_ < 26, ensuring space remains for subsequent feeds
    }
}

// Frame packets, verify CRC, and recover from noise or corrupted frames
void ImuMonitor::processRx() {
    while (rxLen_ >= kPacketLen) {
        // Check sync header (0xA5, 0x5A) and payload length byte (21)
        if (rx_[0] != 0xA5 || rx_[1] != 0x5A || rx_[2] != kPayloadLen) {
            dropFront(1);                        // Shift by 1 byte to search for next sync
            if (junk_ < 0x7FFFFFFFu) {           // Count unframed byte as noise (saturating)
                junk_++;
            }
            if (lostBytes_ < 0x7FFFFFFFu) {      // Track stream byte loss
                lostBytes_++;
            }
            evalHealth(false);                   // No good sample produced on this step
            continue;
        }

        // Compute CRC over 22 bytes starting at &rx_[2] through FLG, and read stored CRC at bytes 24..25
        uint16_t computed = crc16_ccitt(&rx_[2], 22);
        uint16_t stored   = rd_u16(&rx_[24]);

        if (computed == stored) {
            // Flush any accumulated pre-packet noise attributed to this next valid packet
            flushNoise(rd_u32(&rx_[5]), rd_u16(&rx_[3]));

            // Decode sample fields according to the 26-byte packet layout
            ImuSample s{};
            s.seq      = rd_u16(&rx_[3]);
            s.t_us     = rd_u32(&rx_[5]);
            s.accel[0] = (int16_t)rd_u16(&rx_[9]);
            s.accel[1] = (int16_t)rd_u16(&rx_[11]);
            s.accel[2] = (int16_t)rd_u16(&rx_[13]);
            s.gyro[0]  = (int16_t)rd_u16(&rx_[15]);
            s.gyro[1]  = (int16_t)rd_u16(&rx_[17]);
            s.gyro[2]  = (int16_t)rd_u16(&rx_[19]);
            s.temp     = (int16_t)rd_u16(&rx_[21]);

            handleSample(s);                     // Validate sequence, timing, runs, and enqueue sample
            dropFront(kPacketLen);               // Consume processed 26-byte packet
        } else {
            // CRC mismatch: emit CRC_ERROR event
            emit(EventType::CRC_ERROR, rd_u32(&rx_[5]), rd_u16(&rx_[3]),
                 Axis::NONE, 0, 0);

            // Jump to an earlier embedded 0xA5 0x5A sync if present inside the corrupt window;
            // otherwise discard the full 26 bytes.
            size_t skip = kPacketLen;
            for (size_t i = 1; i + 1 < kPacketLen; i++) {
                if (rx_[i] == 0xA5 && rx_[i + 1] == 0x5A) {
                    skip = i;
                    break;
                }
            }
            dropFront(skip);
            if (lostBytes_ < 0x7FFFFFFFu) {
                lostBytes_ += (uint32_t)skip;
            }
            evalHealth(false);
        }
    }
}

// Emit a NOISE_BURST event when accumulated junk bytes reach noise_min_bytes
void ImuMonitor::flushNoise(uint32_t t_us, uint16_t seq) {
    if (junk_ >= cfg_.noise_min_bytes && junk_ > 0) {
        // Emitted on the following valid packet per specification
        emit(EventType::NOISE_BURST, t_us, seq, Axis::NONE,
             (int32_t)junk_, 0);
    }
    junk_ = 0;   // Reset junk byte counter after flushing
}

// Validate sequence numbers, handle duplicates/resets and gaps, check timing, and store valid sample
void ImuMonitor::handleSample(const ImuSample& s) {
    bool rebase = false;

    if (haveLast_) {
        // Wrap-safe 16-bit sequence delta (handles 65535 -> 0 rollover)
        uint16_t diff = (uint16_t)(s.seq - lastSeq_);

        if (diff == 0 || diff >= 0x8000) {
            // Duplicate or backwards/stale sequence number
            if (staleRun_ < cfg_.max_stale_run) {
                staleRun_++;
                emit(EventType::DUPLICATE, s.t_us, s.seq, Axis::NONE, 0, 0);
                evalHealth(false);
                return;                 // Do not emit stale/duplicate sample into sample queue
            }
            rebase = true;              // Repeated stale seq indicates likely sensor reset/rebase
        } else {
            staleRun_ = 0;
            if (diff > 1) {
                // One or more sequence numbers were skipped
                emit(EventType::SEQ_GAP,
                     lastT_ + (uint32_t)curDt_, (uint16_t)(lastSeq_ + 1),
                     Axis::NONE, (int32_t)(diff - 1), 0);
            }
            checkTiming(s, diff);       // Inspect timestamp delta for TIME_JUMP or RATE_CHANGE
        }
    }

    if (rebase) {
        staleRun_      = 0;
        pendingActive_ = false;         // Clear any pending timing hypothesis across rebase
    }
    haveLast_ = true;
    lastSeq_  = s.seq;
    lastT_    = s.t_us;
    trackRuns(s);                       // Update per-axis constant/rail sample runs
    pushSample(s);                      // Push sample into fixed ring buffer
    lostBytes_ = 0;                     // Valid sample received; clear byte-loss counter
    evalHealth(true);                   // Update health state with goodSample = true
}

// Track consecutive identical readings across the 6 axes (3 accel + 3 gyro).
// When an axis value changes, close the previous run and evaluate its length.
void ImuMonitor::trackRuns(const ImuSample& s) {
    for (size_t i = 0; i < 6; i++) {
        int16_t v = (i < 3) ? s.accel[i] : s.gyro[i - 3];
        if (runCount_[i] > 0 && runVal_[i] == v) {
            if (runCount_[i] < 0xFFFFFFFFu) {
                runCount_[i]++;         // Value unchanged: increment consecutive sample count
            }
        } else {
            closeRun(i);                // Value changed: finalize prior run
            runVal_[i]   = v;           // Start new run with current sample
            runCount_[i] = 1;
            runT_[i]     = s.t_us;
            runSeq_[i]   = s.seq;
        }
    }

    // Update live flags for active runs that already exceed saturation or stuck thresholds
    stuckActive_ = false;
    satActive_   = false;
    for (size_t i = 0; i < 6; i++) {
        bool atRail = (runVal_[i] == 32767 || runVal_[i] == -32768);
        if (atRail) {
            if (runCount_[i] >= cfg_.sat_min_samples) {
                satActive_ = true;
            }
        } else if (runCount_[i] >= cfg_.stuck_min_samples) {
            stuckActive_ = true;
        }
    }
}

// Emit SATURATION or STUCK_AXIS when a completed run meets its sample threshold
void ImuMonitor::closeRun(size_t i) {
    uint32_t n = runCount_[i];
    if (n == 0) {
        return;
    }
    int16_t v = runVal_[i];
    bool atRail = (v == 32767 || v == -32768);
    // Approximate run duration in milliseconds using active sample period curDt_
    uint32_t ms = (uint32_t)(((uint64_t)n * (uint64_t)curDt_) / 1000u);
    Axis ax = (Axis)(i + 1);   // Axis::AX = 1 ... Axis::GZ = 6

    if (atRail) {
        if (n >= cfg_.sat_min_samples) {
            emit(EventType::SATURATION, runT_[i], runSeq_[i], ax, v, 0, ms);
        }
    } else if (n >= cfg_.stuck_min_samples) {
        emit(EventType::STUCK_AXIS, runT_[i], runSeq_[i], ax, v, 0, ms);
    }
}

// Inspect timestamp interval (dt) between consecutive valid samples using two-step confirmation:
//   - persistent new dt -> RATE_CHANGE (updates curDt_)
//   - single-step anomaly -> TIME_JUMP
void ImuMonitor::checkTiming(const ImuSample& s, uint16_t diff) {
    int32_t dt  = (int32_t)(s.t_us - lastT_);   // Signed, wrap-safe timestamp delta
    int32_t avg = dt / (int32_t)diff;           // Per-sample interval across sequence span

    if (pendingActive_) {
        bool plausible = (pendingAvg_ >= kMinDt && pendingAvg_ <= kMaxDt);
        if (plausible && nearDt(avg, pendingAvg_, cfg_.dt_tol_pct)) {
            // New interval persisted: confirm sample rate change
            emit(EventType::RATE_CHANGE, pendingPrevT_, pendingPrevSeq_,
                 Axis::NONE, hzFromDt(curDt_), hzFromDt(pendingAvg_));
            curDt_         = pendingAvg_;
            pendingActive_ = false;
            return;
        }
        // Did not persist: treat prior interval as a single timestamp jump
        emit(EventType::TIME_JUMP, pendingT_, pendingSeq_, Axis::NONE,
             pendingDt_, 0);
        pendingActive_ = false;
        // Continue and evaluate the current interval as a new candidate
    }

    // Mark interval as pending suspect if outside tolerance of current nominal period curDt_
    if (!nearDt(avg, curDt_, cfg_.dt_tol_pct)) {
        pendingActive_  = true;
        pendingDt_      = dt;
        pendingAvg_     = avg;
        pendingPrevSeq_ = lastSeq_;
        pendingPrevT_   = lastT_;
        pendingSeq_     = s.seq;
        pendingT_       = s.t_us;
    }
}

// Create an ImuEvent, push it to the event ring buffer, and apply its fault weight to score_
void ImuMonitor::emit(EventType type, uint32_t t_us, uint16_t seq, Axis axis,
                      int32_t value, int32_t aux, uint32_t duration_ms) {
    ImuEvent e{};
    e.duration_ms = duration_ms;
    e.t_us  = t_us;
    e.seq   = seq;
    e.type  = type;
    e.axis  = axis;
    e.value = value;
    e.aux   = aux;
    pushEvent(e);
    addScore(type, value);
}

// Add weighted penalty for each event type, capped at kScoreCap
void ImuMonitor::addScore(EventType type, int32_t value) {
    uint32_t w = 0;
    switch (type) {
        case EventType::CRC_ERROR:   w = 10; break;
        case EventType::NOISE_BURST: w = 10; break;
        case EventType::SEQ_GAP: {
            // Clamp extra gap penalty to at most 20 so large gaps stay bounded
            uint32_t m = (value > 20) ? 20u : ((value > 0) ? (uint32_t)value : 0u);
            w = 5 + m;               // larger gap = higher weight
            break;
        }
        case EventType::DUPLICATE:   w = 3;  break;
        case EventType::TIME_JUMP:   w = 30; break;
        case EventType::RATE_CHANGE: w = 20; break;
        case EventType::STUCK_AXIS:  w = 10; break;
        case EventType::SATURATION:  w = 10; break;
    }
    score_ += w;
    if (score_ > kScoreCap) {
        score_ = kScoreCap;
    }
}

// Degradation applies immediately; recovery requires sustained good samples and steps down one level at a time
void ImuMonitor::evalHealth(bool goodSample) {
    // Decay fault score by 1 after cfg_.decay_samples valid samples
    if (goodSample) {
        if (score_ > 0) {
            decayCtr_++;
            if (decayCtr_ >= cfg_.decay_samples) {
                decayCtr_ = 0;
                score_--;
            }
        }
    }

    // Evaluate raw health condition from active runs, byte starvation, and fault score
    bool starved = (lostBytes_ > cfg_.starve_bytes);
    uint32_t failedThr = (health_ == Health::FAILED) ? cfg_.failed_exit_score
                                                     : cfg_.failed_enter_score;
    bool failedCond   = stuckActive_ || starved || (score_ >= failedThr);
    bool degradedCond = satActive_ || (score_ > 0);

    Health raw = failedCond ? Health::FAILED
                            : (degradedCond ? Health::DEGRADED : Health::OK);

    if ((uint8_t)raw >= (uint8_t)health_) {
        // Equal or worse health state takes effect immediately
        health_    = raw;
        calmCount_ = 0;
    } else if (goodSample) {
        // Improving health state requires consecutive calm samples before stepping down by one level
        calmCount_++;
        uint32_t need = (health_ == Health::FAILED) ? cfg_.fail_exit_samples
                                                    : cfg_.ok_exit_samples;
        if (calmCount_ >= need) {
            health_    = (Health)((uint8_t)health_ - 1);   // step down one state at a time
            calmCount_ = 0;
        }
    }
}

// Discard the first 'n' bytes from rx_ and shift remaining bytes forward
void ImuMonitor::dropFront(size_t n) {
    if (n >= rxLen_) {
        rxLen_ = 0;
        return;
    }
    memmove(rx_, rx_ + n, rxLen_ - n);   // memmove handles overlapping source and destination ranges
    rxLen_ -= n;
}

// Append sample to fixed ring buffer, overwriting oldest entry when full
void ImuMonitor::pushSample(const ImuSample& s) {
    if (sCount_ == kSampleCap) {          // buffer full: evict oldest sample
        sHead_ = (sHead_ + 1) % kSampleCap;
        sCount_--;
    }
    samples_[(sHead_ + sCount_) % kSampleCap] = s;
    sCount_++;
}

// Append event to fixed ring buffer, overwriting oldest entry when full
void ImuMonitor::pushEvent(const ImuEvent& e) {
    if (eCount_ == kEventCap) {
        eHead_ = (eHead_ + 1) % kEventCap;
        eCount_--;
    }
    events_[(eHead_ + eCount_) % kEventCap] = e;
    eCount_++;
}

// Pop oldest queued sample; returns false if the sample buffer is empty
bool ImuMonitor::popSample(ImuSample& out) {
    if (sCount_ == 0) {
        return false;
    }
    out = samples_[sHead_];
    sHead_ = (sHead_ + 1) % kSampleCap;
    sCount_--;
    return true;
}

// Pop up to 'max' queued events into 'out' and return the number of events popped
size_t ImuMonitor::popEvents(ImuEvent* out, size_t max) {
    if (out == nullptr) {
        return 0;
    }
    size_t n = 0;
    while (n < max && eCount_ > 0) {
        out[n++] = events_[eHead_];
        eHead_ = (eHead_ + 1) % kEventCap;
        eCount_--;
    }
    return n;
}

// Return current health state
Health ImuMonitor::health() const {
    return health_;
}
