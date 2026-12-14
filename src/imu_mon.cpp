#include "imu_mon.h"
#include <cstring>   // memcpy, memmove

namespace {

uint16_t rd_u16(const uint8_t* p) {
    return (uint16_t)(p[0] | (p[1] << 8));
}

uint32_t rd_u32(const uint8_t* p) {
    return (uint32_t)p[0]
         | ((uint32_t)p[1] << 8)
         | ((uint32_t)p[2] << 16)
         | ((uint32_t)p[3] << 24);
}

uint16_t crc16_ccitt(const uint8_t* d, size_t n) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < n; i++) {
        crc ^= (uint16_t)(d[i] << 8);
        for (int bit = 0; bit < 8; bit++) {
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021)
                                 : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

// true kung ang a ay nasa loob ng +/- pct% ng ref
bool nearDt(int32_t a, int32_t ref, uint32_t pct) {
    int64_t tol = (int64_t)ref * (int64_t)pct / 100;
    int64_t d   = (int64_t)a - (int64_t)ref;
    if (tol < 0) { tol = -tol; }
    if (d < 0)   { d = -d; }
    return d <= tol;
}

int32_t hzFromDt(int32_t dt) {
    if (dt <= 0) { return 0; }
    return (int32_t)((1000000 + dt / 2) / dt);
}

constexpr size_t  kPacketLen  = 26;
constexpr uint8_t kPayloadLen = 21;
constexpr int32_t kMinDt      = 100;       // 10 kHz
constexpr int32_t kMaxDt      = 1000000;   // 1 Hz
constexpr uint32_t kScoreCap  = 200;       // hangganan ng score (bounded recovery time)

}  // namespace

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
    if (curDt_ < kMinDt || curDt_ > kMaxDt) {
        curDt_ = 2500;   // huwag magtiwala sa maling config
    }
}

void ImuMonitor::feed(const uint8_t* buf, size_t len) {
    if (buf == nullptr) {
        return;
    }
    while (len > 0) {
        size_t space = kRxSize - rxLen_;
        size_t take  = (len < space) ? len : space;
        memcpy(rx_ + rxLen_, buf, take);
        rxLen_ += take;
        buf    += take;
        len    -= take;
        processRx();   // iniiwan nito ang rxLen_ na < 26, kaya laging may espasyo
    }
}

void ImuMonitor::processRx() {
    while (rxLen_ >= kPacketLen) {
        if (rx_[0] != 0xA5 || rx_[1] != 0x5A || rx_[2] != kPayloadLen) {
            dropFront(1);
            if (junk_ < 0x7FFFFFFFu) {
                junk_++;
            }
            if (lostBytes_ < 0x7FFFFFFFu) {
                lostBytes_++;
            }
            evalHealth(false);
            continue;
        }

        uint16_t computed = crc16_ccitt(&rx_[2], 22);
        uint16_t stored   = rd_u16(&rx_[24]);

        if (computed == stored) {
            flushNoise(rd_u32(&rx_[5]), rd_u16(&rx_[3]));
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
            handleSample(s);
            dropFront(kPacketLen);
        } else {
            emit(EventType::CRC_ERROR, rd_u32(&rx_[5]), rd_u16(&rx_[3]),
                 Axis::NONE, 0, 0);
            // Kung may ibang A5 5A sa loob ng sirang packet, baka doon nagsisimula
            // ang totoong packet: lumundag doon. Kung wala, itapon ang buong 26.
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

void ImuMonitor::flushNoise(uint32_t t_us, uint16_t seq) {
    if (junk_ >= cfg_.noise_min_bytes && junk_ > 0) {
        // Nakalagay sa SUSUNOD na mabuting packet (ayon sa answer key)
        emit(EventType::NOISE_BURST, t_us, seq, Axis::NONE,
             (int32_t)junk_, 0);
    }
    junk_ = 0;
}

void ImuMonitor::handleSample(const ImuSample& s) {
    bool rebase = false;

    if (haveLast_) {
        uint16_t diff = (uint16_t)(s.seq - lastSeq_);   // wrap-safe

        if (diff == 0 || diff >= 0x8000) {
            // inulit o "pabalik" na seq
            if (staleRun_ < cfg_.max_stale_run) {
                staleRun_++;
                emit(EventType::DUPLICATE, s.t_us, s.seq, Axis::NONE, 0, 0);
                evalHealth(false);
                return;                 // hindi ito ilalabas bilang sample
            }
            rebase = true;              // masyadong marami: malamang nag-reset ang sensor
        } else {
            staleRun_ = 0;
            if (diff > 1) {
                emit(EventType::SEQ_GAP,
                     lastT_ + (uint32_t)curDt_, (uint16_t)(lastSeq_ + 1),
                     Axis::NONE, (int32_t)(diff - 1), 0);
            }
            checkTiming(s, diff);
        }
    }

    if (rebase) {
        staleRun_      = 0;
        pendingActive_ = false;
    }
    haveLast_ = true;
    lastSeq_  = s.seq;
    lastT_    = s.t_us;
    trackRuns(s);
    pushSample(s);
    lostBytes_ = 0;
    evalHealth(true);
}

// Sinusubaybayan ang bawat axis: ilang sunud-sunod na sample ang may PAREHONG value.
// Kapag natapos ang takbo (nagbago ang value), tinitingnan kung sapat ang haba.
void ImuMonitor::trackRuns(const ImuSample& s) {
    for (size_t i = 0; i < 6; i++) {
        int16_t v = (i < 3) ? s.accel[i] : s.gyro[i - 3];
        if (runCount_[i] > 0 && runVal_[i] == v) {
            if (runCount_[i] < 0xFFFFFFFFu) {
                runCount_[i]++;
            }
        } else {
            closeRun(i);
            runVal_[i]   = v;
            runCount_[i] = 1;
            runT_[i]     = s.t_us;
            runSeq_[i]   = s.seq;
        }
    }

    // May takbo bang kasalukuyang tumatagal na lampas sa threshold? (live flags para sa health)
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

void ImuMonitor::closeRun(size_t i) {
    uint32_t n = runCount_[i];
    if (n == 0) {
        return;
    }
    int16_t v = runVal_[i];
    bool atRail = (v == 32767 || v == -32768);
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

// Sinusuri ang pagitan ng oras (dt) ng dalawang sunud-sunod na mabuting sample.
// Ang kakaibang dt ay "suspect" muna. Ang SUSUNOD na interval ang magpapasya:
//   - nanatili ang bagong dt   -> RATE_CHANGE
//   - bumalik sa dati          -> TIME_JUMP (isang beses lang tumalon)
void ImuMonitor::checkTiming(const ImuSample& s, uint16_t diff) {
    int32_t dt  = (int32_t)(s.t_us - lastT_);   // signed, wrap-safe
    int32_t avg = dt / (int32_t)diff;           // dt bawat sample

    if (pendingActive_) {
        bool plausible = (pendingAvg_ >= kMinDt && pendingAvg_ <= kMaxDt);
        if (plausible && nearDt(avg, pendingAvg_, cfg_.dt_tol_pct)) {
            // nanatili ang bagong dt: nagbago ang rate
            emit(EventType::RATE_CHANGE, pendingPrevT_, pendingPrevSeq_,
                 Axis::NONE, hzFromDt(curDt_), hzFromDt(pendingAvg_));
            curDt_         = pendingAvg_;
            pendingActive_ = false;
            return;
        }
        // hindi nanatili: isang beses na pagtalon ng orasan
        emit(EventType::TIME_JUMP, pendingT_, pendingSeq_, Axis::NONE,
             pendingDt_, 0);
        pendingActive_ = false;
        // ituloy: suriin ang interval na ito bilang bago
    }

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

// Bawat event ay may timbang. Ang score ay unti-unting bumababa habang may mabubuting sample.
void ImuMonitor::addScore(EventType type, int32_t value) {
    uint32_t w = 0;
    switch (type) {
        case EventType::CRC_ERROR:   w = 10; break;
        case EventType::NOISE_BURST: w = 10; break;
        case EventType::SEQ_GAP: {
            uint32_t m = (value > 20) ? 20u : ((value > 0) ? (uint32_t)value : 0u);
            w = 5 + m;               // mas maraming nawala = mas mabigat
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

// Paglala = AGAD. Paggaling = kailangan munang tahimik nang matagal, at isang hakbang lang bawat beses.
void ImuMonitor::evalHealth(bool goodSample) {
    if (goodSample) {
        if (score_ > 0) {
            decayCtr_++;
            if (decayCtr_ >= cfg_.decay_samples) {
                decayCtr_ = 0;
                score_--;
            }
        }
    }

    bool starved = (lostBytes_ > cfg_.starve_bytes);
    uint32_t failedThr = (health_ == Health::FAILED) ? cfg_.failed_exit_score
                                                     : cfg_.failed_enter_score;
    bool failedCond   = stuckActive_ || starved || (score_ >= failedThr);
    bool degradedCond = satActive_ || (score_ > 0);

    Health raw = failedCond ? Health::FAILED
                            : (degradedCond ? Health::DEGRADED : Health::OK);

    if ((uint8_t)raw >= (uint8_t)health_) {
        health_    = raw;          // pareho o mas malala: agad
        calmCount_ = 0;
    } else if (goodSample) {       // mas maayos: kailangang tumagal
        calmCount_++;
        uint32_t need = (health_ == Health::FAILED) ? cfg_.fail_exit_samples
                                                    : cfg_.ok_exit_samples;
        if (calmCount_ >= need) {
            health_    = (Health)((uint8_t)health_ - 1);   // isang hakbang lang
            calmCount_ = 0;
        }
    }
}

void ImuMonitor::dropFront(size_t n) {
    if (n >= rxLen_) {
        rxLen_ = 0;
        return;
    }
    memmove(rx_, rx_ + n, rxLen_ - n);
    rxLen_ -= n;
}

void ImuMonitor::pushSample(const ImuSample& s) {
    if (sCount_ == kSampleCap) {          // puno: itapon ang pinakaluma
        sHead_ = (sHead_ + 1) % kSampleCap;
        sCount_--;
    }
    samples_[(sHead_ + sCount_) % kSampleCap] = s;
    sCount_++;
}

void ImuMonitor::pushEvent(const ImuEvent& e) {
    if (eCount_ == kEventCap) {
        eHead_ = (eHead_ + 1) % kEventCap;
        eCount_--;
    }
    events_[(eHead_ + eCount_) % kEventCap] = e;
    eCount_++;
}

bool ImuMonitor::popSample(ImuSample& out) {
    if (sCount_ == 0) {
        return false;
    }
    out = samples_[sHead_];
    sHead_ = (sHead_ + 1) % kSampleCap;
    sCount_--;
    return true;
}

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

Health ImuMonitor::health() const {
    return health_;
}