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

constexpr size_t kPacketLen = 26;

}  // namespace

ImuMonitor::ImuMonitor(const ImuMonitorConfig& cfg)
    : cfg_(cfg), rx_{}, rxLen_(0),
      samples_{}, sHead_(0), sCount_(0),
      events_{}, eHead_(0), eCount_(0),
      health_(Health::OK) {}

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
        if (rx_[0] != 0xA5 || rx_[1] != 0x5A || rx_[2] != 21) {
            dropFront(1);
            continue;
        }

        uint16_t computed = crc16_ccitt(&rx_[2], 22);
        uint16_t stored   = rd_u16(&rx_[24]);

        if (computed == stored) {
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
            pushSample(s);
            dropFront(kPacketLen);
        } else {
            ImuEvent e{};
            e.t_us = rd_u32(&rx_[5]);
            e.seq  = rd_u16(&rx_[3]);
            e.type = EventType::CRC_ERROR;
            e.axis = Axis::NONE;
            pushEvent(e);
            dropFront(1);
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