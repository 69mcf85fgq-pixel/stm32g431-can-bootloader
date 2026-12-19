#pragma once
#include <array>
#include <chrono>
#include <cstdint>
#include <stdexcept>
#include <vector>

// Only the read-only live loop handles these. Malformed protocol replies,
// unplugged USB and permission errors remain hard failures.
struct CanUnavailable : std::runtime_error {
    using std::runtime_error::runtime_error;
};
struct QueryTimeout : CanUnavailable {
    using CanUnavailable::CanUnavailable;
};

struct Frame {
    uint16_t id{};
    uint8_t len{};
    std::array<uint8_t,8> data{};
};
struct CanLink {
    virtual ~CanLink() = default;
    virtual void send(const Frame&) = 0;
    virtual std::vector<Frame> receive(unsigned timeout_ms) = 0;
};

inline constexpr uint8_t kMaxMinor=7;
inline bool matches(const Frame& f,uint8_t seq) {
    return f.id==0x381 && f.len==4 && f.data[0]==0x81 && f.data[1]==seq &&
            f.data[2]==1 && f.data[3]<=kMaxMinor;
}

inline bool same_trial_report(const std::array<uint8_t,8>& a,const std::array<uint8_t,8>& b) {
    if(a[0]!=0x86 || b[0]!=0x86 || a[2]>1 || a[3]!=2) return false;
    for(unsigned i=2;i<8;++i) if(a[i]!=b[i]) return false;
    return true;
}

namespace classic_usb {
using Byte=uint8_t;
using Packet=std::array<Byte,64>;
struct Report {
    std::vector<Frame> frames;
    unsigned errors{};
};
// PCAN-USB classic transport used by XCAN-USB 0c72:000c. Not for PCAN-FD.
inline Packet encode(const Frame& f, Byte count) {
    if(f.len>8 || f.id>0x7ff) throw std::invalid_argument("Classic CAN SFF only");
    Packet p{2,1,f.len,Byte(f.id<<5),Byte(f.id>>3)};
    for(unsigned i=0;i<f.len;++i) p[5+i]=f.data[i];
    p.back()=count;
    return p;
}
inline Report decode(const Byte* p, size_t n) {
    if(n<2 || n>64) throw std::runtime_error("USB header size");
    Report out;
    size_t at=2;
    auto take=[&](size_t count) {
        if(count>n-at) throw std::runtime_error("truncated USB record");
        auto field=p+at;
        at+=count;
        return field;
    };
    bool first_stamp=true;
    auto timestamp=[&]() { take(first_stamp ? 2 : 1); first_stamp=false; };
    for(unsigned i=0;i<p[1];++i) {
        auto tag=*take(1);
        unsigned len=tag&15;
        if(tag&0x40) {
            auto meta=take(2);
            if(tag&0x80) timestamp();
            if(meta[0]==1) out.errors|=meta[1];
            if(meta[0]==2) len=2;
            if(meta[0]==3) len=1;
            take(len);
            continue;
        }
        bool ext=tag&0x20, rtr=tag&0x10;
        auto raw=take(ext ? 4 : 2);
        timestamp();
        if(rtr) continue;
        auto payload=take(len);
        if(raw[0]&1) { take(1); continue; } // local self reception
        if(ext || len>8) continue;
        Frame f{uint16_t((raw[0]>>5)|(uint16_t(raw[1])<<3)),Byte(len),{}};
        for(unsigned k=0;k<len;++k) f.data[k]=payload[k];
        out.frames.push_back(f);
    }
    return out;
}
}
