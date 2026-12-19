#pragma once
#include "transport.hpp"
#include <algorithm>

namespace can_diag {
using Clock = std::chrono::steady_clock;
using Ms = std::chrono::milliseconds;
using Data = std::array<uint8_t,8>;
using Fields = std::array<Data,4>;
constexpr unsigned max_window=8;
constexpr unsigned timeout_ms=300;

// The host might get several replies in one USB read, in any order.
// Only the first timely match for each issued ID can complete that request.
struct Group {
    unsigned first, size, got=0, dup=0, stray=0, late=0;
    std::array<Data,max_window> replies{};
    std::array<long long,max_window> rtt_us{};
    std::array<bool,max_window> seen{};
    std::array<Clock::time_point,max_window> sent{};
    enum Kind { Counters, Details };
    Kind kind;
    explicit Group(unsigned start,unsigned n,Kind k=Counters):first(start),size(n),kind(k) {
        if(kind==Details && n!=4) throw std::invalid_argument("status requires exactly four fields");
        if(!n || n>max_window || start>256-n) throw std::invalid_argument("bad read window");
    }
    uint8_t op(unsigned i) const { return kind==Details?uint8_t(2+i):uint8_t(3); }
    int accept(const Frame& f, Clock::time_point now) {
        auto& b=f.data;
        if(f.id!=0x381 || f.len!=8 || b[1]<first || b[1]>=first+size) {
            ++stray; return -1;
        }
        unsigned i=b[1]-first;
        if(b[0]!=(op(i)|0x80)) {++stray; return -1;}
        if(seen[i]) {++dup; return -1;}
        if(now-sent[i]>Ms(timeout_ms)) {++late; return -1;}
        replies[i]=b;
        rtt_us[i]=std::chrono::duration_cast<std::chrono::microseconds>(now-sent[i]).count();
        seen[i]=true; ++got;
        return int(i);
    }
    bool exchange(CanLink& link) {
        for(unsigned i=0;i<size;++i) {
            sent[i]=Clock::now();
            link.send({0x301,2,{op(i),uint8_t(first+i)}});
        }
        while(got<size && Clock::now()<sent[size-1]+Ms(timeout_ms)) {
            auto frames=link.receive(5);
            auto now=Clock::now();
            for(auto& f:frames) accept(f,now);
        }
        return got==size && !dup && !stray && !late;
    }
};

// Independent status reads only (02..05). Never pipeline uploads, installs,
// or the sensor's multi-frame snapshot, all of which have ordering rules.
inline bool read_fields(CanLink& link,unsigned first,Fields& out) {
    Group g(first,4,Group::Details);
    if(!g.exchange(link)) return false;
    std::copy_n(g.replies.begin(),out.size(),out.begin());
    return true;
}
} // namespace can_diag
