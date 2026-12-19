#pragma once
#include "diag_batch.hpp"
#include "../firmware/staging.h"
#include <algorithm>
#include <cstdio>
#include <thread>

// Dedicated single-master bench. Every request is a two-byte read. No retry,
// no parameter changes and no sequence reuse, even across steps of a run.
namespace can_stress {
using can_diag::Clock;
using can_diag::Ms;
using can_diag::Data;
using can_diag::Group;
using can_diag::timeout_ms;
constexpr unsigned per_step=48;
static_assert(6+4*(per_step+4)+4*8+4+1<=255,"avoid reusing query IDs");

struct Counts {
    uint16_t rx, tx;
    uint8_t lost, failed;
    explicit Counts(const Data& b)
        :rx(get16(&b[2])),tx(get16(&b[4])),lost(b[6]),failed(b[7]) {}
    Counts delta(const Counts& a) const {
        Counts d=*this;
        d.rx-=a.rx; d.tx-=a.tx; d.lost-=a.lost; d.failed-=a.failed;
        return d;
    }
    bool exact(unsigned expected) const {
        return rx==expected && tx==expected && lost==0 && failed==0;
    }
};

struct Snapshot {
    uint32_t uptime;
    uint16_t peak, bad, skipped;
    Counts counts;
};
inline long long micros(Clock::duration dt) {
    return std::chrono::duration_cast<std::chrono::microseconds>(dt).count();
}
inline long long rank_us(const std::vector<long long>& sorted, unsigned pct) {
    return sorted.empty() ? -1 : sorted.at((sorted.size()*pct+99)/100-1);
}

class Bench {
    CanLink& link;
    unsigned next=1;
    unsigned stale=0;
    uint8_t send(uint8_t op) {
        if(next>255) throw std::logic_error("read budget exceeded");
        uint8_t q=uint8_t(next++);
        link.send({0x301,2,{op,q}});
        return q;
    }
    Data read(uint8_t op) {
        auto end=Clock::now()+Ms(timeout_ms);
        uint8_t q=send(op);
        while(Clock::now()<end) {
            auto fs=link.receive(5);
            if(Clock::now()>end) break;
            Data value{};
            bool ok=false;
            for(auto& f:fs) {
                if(!ok && f.id==0x381 && f.len==(op==1?4:8) &&
                   f.data[0]==(op|0x80) && f.data[1]==q) {
                    value=f.data; ok=true;
                } else ++stale;
            }
            if(ok) return value;
        }
        throw std::runtime_error("只读诊断超时，停止加压，请先用 bash run.sh status 核对节点。");
    }
    // Exactly four requests between the end of the workload and the counter
    // snapshot. 03 counts its own RX but its reply has yet to be queued.
    Snapshot snapshot() {
        auto s=read(2), p=read(4), a=read(0x0e);
        if(s[2]!=IDLE) throw std::runtime_error("节点非空闲，已停止测试。");
        return {get32(&s[4]),get16(&p[6]),get16(&a[4]),get16(&a[6]),Counts(read(3))};
    }
    // Alternate the order to reduce bias from USB scheduling and warm-up.
    // No setup, printing, version, or boot queries in the timed interval.
    void compare_fields(const Snapshot& prev) {
        long long total[2]={};
        constexpr unsigned pairs=4;
        for(unsigned i=0;i<pairs;++i) {
            long long us[2]={};
            for(unsigned j=0;j<2;++j) {
                unsigned batch=(i+j)%2;
                can_diag::Fields fields{};
                auto start=Clock::now();
                if(batch) {
                    if(!can_diag::read_fields(link,next,fields))
                        throw std::runtime_error("批量读 02～05 未全部匹配，停止对照");
                    next+=4;
                } else {
                    for(unsigned k=0;k<4;++k) fields[k]=read(uint8_t(k+2));
                }
                us[batch]=micros(Clock::now()-start);
                total[batch]+=us[batch];
                if(stale || fields[0][2]!=IDLE || fields[3][3]!=IDLE ||
                   get16(&fields[2][6])>8 || get16(&fields[2][6])<prev.peak)
                    throw std::runtime_error("对照时上报状态异常");
            }
            std::printf("  02～05 对照 %u  逐条=%lld us  四条一批=%lld us\n",i+1,us[0],us[1]);
        }
        const auto last=snapshot();
        auto d=last.counts.delta(prev.counts);
        if(stale || !d.exact(pairs*8+4) || last.bad!=prev.bad || last.skipped!=prev.skipped ||
           last.peak<prev.peak || last.peak>8 || last.uptime-prev.uptime>=0x80000000u)
            throw std::runtime_error("状态对照的节点计数或采样异常");
        std::printf("状态四项平均耗时  逐条=%.2f ms  四条一批=%.2f ms  Δrx=%u Δtx_queued=%u Δlost=%u Δfailed=%u\n",
            total[0]/(1000.0*pairs),total[1]/(1000.0*pairs),unsigned(d.rx),unsigned(d.tx),
            unsigned(d.lost),unsigned(d.failed));
    }
    bool step(unsigned width,Snapshot& prev,unsigned count=per_step) {
        std::vector<long long> times;
        times.reserve(count);
        unsigned issued=0, dup=0, stray=0, late=0, ahead=0;
        bool bad_counter=false;
        const auto start=Clock::now();
        while(issued<count) {
            Group g(next,width);
            next+=width;
            g.exchange(link);
            for(unsigned i=0;i<width;++i) {
                if(!g.seen[i]) continue;
                times.push_back(g.rtt_us[i]);
                const auto d=Counts(g.replies[i]).delta(prev.counts);
                // RX may lead the response currently being built. This
                // estimates overlap, not instantaneous FreeRTOS queue depth.
                unsigned pos=issued+i+1;
                if(d.tx!=pos || d.rx<pos || d.rx>issued+width || d.lost || d.failed)
                    bad_counter=true;
                else ahead=std::max(ahead,d.rx-pos);
            }
            issued+=width; dup+=g.dup; stray+=g.stray; late+=g.late;
            if(g.got!=width || dup || stray || late || bad_counter) {
                for(unsigned i=0;i<width;++i)
                    if(!g.seen[i]) std::printf("  未按时匹配 Q=%u\n",g.first+i);
                break;
            }
        }
        auto duration=std::max(1LL,micros(Clock::now()-start));
        std::sort(times.begin(),times.end());
        std::printf("窗口 %u  有效回复 %zu/%u  未按时匹配 %zu  重复 %u  额外帧 %u  迟到 %u\n",
            width,times.size(),issued,issued-times.size(),dup,stray,late);
        std::printf("  有效回复/秒 %.1f  主机往返(us) p50=%lld p95=%lld max=%lld  用时(us)=%lld\n",
            1e6*times.size()/duration,rank_us(times,50),rank_us(times,95),rank_us(times,100),duration);
        auto after=snapshot();
        const auto d=after.counts.delta(prev.counts);
        const auto bad=uint16_t(after.bad-prev.bad), missed=uint16_t(after.skipped-prev.skipped);
        const auto elapsed=uint32_t(after.uptime-prev.uptime);
        bool counters=!bad_counter && d.exact(issued+4);
        std::printf("  含4条只读诊断 Δrx=%u Δtx_queued=%u Δlost=%u Δfailed=%u  开机峰值=%u/8  ",
            unsigned(d.rx),unsigned(d.tx),unsigned(d.lost),unsigned(d.failed),unsigned(after.peak));
        if(counters && times.size()==issued) std::printf("本档接收领先最多=%u",ahead);
        else std::printf("计数或应答不完整，跳过领先估计");
        std::printf("  Δ异常采样=%u Δ错过周期=%u  诊断额外帧=%u  节点运行=%u ms\n",
            unsigned(bad),unsigned(missed),stale,unsigned(after.uptime));
        bool ok=times.size()==count && !dup && !stray && !late && !stale && counters &&
            !bad && !missed && elapsed<0x80000000u && after.peak>=prev.peak && after.peak<=8;
        prev=after; stale=0;
        return ok;
    }
public:
    explicit Bench(CanLink& wire):link(wire) {}
    void run() {
        auto v=read(1);
        if(v[2]!=1 || (v[3]<4 || v[3]>kMaxMinor)) throw std::runtime_error("只允许 G431 v1.4–v1.7 采样节点");
        auto b=read(6);
        if(b[2]>1 || b[3]!=0) throw std::runtime_error("启动槽未确认，跳过压测");
        auto prev=snapshot();
        if(stale || prev.peak>8) throw std::runtime_error("存在额外应答或状态异常，未加压");
        std::printf("只读查询 v1.%u %c 代次=%u  各档 %u 次  截止 %u ms  不重发\n",
            unsigned(v[3]),char('A'+b[2]),unsigned(get32(&b[4])),per_step,timeout_ms);
        std::printf("起点  运行=%u ms  rx=%u tx_queued=%u lost=%u failed=%u  开机峰值=%u/8\n",
            unsigned(prev.uptime),unsigned(prev.counts.rx),unsigned(prev.counts.tx),
            unsigned(prev.counts.lost),unsigned(prev.counts.failed),unsigned(prev.peak));
        for(unsigned w:{1u,2u,4u,8u}) {
            if(!step(w,prev)) {
                std::puts("本档出现异常，停止加压。冷却后用单请求检查能否继续通信。");
                std::this_thread::sleep_for(Ms(350));
                prev=snapshot();
                stale=0; // recovery has its own baseline
                bool recovered=step(1,prev,8);
                std::puts(recovered?"恢复检查通过，原异常仍保留。":"恢复检查未通过。");
                throw std::runtime_error("只读压力测试未全部通过");
            }
        }
        compare_fields(prev);
        auto end=read(6);
        if(stale || !std::equal(b.begin()+2,b.end(),end.begin()+2))
            throw std::runtime_error("结束时存在额外应答或启动状态变化");
        std::printf("PASS 本次 %u 条压力查询全部匹配，诊断计数一致。只覆盖上述批量及本次台架条件。\n",4*per_step);
    }
};
} // namespace can_stress
