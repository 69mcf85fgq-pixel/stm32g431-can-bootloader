#pragma once
#include "transport.hpp"
#include "link_health.hpp"
#include "../firmware/staging.h"
#include <cstdio>
#include <thread>

// In test mode the device still transmits normally. Discard only the matched
// 0x88 response inside this wrapper. The normal 300 ms timeout remains active.
class MonitorWire : public CanLink {
    CanLink& link;
    unsigned reads=0;
    bool mute=false;
    uint8_t token=0;
public:
    unsigned ignored=0;
    explicit MonitorWire(CanLink& l):link(l) {}
    void send(const Frame& f) override {
        if(f.id==0x301 && f.len==2 && f.data[0]==8) {
            ++reads; mute=reads>=4 && reads<=6; token=f.data[1];
        } else mute=false;
        link.send(f);
    }
    std::vector<Frame> receive(unsigned ms) override {
        auto frames=link.receive(ms);
        if(!mute) return frames;
        for(auto it=frames.begin();it!=frames.end();) {
            if(it->id==0x381 && it->len==8 && it->data[0]==0x88 && it->data[1]==token) {
                ++ignored;
                it=frames.erase(it);
                std::puts("  [主机注入] 忽略一次真实回复");
            } else ++it;
        }
        return frames;
    }
};

template<class Query>
void monitor_link(Query rpc,MonitorWire *test) {
    using Clock=std::chrono::steady_clock;
    LinkHealth health;
    auto start=Clock::now();
    const unsigned rounds=test?10:24;
    if(test) std::puts("测试模式，模拟漏收 3 个回复，实物保持连接");
    else std::printf("连续观察 %u 轮，间隔 500 ms，连续 %u 轮未收到完整回复才判定中断\n",
                     rounds,LinkHealth::outage_threshold);
    for(unsigned i=0;i<rounds;++i) {
        std::this_thread::sleep_until(start+std::chrono::milliseconds(500*i));
        uint8_t q=uint8_t(0x60+i);
        try {
            auto r=rpc(8,q), b=rpc(9,q), t=rpc(2,q);
            unsigned code=b[6];
            uint16_t seq=get16(&r[2]);
            if(seq!=get16(&b[2])) throw std::runtime_error("监测收到不一致的样本序号");
            const uint32_t uptime=get32(&t[4]);
            health.observe(uptime,seq,get16(&b[4]),code);
            std::printf("%02u  %s  样本 #%u  节点运行 %u ms",i+1,health.name(),seq,uptime);
            if(health.state==LinkHealth::SampleFault) std::printf("  样本状态=%u\n",code);
            else {
                int raw=get16(&r[4]);
                std::printf("  %.1f °C\n",(raw>32767?raw-65536:raw)/10.0);
            }
        } catch(const QueryTimeout&) {
            health.timeout();
            std::printf("%02u  %s  连续 %u 轮未收到完整回复\n",i+1,health.name(),health.misses);
        }
        if(test) {
            const auto expected=i==3 || i==4 ? LinkHealth::Suspect :
                i==5 ? LinkHealth::Offline : i==6 ? LinkHealth::Recovering : LinkHealth::Online;
            if(health.state!=expected) throw std::runtime_error("实际通信状态与测试序列不符");
        }
    }
    std::printf("本轮通信中断 %u 次，恢复 %u 次，疑似节点重启 %u 次\n",
                health.outages,health.recoveries,health.restarts);
    if(test && (test->ignored!=3 || health.outages!=1 || health.recoveries!=1 || health.restarts))
        throw std::runtime_error("没有验证到预期的 3 次漏收、1 次中断、1 次恢复");
    if(health.state!=LinkHealth::Online) throw std::runtime_error("结束时仍未确认节点和采样均正常");
    if(test) std::puts("PASS 主机模拟漏收后能检测并恢复，未物理拔线");
}
