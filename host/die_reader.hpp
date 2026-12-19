#pragma once
#include "transport.hpp"
#include "../firmware/staging.h"
#include <functional>
#include <cmath>
#include <cstdio>
#include <thread>

class DieReader {
    using Bytes=std::array<uint8_t,8>;
    using Clock=std::chrono::steady_clock;
    std::function<Bytes(Frame)> rpc;
    uint8_t next=0x90;
    uint16_t t30,t130,ref;
    struct Sample {
        uint16_t seq,ms,mv,rawT,rawV;
        int dc;
        uint32_t tick;
        uint8_t age10;
    };
    static void need(bool condition,const char *msg) {
        if(!condition) throw std::runtime_error(msg);
    }
    Bytes read(uint8_t op,uint8_t q) {return rpc({0x301,2,{op,q}});}
    Sample snapshot() {
        const uint8_t q=next++;
        const auto a=read(8,q), b=read(9,q), c=read(0x0b,q), d=read(0x0c,q);
        const uint16_t seq=get16(&a[2]);
        need(seq==get16(&b[2]) && seq==get16(&c[2]) && seq==get16(&d[2]),"跨帧采样序号不匹配");
        if(b[6]) throw std::runtime_error("无有效新样本，错误码="+std::to_string(b[6])+
           "（1 初始化，2 转换超时，3 校准，4 越界，5 样本过期）");
        const int rawdc=get16(&a[4]);
        Sample s{seq,get16(&b[4]),get16(&a[6]),get16(&d[4]),get16(&d[6]),
                 rawdc>32767?rawdc-65536:rawdc,get32(&c[4]),b[7]};
        need(s.rawV>0 && s.rawV<4095 && s.rawT>0 && s.rawT<4095 &&
             s.ms>=50 && s.ms<=1000 && s.age10*10<=2*s.ms+20,"采样超时或原始值无效");
        // Independent floating-point recomputation from the factory calibration words.
        const double expected_mv=3000.0*ref/s.rawV;
        const double expected_dc=300.0+1000.0*(double(s.rawT)*ref/s.rawV-t30)/(t130-t30);
        need(s.mv>=1600 && s.mv<=3600 && s.dc>=-400 && s.dc<=1500 &&
             std::abs(s.mv-expected_mv)<0.501 && std::abs(s.dc-expected_dc)<0.501,
             "原始 ADC 和标定结果不相符");
        return s;
    }
    static void display(const Sample &s) {
        std::printf("样本 #%5u  芯片 %5.1f °C   VREF+ 估算 %4u mV   周期 %4u ms   采样时刻 %u ms  ADC=%u/%u\n",
            s.seq,s.dc/10.0,s.mv,s.ms,s.tick,s.rawT,s.rawV);
    }
    static unsigned step(const Sample &a,const Sample &b,bool allow_same=false) {
        const uint16_t n=uint16_t(b.seq-a.seq);
        const uint32_t dt=b.tick-a.tick;
        if(!n && allow_same && !dt) return 0;
        need(n>0 && n<32768 && a.ms==b.ms && std::abs(double(dt)-double(n)*a.ms)<=10,
             "时间戳与采样序号不一致，检查任务周期、漏采或节点重启");
        return n;
    }
    void diagnostics() {
        auto d=read(0x0e,next++);
        auto stack=get16(&d[2]), bad=get16(&d[4]), late=get16(&d[6]);
        std::printf("采样任务最小剩余栈 %u 字，异常采样 %u 次，错过周期 %u 次\n",stack,bad,late);
        need(stack>32 && !bad && !late,"采样任务状态异常");
    }
    uint16_t request_period(uint16_t ms,uint8_t code=0) {
        Frame f{0x301,4,{0x0a,next++}};
        put16(&f.data[2],ms);
        auto a=rpc(f);
        need(a[2]==code,"周期命令返回了意外结果");
        return get16(&a[4]);
    }
    Sample select_period(uint16_t ms) {
        need(request_period(ms)==ms,"未接受采样周期");
        for(unsigned j=0;j<8;++j) {
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
            auto s=snapshot();
            if(s.ms==ms) return s;
        }
        throw std::runtime_error("接收命令后采样周期未生效");
    }
    void measure(uint16_t ms) {
        auto a=select_period(ms);
        display(a);
        const auto start=Clock::now();
        std::this_thread::sleep_until(start+std::chrono::seconds(3));
        auto b=snapshot();
        const double seconds=std::chrono::duration<double>(Clock::now()-start).count();
        const unsigned n=step(a,b);
        display(b);
        need(std::abs(seconds*1000.0/ms-n)<1.7,"主机计时和样本增量不符");
        std::printf("周期 %u ms，主机观察 %.3f 秒，新增 %u 个样本，芯片计时差 %u ms，约 %.2f Hz\n",
            ms,seconds,n,b.tick-a.tick,n/seconds);
    }
public:
    explicit DieReader(std::function<Bytes(Frame)> fn):rpc(fn) {
        auto f=read(0x0d,next++);
        t30=get16(&f[2]);t130=get16(&f[4]);ref=get16(&f[6]);
        need(t30>0 && t30<t130 && t130<4095 && ref>0 && ref<4095,"无效的出厂校准数据");
        std::printf("片内 ADC 出厂校准  TS30=%u TS130=%u VREFINT=%u\n",t30,t130,ref);
    }
    void trial_health() {
        auto a=snapshot();
        display(a);
        need(a.ms==500,"新固件的默认周期错误");
        std::this_thread::sleep_for(std::chrono::milliseconds(640));
        auto b=snapshot();
        display(b);
        step(a,b);
        // Exercise the new control path before allowing permanent activation.
        auto x=select_period(100);
        std::this_thread::sleep_for(std::chrono::milliseconds(330));
        auto y=snapshot();
        need(step(x,y)>=3,"试运行调速没有生效");
        select_period(a.ms);
        diagnostics();
        std::puts("PASS 试运行采样正常，改变周期生效，原始数据复算一致");
    }
    void watch() {
        auto last=snapshot();
        display(last);
        // Aim inside the next sample interval, without accumulating 4 CAN
        // round trips per display line. Real scheduling delays can still skip
        // an observation on the host, which is reported independently.
        auto due=Clock::now()+std::chrono::milliseconds(last.ms/3-10*int(last.age10));
        unsigned skipped=0;
        for(int i=0;i<11;i++) {
            due+=std::chrono::milliseconds(last.ms);
            std::this_thread::sleep_until(due);
            auto s=snapshot();
            for(int j=0;j<4 && s.seq==last.seq;++j) {
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
                s=snapshot();
            }
            const auto n=step(last,s);
            if(n>1) {
                skipped+=n-1;
                due=Clock::now()+std::chrono::milliseconds(s.ms/3-10*int(s.age10));
            }
            display(s);
            last=s;
        }
        std::printf("显示 12 次，主机未读到的中间样本 %u 个。\n",skipped);
        diagnostics();
    }
    void rate() {
        const auto old=snapshot();
        need(request_period(0,1)==old.ms && request_period(49,1)==old.ms &&
             request_period(1001,1)==old.ms,"非法周期不应改变原值");
        std::puts("PASS 拒绝 0、49 和 1001 ms，原周期未改变");
        try {
            measure(500);
            measure(100);
            select_period(old.ms);
        } catch(...) {
            try { select_period(old.ms); } catch(...) {
                std::fputs("未能确认恢复周期，请检查通信。\n",stderr);
            }
            throw;
        }
        diagnostics();
        std::printf("PASS 实测周期切换，已恢复 %u ms\n",old.ms);
    }
};
