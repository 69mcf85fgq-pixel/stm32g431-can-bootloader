#pragma once
#include "transport.hpp"
#include "../firmware/imu_packet.h"
#include <cmath>
#include <poll.h>
#include <cstdio>
#include <functional>
#include <string>
#include <thread>

class ImuReader {
    using Bytes=std::array<uint8_t,8>;
    struct SensorFault : std::runtime_error { using std::runtime_error::runtime_error; };
    using Clock=std::chrono::steady_clock;
    std::function<Bytes(Frame)> rpc;
    bool wide;
    uint8_t next=0x80;
    static void need(bool test,const char* msg) {
        if(!test) throw std::runtime_error(msg);
    }
    Bytes read(uint8_t op,uint8_t key) {
        auto r=rpc({0x301,2,{op,key}});
        need(r[0]==(op|0x80) && r[1]==key,"IMU 命令或请求号不匹配");
        return r;
    }
    static const char* why(uint8_t c) {
        switch(c) {
        case IMU_STARTING: return "等待上电初始化";
        case IMU_NO_ACK: return "I2C 无应答，请断电后核对 VCC、GND、PA9/SCL、PA8/SDA";
        case IMU_ID: return "芯片身份不符，未写入配置";
        case IMU_CONFIG: return "配置写入或读回不符";
        case IMU_BUS: return "I2C 忙、总线出错或超时";
        case IMU_NO_DATA: return "没有新的就绪数据";
        case IMU_STALE: return "样本超过 80 ms 未更新";
        case IMU_BAD_DATA: return "全零或全 FF 异常数据";
        default: return "状态或地址无效";
        }
    }
public:
    explicit ImuReader(std::function<Bytes(Frame)> fn, bool large=false):rpc(fn),wide(large) {}
    ImuSample snapshot(bool live_read=false) {
        const auto deadline=Clock::now()+std::chrono::milliseconds(300);
        const auto q=next++;
        const auto meta=read(0x30,q);
        ImuSample r{};
        r.seq=get16(&meta[2]); r.code=meta[4]; r.addr=meta[5]; r.who=meta[6];
        if(r.code || (r.addr!=0x68 && r.addr!=0x69) || r.who!=0x68 || meta[7]>IMU_FRESH_MS) {
            char s[240];
            std::snprintf(s,sizeof s,"IMU code=%u addr=0x%02X WHO_AM_I=0x%02X age=%u ms  %s",
                r.code,r.addr,r.who,meta[7],why(!r.code && meta[7]>IMU_FRESH_MS ? uint8_t(IMU_STALE) : r.code));
            throw SensorFault(s);
        }
        for(unsigned k=0;k<4;k++) {
            auto b=read(uint8_t(0x31+k),q);
            if(live_read && Clock::now()>deadline)
                throw QueryTimeout("CAN 样本整组接收超时");
            need(get16(&b[2])==r.seq,"IMU 样本跨帧不一致，舍弃整组");
            if(!k) r.tick=get32(&b[4]);
            else for(unsigned j=0;j<2;j++) {
                int raw=get16(&b[4+2*j]);
                r.axis[2*(k-1)+j]=int16_t(raw>=32768?raw-65536:raw);
            }
        }
        return r;
    }
    static double norm(const ImuSample& s) {
        double sum=0;
        for(unsigned k=0;k<3;k++) { double a=s.axis[k]/16384.0;sum+=a*a; }
        return std::sqrt(sum);
    }
    void display(const ImuSample& s) const {
        const double scale=wide?32.8:131.0;
        auto a=s.axis;
        std::printf("#%5u  t=%8u ms  A(g) %+.3f %+.3f %+.3f  |A|=%.3f  G(°/s) %+.2f %+.2f %+.2f\n",
                   s.seq,unsigned(s.tick),a[0]/16384.0,a[1]/16384.0,a[2]/16384.0,norm(s),
                   a[3]/scale,a[4]/scale,a[5]/scale);
    }
    void emit(const ImuSample& s) const {
        std::printf("%s,%u,%u",wide?"IMU1K":"IMU",unsigned(s.seq),unsigned(s.tick));
        for(auto a:s.axis) std::printf(",%d",int(a));
        std::puts("");
    }
    // Continuous use only. Trial checks and finite captures must fail on faults.
    // The probe determines the current range at startup and after CAN loss.
    void live(std::function<bool()> probe={}) {
        using namespace std::chrono;
        bool need_probe=bool(probe), can_gap=false;
        unsigned misses=0;
        ImuSample last{};
        bool have=false, recovering=false;
        unsigned good=0;
        auto due=Clock::now();
        for(;;) {
            // Anchor healthy polling to the schedule, not poll() rounding.
            const auto began=Clock::now();
            due+=milliseconds(50);
            try {
                if(need_probe) {
                    wide=probe();
                    need_probe=false;
                    std::printf("MPU6050  I2C2 PA9/PA8  量程 ±2 g / ±%d °/s  连续采集\n",wide?1000:250);
                }
                auto s=snapshot(true);
                misses=0;
                if(have) {
                    const auto n=uint16_t(s.seq-last.seq);
                    const uint32_t dt=s.tick-last.tick;
                    if(!n || n>=32768 || !dt || dt>250 || last.addr!=s.addr) {
                        need_probe=bool(probe); // a quick MCU reset may fit between polls
                        throw SensorFault("样本未推进、采样间断或地址改变");
                    }
                }
                last=s;
                have=true;
                if(recovering) {
                    if(++good<3) {
                        std::printf("%s_VERIFY,%u/3\n",can_gap?"CAN":"IMU",good);
                    } else {
                        recovering=false;
                        std::puts(can_gap?"CAN_RESUMED,3/3":"IMU_RESUMED,3/3");
                        can_gap=false;
                    }
                }
                if(!recovering) emit(s);
            } catch(const CanUnavailable& e) {
                if(!probe) throw;
                // Do not resume from a partial sample. All new requests use
                // fresh keys, including the version and boot-state probes.
                have=false;
                recovering=can_gap=need_probe=true;
                good=0;
                if(misses<3) ++misses;
                const char* why=dynamic_cast<const QueryTimeout*>(&e)
                    ? "未收齐 CAN 回复，正在自动重试" : e.what();
                std::printf("%s,%u/3 %s\n",misses<3?"CAN_RETRY":"CAN_WAIT",misses,why);
                due=began+milliseconds(500);
            } catch(const SensorFault& e) {
                can_gap=false;
                misses=0;
                std::printf("IMU_WAIT,%s\n",e.what());
                recovering=true;
                have=false;
                good=0;
                due=Clock::now()+milliseconds(500);
            }
            // Parent closes stdin to stop, including while waiting for I2C.
            const auto now=Clock::now();
            if(due<=now) due=now+milliseconds(50); // no catch-up bursts
            auto remaining=ceil<milliseconds>(due-now).count();
            pollfd stop{0,POLLIN,0};
            if(poll(&stop,1,remaining>0?int(remaining):0)!=0) return;
        }
    }
    void watch(unsigned count=40,bool trial=false,bool stream=false,unsigned stream_ms=100) {
        auto before=read(0x35,next++);
        const auto period=std::chrono::milliseconds(trial?120:stream?stream_ms:200);
        auto due=Clock::now();
        ImuSample first{},last{};
        std::printf("MPU6050  I2C2 PA9/PA8  量程 ±2 g / ±%d °/s  目标读数周期 %u ms\n",wide?1000:250,IMU_POLL_MS);
        need(count>0,"有限采集需要非零组数");
        for(uint64_t i=0;i<count;++i) {
            if(i) std::this_thread::sleep_until(due);
            auto s=snapshot();
            if(i) {
                uint16_t n=uint16_t(s.seq-last.seq);
                uint32_t dt=s.tick-last.tick;
                need(n && n<32768 && dt && dt<0x80000000u && last.addr==s.addr,
                     "IMU 样本未推进、运行时间回退或设备发生变化");
            } else {
                std::printf("addr=0x%02X  WHO_AM_I=0x%02X  原始量换算，尚未做零偏校准\n",s.addr,s.who);
                first=s;
            }
            if(stream) {
                emit(s);
            } else display(s);
            last=s; due+=period;
            if(due<Clock::now()) due=Clock::now()+period;
        }
        auto d=read(0x35,next++);
        unsigned frames=uint16_t(last.seq-first.seq), ms=last.tick-first.tick;
        auto bad=get16(&d[2]),late=get16(&d[4]),stack=get16(&d[6]);
        std::printf("观察 %u 组  序号增加 %u  节点计时差 %u ms  约 %.2f 组/秒  累计异常 %u  调度错期 %u  栈余量 %u 字\n",
            count,frames,ms,ms?1000.0*frames/ms:0.0,bad,late,stack);
        need(stack>32 && bad==get16(&before[2]) && late==get16(&before[4]),"观察期内 IMU 发生错误、错期或任务栈余量不足");
        if(trial) need(!bad && !late && frames>=3 && ms>=60 && ms<=1200,"IMU 试运行采样不稳定，暂不确认");
    }
};
