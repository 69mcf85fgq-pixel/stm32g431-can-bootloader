#pragma once
#include <cstdint>

// Host-side only. No claim about the root cause of an unanswered query.
class LinkHealth {
public:
    enum State { Starting, Online, Suspect, Offline, Recovering, SampleFault };
    State state=Starting;
    static constexpr unsigned outage_threshold=3;
    unsigned misses=0;
    unsigned outages=0;
    unsigned recoveries=0;
    unsigned restarts=0;
private:
    bool have=false, outage=false;
    uint16_t seq=0;
    uint32_t uptime=0,last_change=0;
public:
    void timeout() {
        ++misses; // keep counting after the single Offline transition
        if(misses>=outage_threshold) {
            if(!outage) { ++outages;outage=true; }
            state=Offline;
        } else state=outage?Offline:Suspect;
    }
    void observe(uint32_t now,uint16_t n,uint16_t period,unsigned error) {
        // Unsigned deltas allow tick wrap. A short backwards jump indicates
        // a probable reboot, without treating sequence wrap as a restart.
        bool restarted=have && (now-uptime)>0x80000000u;
        if(restarted) ++restarts;
        bool changed=!have || restarted || n!=seq;
        if(changed) last_change=now;
        uptime=now; seq=n; have=true;
        misses=0;
        if(error || !period || now-last_change>2u*period+50u) {
            state=SampleFault;
        } else if(outage) {
            // Need two valid observations with distinct samples after loss.
            if(state==Recovering && changed && !restarted) {
                ++recoveries;outage=false;state=Online;
            } else state=Recovering;
        } else state=Online;
    }
    const char *name() const {
        static const char *names[]={"等待首帧","在线","回复超时","通信中断","恢复确认中","通信正常，样本异常"};
        return names[state];
    }
};
