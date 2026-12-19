#pragma once
#include "../boot/layout.h"
#include "transport.hpp"
#include <charconv>
#include <string>
#include <cstdio>

namespace upgrade {
struct Plan {
    uint8_t original, from, to;
    uint32_t start;
    uint8_t target() const { return original^1u; }
    uint32_t generation(unsigned steps) const { return start+steps; } // modulo 2^32, as in policy.c
    std::string key() const {
        return std::string(1,char('A'+original))+"-"+std::to_string(from)+"-"+
               std::to_string(to)+"-"+std::to_string(start);
    }
    static Plan parse(const std::string& key) {
        auto reject=[] { throw std::runtime_error("复核参数应使用原升级日志中打印的计划编号"); };
        if(key.size()<7 || key.size()>16 || key[1]!='-' || (key[0]!='A' && key[0]!='B')) reject();
        auto p=key.data()+2, end=key.data()+key.size();
        auto number=[&](bool last) {
            uint32_t n=0;
            auto r=std::from_chars(p,end,n);
            if(r.ec!=std::errc{} || (last ? r.ptr!=end : r.ptr==end || *r.ptr!='-')) reject();
            p=last?r.ptr:r.ptr+1;
            return n;
        };
        auto a=number(false),b=number(false),g=number(true);
        if(a<2 || b<2 || a>kMaxMinor || b>kMaxMinor || (a%2)!=unsigned(key[0]-'A') ||
           (b%2)==(a%2) || !(b==a+1 || (a==3 && b==2))) reject();
        Plan plan{uint8_t(key[0]-'A'),uint8_t(a),uint8_t(b),g};
        if(plan.key()!=key) reject();
        return plan;
    }
};

struct Report {
    uint8_t slot,phase,major,minor,reason,fault;
    uint32_t generation,flags;
    void show() const {
        const char* phases[]={"STABLE","READY","TRIAL"};
        const char* reasons[]={"normal","trial","confirmed","rollback","install-failed",
                               "metadata-failed","no-valid-app","refused"};
        std::printf("READBACK slot=%c phase=%s generation=%u v%u.%u reason=%s fault=%u reset_flags=%08X\n",
            slot<=1?'A'+slot:'?',phase<=2?phases[phase]:"?",generation,major,minor,
            reason<=7?reasons[reason]:"?",fault,flags);
    }
};

enum class State { Original, Trial, Confirmed, Rollback, LaterStable, Other };
inline State classify(const Plan& p,const Report& r) {
    if(r.major!=1 || r.fault) return State::Other;
    const bool old=r.slot==p.original && r.minor==p.from && r.phase==STABLE;
    const bool next=r.slot==p.target() && r.minor==p.to;
    const bool watchdog=r.flags&(1u<<29);
    const bool software=(r.flags&(1u<<28)) && !watchdog && !(r.flags&(1u<<27));
    if(old && r.generation==p.start && (r.reason==NORMAL || r.reason==ACCEPTED || r.reason==REVERTED))
        return State::Original;
    if(next && r.generation==p.generation(2) && r.phase==TRIAL && r.reason==TEST_BOOT && software)
        return State::Trial;
    if(r.generation==p.generation(3) && r.phase==STABLE) {
        if(next && r.reason==ACCEPTED && software) return State::Confirmed;
        if(next && r.reason==NORMAL) return State::LaterStable;
        if(old && r.reason==REVERTED) return State::Rollback;
    }
    return State::Other;
}
inline const char* describe(State s) {
    switch(s) {
    case State::Original: return "仍在原稳定版本，暂未观察到安装生效";
    case State::Trial: return "目标版本正在试运行，尚未确认";
    case State::Confirmed: return "目标版本已确认并复位";
    case State::LaterStable: return "目标槽位、版本和代次已稳定，但又发生过复位，无法证明当时的确认结果";
    case State::Rollback: return "已回滚到原版本";
    default: return "启动信息与计划不符，结果未确认";
    }
}
}
