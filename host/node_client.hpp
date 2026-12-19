#pragma once
#include "transport.hpp"
#include "diag_batch.hpp"
#include "die_reader.hpp"
#include "imu_reader.hpp"
#include "monitor.hpp"
#include "package_check.hpp"
#include "upgrade_guard.hpp"
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <string>
#include <thread>

class NodeClient {
    using Clock=std::chrono::steady_clock;
    using Bytes=std::array<uint8_t,8>;
    CanLink& can;
    using Pause=void(*)(unsigned);
    static void sleep_ms(unsigned ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }
    Pause pause;
    uint8_t query=0x30;
    unsigned retries=0;
    uint8_t last_token=0;
    uint32_t last_crc=0;
    unsigned capacity=STAGE_CAPACITY;
    static void require(bool condition,const std::string& msg) {
        if(!condition) throw std::runtime_error(msg);
    }
    static uint32_t checksum(const uint8_t* bytes,size_t n) {
        uint32_t tab[256];
        for(unsigned i=0;i<256;++i) {
            uint32_t x=i;
            for(unsigned b=0;b<8;++b) x=(x&1u)?(x>>1)^0xedb88320U:x>>1;
            tab[i]=x;
        }
        uint32_t crc=0xffffffffu;
        while(n--) crc=tab[(crc^*bytes++)&0xffu]^(crc>>8);
        return ~crc;
    }
    static const char* state_name(uint8_t code) {
        static const char* names[]={"IDLE","RECEIVING","VERIFIED","FAILED"};
        return code<4?names[code]:"UNKNOWN";
    }
    Bytes call(Frame tx,uint8_t length=8,unsigned attempts=3,Clock::time_point limit=Clock::time_point::max()) {
        const auto& p=tx.data;
        for(unsigned a=0;a<attempts;++a) {
            if(a) ++retries;
            if(Clock::now()>=limit) break;
            can.send(tx);
            const auto end=std::min(limit,Clock::now()+std::chrono::milliseconds(300));
            while(Clock::now()<end) {
                // Full-image verification and install requests run a CRC on the MCU.
                const auto remain=std::chrono::duration_cast<std::chrono::milliseconds>(end-Clock::now()).count();
                const unsigned cap=(p[0]==0x12 || p[0]==0x20)?100u:10u;
                auto frames=can.receive(remain<1 ? 1u:std::min<unsigned>(cap,unsigned(remain)));
                if(Clock::now()>=end) break;
                for(const Frame& f:frames) {
                    const auto& b=f.data;
                    if(f.id!=0x381 || f.len!=length || b[0]!=(p[0]|0x80) || b[1]!=p[1]) continue;
                    if(p[0]==0x11 && get16(&b[6])!=get16(&p[2])) continue;
                    return b;
                }
            }
        }
        throw QueryTimeout("G431 未及时回复。请确认供电、USB 适配器及 CAN 连接，先用 bash run.sh status 查状态。");
    }
    Bytes info(uint8_t op) {return call({0x301,2,{op,query++}},op==1?4:8);}
    Bytes check(Frame tx,unsigned code=OK,unsigned attempts=3) {
        auto b=call(tx,8,attempts);
        require(b[2]==code,"op="+std::to_string(tx.data[0])+" result="+std::to_string(b[2])+
                " state="+state_name(b[3])+" expected="+std::to_string(code));
        return b;
    }
    // A command may already have reset the MCU when its reply disappears.
    // Never retry INSTALL/CONFIRM. Only probe using fresh read requests.
    void control_once(const Frame& command,uint8_t running,uint8_t minor) {
        const auto op=command.data[0];
        require(op==INSTALL || op==CONFIRM,"invalid control");
        try {
            const auto reply=check(command,OK,1);
            require(reply[3]==running && get32(&reply[4])==(0x10000u+unsigned(minor)*256u),
                    "控制应答槽位或镜像不匹配，停止操作，请只读复核");
        } catch(const CanUnavailable& e) {
            std::printf("ACK_MISSING op=0x%02X %s。控制命令不重发，转为只读核对。\n",op,e.what());
        }
    }
    upgrade::Report read_boot(Clock::time_point until) {
        // Bracket version and reset reason with two identical generation reports.
        const auto read=[&](uint8_t op) {
            return call({0x301,2,{op,query++}},op==1?4:8,1,until);
        };
        const auto a=read(6),v=read(1),r=read(7),b=read(6);
        if(!std::equal(a.begin()+2,a.end(),b.begin()+2))
            throw QueryTimeout("读取期间启动状态改变");
        return {b[2],b[3],v[2],v[3],r[2],r[3],get32(&b[4]),get32(&r[4])};
    }
    upgrade::Report observe(const upgrade::Plan* plan=nullptr,bool after_confirm=false) {
        const auto until=Clock::now()+std::chrono::milliseconds(1800);
        for(unsigned round=0;round<4 && Clock::now()<until;++round) {
            if(round) pause(100);
            try {
                const auto report=read_boot(until);
                if(Clock::now()>=until) break;
                report.show();
                if(plan) {
                    const auto state=upgrade::classify(*plan,report);
                    std::puts(upgrade::describe(state));
                    if(round<3 && (state==upgrade::State::Original ||
                                   (after_confirm && state==upgrade::State::Trial))) continue;
                }
                return report;
            } catch(const CanUnavailable& e) {
                std::printf("READBACK %u/4 未取得一致回复 (%s)\n",round+1,e.what());
            }
        }
        throw QueryTimeout("启动结果不确定，已停止写操作。连接恢复后请用原计划编号执行只读复核。");
    }
    static Frame begin(uint8_t token,unsigned n,uint32_t crc) {
        Frame f{0x301,8,{0x10,token}};
        put16(&f.data[2],uint16_t(n)); put32(&f.data[4],crc);
        return f;
    }
    Bytes inventory(uint8_t slot) {
        auto r=info(uint8_t(0x36+slot));
        std::printf("SLOT %c version=%u.%u crc32c=%08X valid=%u\n",
                    char('A'+slot),r[2],r[3],get32(&r[4]),unsigned(r[2]!=0));
        return r;
    }
    void verify_pair(uint32_t expected) {
        auto a=inventory(0),b=inventory(1);
        require(a[2]==1 && a[3]==6,"原 A 槽校验未通过");
        require(b[2]==1 && b[3]==7 && get32(&b[4])==expected,"B 槽与本次镜像不一致");
    }
    static Frame chunk(uint8_t token,unsigned off,const uint8_t* p,unsigned n) {
        Frame f{0x301,uint8_t(4+n),{0x11,token}};
        put16(&f.data[2],uint16_t(off));
        std::copy(p,p+n,f.data.begin()+4);
        return f;
    }
    static uint8_t token_after(uint8_t old) { return old==255 ? 1 : uint8_t(old+1); }
public:
    explicit NodeClient(CanLink& c,Pause wait=sleep_ms):can(c),pause(wait) {}
    bool reconcile(const std::string& key) {
        const bool planned=!key.empty();
        const auto plan=planned ? upgrade::Plan::parse(key) : upgrade::Plan{};
        auto r=observe();
        if(!planned) {
            std::puts("只读检查，未指定原升级计划，不判定某次升级成功。");
            return !r.fault && r.slot<2 && r.phase==STABLE && r.major==1 &&
                   r.minor>=2 && r.minor<=kMaxMinor && (r.minor%2)==r.slot &&
                   (r.reason==NORMAL || r.reason==ACCEPTED || r.reason==REVERTED);
        }
        auto state=upgrade::classify(plan,r);
        std::puts(upgrade::describe(state));
        return state==upgrade::State::Confirmed;
    }
    void status(bool standalone=false) {
        bool batch=false;
        auto v=info(1);
        require(v[2]==1 && v[3]>=1 && v[3]<=kMaxMinor,"unexpected firmware version");
        if(v[3]>=2) {
            capacity=16384;
            auto b=info(6),r=info(7);
            require(b[2]<2 && b[3]<3,"invalid boot report");
            if(v[3]==7) {
                inventory(0);inventory(1);
                auto again=info(6);
                require(std::equal(b.begin()+2,b.end(),again.begin()+2),"读分区期间启动状态发生变化，请刷新");
            }
            batch=standalone && v[3]>=4 && b[3]==0 && !r[3] && query<=252;
            const char* phases[]={"STABLE","READY","TRIAL"};
            const char* reasons[]={"normal","trial","confirmed","rollback","install-failed","metadata-failed","no-valid-app","refused"};
            std::printf("BOOT slot=%c phase=%s generation=%u reason=%s fault=%u reset_flags=%08X\n",
                char('A'+b[2]),phases[b[3]],get32(&b[4]),r[2]<8?reasons[r[2]]:"unknown",r[3],get32(&r[4]));
            const char* state_cn[]={"已确认，复位后仍选用它","已准备，等待试运行","正在试运行，等待确认"};
            std::printf("当前 G431 正在运行 %c 版（v%u.%u），%s。\n",
                char('A'+b[2]),v[2],v[3],state_cn[b[3]]);
            if(r[2]==3) std::puts("上一次试运行未确认，已自动退回。");
            if(r[2]>=4 || r[3]) std::puts("启动过程出现异常，请检查上面的 reason 和 fault。");
        }
        can_diag::Fields fields{};
        auto started=Clock::now();
        if(batch) {
            const auto first=query;
            query+=4;
            batch=can_diag::read_fields(can,first,fields);
            if(!batch)
                std::fputs("批量回复不完整或存在干扰，使用新请求号逐条重读四项。\n",stderr);
        }
        if(!batch)
            for(unsigned i=0;i<fields.size();++i) fields[i]=info(uint8_t(i+2));
        if(standalone) {
            auto ms=std::chrono::duration<double,std::milli>(Clock::now()-started).count();
            std::printf("状态四项  %s  %.2f ms\n",batch?"批量读取":"逐条读取",ms);
        }
        auto& [s,c,stack,t]=fields;
        std::printf("G431 v%u.%u uptime_ms=%u session=%u state=%s bytes=%u/%u result=%u\n",
            v[2],v[3],get32(&s[4]),t[2],state_name(t[3]),get16(&t[4]),get16(&t[6]),s[3]);
        std::printf("CAN rx=%u tx_queued=%u lost=%u failed=%u | min_free_stack_words rx=%u protocol=%u queue_peak=%u/8\n",
            get16(&c[2]),get16(&c[4]),c[6],c[7],get16(&stack[2]),get16(&stack[4]),get16(&stack[6]));
    }
    void upload(const std::string& file) {
        send_bytes(package::read(file,capacity),false);
    }
private:
    void send_bytes(const std::vector<uint8_t>& data,bool reuse_verified) {
        auto t=info(5);
        const uint8_t sid=t[3]==RECEIVING ? t[2] : token_after(t[2]);
        uint32_t crc=checksum(data.data(),data.size());
        // A lost final ACK must not lead to a speculative install. Ask for
        // the result again, bound to the exact length and verified session.
        if(reuse_verified && t[3]==VERIFIED && t[2]!=0 &&
           get16(&t[4])==data.size() && get16(&t[6])==data.size()){
            auto ok=check({0x301,2,{0x12,t[2]}});
            if(ok[3]==VERIFIED && get32(&ok[4])==crc) {
                last_token=t[2]; last_crc=crc;
                std::printf("PASS reuse verified session=%u bytes=%zu CRC32=%08X，已核对暂存结果，跳过重复传输。\n",last_token,data.size(),crc);
                return;
            }
        }
        auto start=Clock::now();
        auto b=check(begin(sid,data.size(),crc));
        unsigned off=get16(&b[4]), frames=0;
        require(b[3]==RECEIVING && get16(&b[6])==data.size() && off<=data.size() &&
            (!(off%4) || off==data.size()),"invalid session metadata");
        std::printf("BEGIN session=%u bytes=%zu offset=%u CRC32=%08X\n",sid,data.size(),off,crc);
        while(off<data.size()) {
            unsigned n=std::min<unsigned>(4,data.size()-off);
            auto a=check(chunk(sid,off,data.data()+off,n));
            require(a[3]==RECEIVING && get16(&a[4])==off+n,"unexpected ACK offset");
            off+=n; ++frames;
            if(off%1024==0 || off==data.size()) std::printf("ACK %u/%zu\n",off,data.size());
        }
        auto end=check({0x301,2,{0x12,sid}});
        require(end[3]==VERIFIED && get32(&end[4])==crc,"CRC mismatch");
        last_token=sid; last_crc=crc;
        auto elapsed=std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now()-start).count();
        std::printf("PASS RAM stage blocks=%u retries=%u elapsed_ms=%lld CRC32=%08X (暂存校验通过，尚未安装)\n",
                    frames,retries,static_cast<long long>(elapsed),crc);
    }
public:
    void monitor(MonitorWire* test) {
        auto v=info(1);
        require(v[2]==1 && (v[3]>=4 && v[3]<=kMaxMinor),"监测需要 G431 v1.4–v1.7");
        monitor_link([this](uint8_t op,uint8_t q){return call({0x301,2,{op,q}},8,1);},test);
    }
    DieReader sensor() {
        auto v=info(1);
        require(v[2]==1 && (v[3]>=4 && v[3]<=kMaxMinor),"需要 G431 v1.4–v1.7");
        return DieReader([this](Frame f){return call(f);});
    }
    void live_imu() {
        // Read-only and one attempt per operation. Never retry writes here.
        ImuReader reader([this](Frame f){return call(f,8,1);});
        reader.live([this](){
            const auto v=call({0x301,2,{1,query++}},4,1);
            require(v[2]==1 && (v[3]>=5 && v[3]<=kMaxMinor),"CAN 节点版本不支持 IMU，已停止");
            const auto boot=call({0x301,2,{6,query++}},8,1);
            const auto reason=call({0x301,2,{7,query++}},8,1);
            require(boot[2]<2 && !boot[3] && !reason[3],"G431 未稳定启动或报告故障，已停止");
            std::printf("G431 v1.%u slot=%c STABLE generation=%u fault=0\n",
                        v[3],char('A'+boot[2]),get32(&boot[4]));
            return v[3]>=6;
        });
    }
    ImuReader imu() {
        auto v=info(1);
        require(v[2]==1 && (v[3]>=5 && v[3]<=kMaxMinor),"请先核实固件。MPU6050 查询需要 v1.5 至 v1.7，未向旧版发送 IMU 命令。");
        return ImuReader([this](Frame f){return call(f,8,1);},v[3]>=6);
    }
    enum class Upgrade { Legacy,Temperature,Motion,Wide,Inventory };
    void update_inactive(bool confirm,Upgrade kind=Upgrade::Legacy) {
        const bool inventory_upgrade=kind==Upgrade::Inventory;
        const bool wide=kind==Upgrade::Wide;
        const bool motion=inventory_upgrade || wide || kind==Upgrade::Motion;
        const char *imu_file=inventory_upgrade?"build/ab/inventory-b.bin":wide?"build/ab/wide-a.bin":"build/ab/imu-b.bin";
        const bool sensing=kind!=Upgrade::Legacy;
        auto version=info(1);
        require(version[2]==1 && version[3]>=2 && version[3]<=kMaxMinor,"A/B bootloader required");
        if(version[3]>=7 || (version[3]==6 && !inventory_upgrade) || (version[3]==5 && !wide) || (version[3]==4 && !motion))
            throw std::runtime_error("当前版本已包含这些功能，拒绝重写或降级。");
        auto previous=info(6);
        const uint8_t current=previous[2], target=current^1;
        require(previous[3]==0 && current<2,"need a stable app");
        const uint32_t starting=get32(&previous[4]);
        if(motion) {
            require(confirm && current==(wide?1:0) && version[3]==(inventory_upgrade?6:wide?5:4) && starting>=1 && info(7)[3]==0,
                    "升级前必须处于指定的稳定版本和槽位");
        } else {
            require(version[3]==current+2,"unexpected base version");
            if(sensing) require(confirm && current==1 && version[3]==3 && starting>=1,
                                "测温版只能从已确认的 B 版 v1.3 安装到 A");
        }
        const uint8_t wanted_minor=inventory_upgrade?7:wide?6:motion?5:sensing?4:target+2;
        if(!sensing && confirm && current!=0) throw std::runtime_error("已在运行 B 版 v1.3，本次无需升级，未写入 Flash。");
        // Validate and send the same immutable snapshot. Even a reusable session
        // must match the planned slot, version, vectors and embedded CRC32C.
        const auto image=package::read(motion ? imu_file : sensing ? "build/ab/sample-a.bin" :
                                       target ? "build/ab/app-b.bin" : "build/ab/app-a.bin",capacity);
        package::check(image,target,wanted_minor);
        // Tie a desktop confirmation to the exact plan and bytes checked by its UI.
        // This is a stale-selection guard, not firmware authentication.
        if(const char* expected=std::getenv("K8C_UI_EXPECT")) {
            const upgrade::Plan chosen{current,version[3],wanted_minor,starting};
            const auto signature=chosen.key()+"-"+std::to_string(get32(image.data()+image.size()-4));
            require(signature==expected,"设备代次或固件已改变，请刷新并重新预检");
        }

        require(info(5)[3]!=RECEIVING,"another upload in progress");
        std::printf("Plan: write inactive %c and %s\n",'A'+target,
            confirm?"confirm after health check":"withhold confirmation to exercise watchdog");
        send_bytes(image,sensing);
        Frame install{0x301,8,{0x20,last_token,target,0xa5}};
        put32(&install.data[4],last_crc);
        const upgrade::Plan plan{current,version[3],wanted_minor,starting};
        const auto base=observe();
        require(upgrade::classify(plan,base)==upgrade::State::Original,"安装前启动信息异常，不下发安装");
        std::printf("重连后只读复核命令  bash run.sh reconcile %s\n",plan.key().c_str());
        control_once(install,current,wanted_minor);
        pause(1100);
        const auto trial=observe(&plan);
        require(upgrade::classify(plan,trial)==upgrade::State::Trial,
                "未证实进入预期试运行，禁止确认或重发安装");
        auto c=info(3), stack=info(4), clock=info(2);
        pause(140);
        auto later=info(2);
        require(get32(&later[4])>get32(&clock[4]) && c[6]==0 && c[7]==0 &&
            get16(&stack[2])>32 && get16(&stack[4])>32,"health check failed; withholding confirmation");
        if(confirm) {
            if(sensing) {
                sensor().trial_health();
                if(motion) imu().watch(3,true);
            }
            if(inventory_upgrade) verify_pair(get32(image.data()+image.size()-4));
            const auto fresh=observe(&plan);
            require(upgrade::classify(plan,fresh)==upgrade::State::Trial,
                    "试运行槽位、版本、原因或代次发生改变，暂不确认");
            auto counters=info(3), now=info(2);
            require(!counters[6] && !counters[7],"试运行期间出现通信错误，暂不确认");
            require(get32(&now[4])>=get32(&later[4]) && get32(&now[4])<5000,
                    "运行时间异常或接近看门狗超时，暂不确认");
            Frame ok{0x301,8,{0x21,query++,target,0xa5}};
            put32(&ok.data[4],trial.generation);
            control_once(ok,target,wanted_minor);
            pause(850);
        } else {
            std::puts("Withholding confirmation. Waiting for independent watchdog.");
            pause(10000);
        }
        const auto final=observe(&plan,confirm);
        const auto wanted=confirm ? upgrade::State::Confirmed : upgrade::State::Rollback;
        require(upgrade::classify(plan,final)==wanted,
                "未观察到预期的最终启动结果，请只读复核，不要重复升级");
        if(sensing) {
            std::puts("已确认并复位，重新检查采样。");
            sensor().trial_health();
            if(motion) imu().watch(3,true);
        }
        if(inventory_upgrade) verify_pair(get32(image.data()+image.size()-4));
        if(!confirm) require((final.flags & (1u<<29))!=0,"watchdog reset not confirmed");
        std::puts(confirm?"PASS CAN install, trial health check and durable confirmation":
                          "PASS real independent watchdog reset and rollback to original slot");
    }
    void exercise() {
        auto t=info(5);
        require(t[3]!=RECEIVING,"transfer active; wait for expiry or resume");
        uint8_t sid=token_after(t[2]);
        const uint8_t message[]="123456789";
        const uint32_t crc=checksum(message,9);
        require(crc==0xcbf43926u,"host CRC failed");
        check(begin(sid,capacity+1,crc),RANGE);
        auto start=begin(sid,9,crc);
        check(start);
        check(begin(token_after(sid),9,crc),BUSY);
        check(chunk(token_after(sid),0,message,4),SESSION);
        check(chunk(sid,4,message+4,4),OFFSET);
        check(chunk(sid,0,message,3),LENGTH);
        Frame first=chunk(sid,0,message,4);
        check(first);
        require(get16(&check(start)[4])==4,"resume lost prefix");
        auto dup=check(first);
        require(get16(&dup[4])==4,"retry appended twice");
        first.data[4]^=1; check(first,CONFLICT);
        Frame close{0x301,2,{0x12,sid}};
        check(close,INCOMPLETE);
        check(chunk(sid,4,message+4,4));
        check(chunk(sid,8,message+8,1));
        check(close);
        auto repeat=check(close);
        require(repeat[3]==VERIFIED && get32(&repeat[4])==crc,"retry of finish failed");
        std::puts("PASS size, busy, token, order, length, resume, duplicate, conflict, short tail and repeated finish");
        sid=token_after(sid);
        check(begin(sid,4,checksum(message,4)));
        auto bad=chunk(sid,0,message,4); bad.data[5]^=1;
        check(bad);
        auto err=check({0x301,2,{0x12,sid}},BAD_CRC);
        require(err[3]==FAILED && get32(&err[4])!=checksum(message,4),"corruption not detected");
        std::puts("PASS corrupted byte rejected by MCU CRC32");
        sid=token_after(sid);
        check(begin(sid,9,crc));check(chunk(sid,0,message,4));
        std::puts("Testing timeout (5.3 s) ...");
        std::this_thread::sleep_for(std::chrono::milliseconds(5300));
        auto expired=info(2);
        require(expired[2]==FAILED && expired[3]==EXPIRED,"missing timeout");
        check(chunk(sid,4,message+4,4),SESSION);
        sid=token_after(sid);
        check(begin(sid,9,crc));
        auto cancel=check({0x301,2,{0x13,sid}},OK,1);
        require(cancel[3]==IDLE,"cancel failed");
        std::puts("PASS timeout, stale packet rejection, new transfer and cancel");
    }
};
