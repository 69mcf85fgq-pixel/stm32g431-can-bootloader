#include "usb_link.hpp"
#include "socketcan_link.hpp"
#include <cstdlib>
#include <memory>
#include "node_client.hpp"
#include "stress.hpp"
#include <cstdio>
#include <string>

// Test only: start in the middle of sample 81 and discard actual replies
// for three seconds. Do not alter the controller, clock, CAN TX or MCU.
class CanSilenceOnce final : public CanLink {
    CanLink& wire;
    unsigned replies=0, dropped=0;
    std::chrono::steady_clock::time_point until{};
public:
    explicit CanSilenceOnce(CanLink& source):wire(source) {}
    void send(const Frame& f) override { wire.send(f); }
    std::vector<Frame> receive(unsigned ms) override {
        auto frames=wire.receive(ms);
        const auto now=std::chrono::steady_clock::now();
        frames.erase(std::remove_if(frames.begin(),frames.end(),[&](const Frame& f) {
            if(f.id!=0x381) return false;
            if(replies<81 && f.len==8 && f.data[0]==0xb2 && ++replies==81) {
                until=now+std::chrono::seconds(3);
                std::puts("TEST CAN 主机丢弃回复 3 秒，从第 81 组的分片 0x32 开始");
            }
            if(now<until) { ++dropped; return true; }
            if(dropped) {
                std::printf("TEST CAN dropped=%u\n",dropped);
                dropped=0;
            }
            return false;
        }),frames.end());
        return frames;
    }
};

// Opt-in live check: only version, boot state and reason may leave the host.
class BootReadLoss final : public CanLink {
    CanLink& wire;
    uint8_t id=0;
public:
    unsigned requests=0;
    bool dropped=false;
    explicit BootReadLoss(CanLink& link):wire(link) {}
    void send(const Frame& f) override {
        auto op=f.data[0];
        if(f.id!=0x301 || f.len!=2 || (op!=1 && op!=6 && op!=7))
            throw std::logic_error("read-only guard");
        if(!requests) id=f.data[1];
        ++requests;
        wire.send(f);
    }
    std::vector<Frame> receive(unsigned ms) override {
        auto frames=wire.receive(ms);
        if(!dropped) for(auto it=frames.begin();it!=frames.end();++it) {
            if(it->id==0x381 && it->len==8 && it->data[0]==0x86 && it->data[1]==id) {
                frames.erase(it);
                dropped=true;
                std::puts("INJECT 主机忽略一次真实的启动状态回复，未改动 MCU");
                break;
            }
        }
        return frames;
    }
};

// Only for pose-recovery-test. Override successful IMU metadata locally;
// never transmit an error or any extra command to the board.
class ImuFaultOnce final : public CanLink {
    CanLink& wire;
    unsigned good=0;
    std::chrono::steady_clock::time_point until{};
public:
    explicit ImuFaultOnce(CanLink& source):wire(source) {}
    void send(const Frame& f) override { wire.send(f); }
    std::vector<Frame> receive(unsigned ms) override {
        auto frames=wire.receive(ms);
        for(auto& f:frames) {
            auto& b=f.data;
            if(f.id!=0x381 || f.len!=8 || b[0]!=0xb0 || b[4]!=IMU_OK) continue;
            const auto now=std::chrono::steady_clock::now();
            if(good<80) { ++good; continue; }
            if(good==80) {
                ++good;
                until=now+std::chrono::seconds(3);
                std::puts("TEST 仅主机模拟 IMU_NO_ACK 3 秒，未改变传感器。");
            }
            if(now<until) b[4]=IMU_NO_ACK;
        }
        return frames;
    }
};

/* Fault injection is host-only and opt-in. The first real, successful data
 * ACK is consumed before the client sees it. Count a matching resend on TX. */
class DropOneAck final : public CanLink {
    CanLink& wire;
    bool pending=false;
    bool first_seen=false;
    Frame saved{};
public:
    bool dropped=false;
    unsigned repeats=0;
    explicit DropOneAck(CanLink& source):wire(source) {}
    void send(const Frame& f) override {
        if(f.len>=5 && f.data[0]==0x11) {
            if(!first_seen) { saved=f; first_seen=true; pending=true; }
            else if(dropped && saved.len==f.len && saved.data==f.data) ++repeats;
        }
        wire.send(f);
    }
    std::vector<Frame> receive(unsigned ms) override {
        auto frames=wire.receive(ms);
        if(pending) {
            for(auto it=frames.begin();it!=frames.end();++it) {
                const auto& b=it->data;
                if(it->id==0x381 && it->len==8 && b[0]==0x91 && b[1]==saved.data[1] &&
                   b[2]==OK && get16(&b[6])==get16(&saved.data[2])) {
                    std::printf("INJECT host ignored one real ACK offset=%u next=%u\n",get16(&b[6]),get16(&b[4]));
                    frames.erase(it); dropped=true; pending=false; break;
                }
            }
        }
        return frames;
    }
};
using Clock=std::chrono::steady_clock;
static void show(const char* dir,const Frame& f) {
    std::printf("%s %03X#",dir,unsigned(f.id));
    for(unsigned i=0;i<f.len;++i) std::printf("%02X",unsigned(f.data[i]));
    std::printf("\n");
}
static bool ping(CanLink& link,uint8_t seq) {
    Frame request{0x301,2,{1,seq}};
    auto t=Clock::now();
    link.send(request);
    const auto end=t+std::chrono::milliseconds(300);
    while(Clock::now()<end) {
        const auto frames=link.receive(10);
        auto arrival=Clock::now();
        if(arrival>end) break;
        for(const auto& f:frames) {
            if(!matches(f,seq)) { show("SKIP",f); continue; }
            show("TX",request);
            show("RX",f);
            std::printf("OK seq=%02X rtt_us=%lld\n",unsigned(seq),
                static_cast<long long>(std::chrono::duration_cast<std::chrono::microseconds>(arrival-t).count()));
            return true;
        }
    }
    show("TX",request);
    std::fprintf(stderr,"TIMEOUT seq=%02X\n",unsigned(seq));
    return false;
}
static bool expect_silence(CanLink& link, const Frame& input) {
    link.send(input);
    show("NEG TX",input);
    auto end=Clock::now()+std::chrono::milliseconds(120);
    while(Clock::now()<end) {
        for(const auto& f:link.receive(10)) {
            if(f.id==0x381) {show("UNEXPECTED",f); return false;}
        }
    }
    std::puts("OK no 381 reply in 120 ms");
    return true;
}
static int parse_number(const char* arg) {
    std::string s(arg);
    size_t used=0;
    int value=std::stoi(s,&used,0);
    if(used!=s.size()) throw std::runtime_error("invalid number");
    return value;
}
int main(int argc,char** argv) try {
    std::setvbuf(stdout,nullptr,_IOLBF,0);
    if(argc<2) throw std::runtime_error("choose usb, trace, check, status, verify, stage, retry, trial, upgrade, install-temp, temp, rate, monitor, monitor-test, stress, imu, imu-watch, pose-watch pose-stream, install-inventory, install-wide or install-imu");
    std::string mode(argv[1]);
    bool transfer=mode=="stage" || mode=="retry";
    bool watching=mode=="monitor" || mode=="monitor-test";
    const bool continuous=mode=="pose-stream" || mode=="pose-fault-stream" || mode=="can-fault-stream";
    const bool reconcile=mode=="reconcile";
    bool diagnostic=mode=="reconcile-test" || reconcile || continuous || mode=="install-inventory" || mode=="install-wide" || watching || mode=="imu" || mode=="pose-watch" || mode=="imu-watch" || mode=="install-imu" || mode=="stress" || mode=="temp" || mode=="rate" || mode=="install-temp" || mode=="verify" || mode=="status" || mode=="trial" || mode=="upgrade";
    if(transfer && argc!=3) throw std::runtime_error("stage requires a binary file");
    if(diagnostic && argc!=2 && !(reconcile && argc==3)) throw std::runtime_error("extra arguments");
    if(!transfer && !diagnostic && ((mode!="usb" && mode!="trace" && mode!="check") || argc>4))
        throw std::runtime_error("bad arguments");
    int count=(!transfer && !reconcile && argc>=3) ? parse_number(argv[2]) : 2;
    int start=argc>=4 ? parse_number(argv[3]) : 0x2a;
    if(count<1 || count>128 || start<0 || start>255) throw std::runtime_error("bad range");
    std::unique_ptr<CanLink> transport;
    if(const char* name=std::getenv("K8C_CAN_IFACE"); name && *name) {
        if(mode=="trace") throw std::runtime_error("raw USB trace unavailable through SocketCAN");
        transport=std::make_unique<SocketCanLink>(name);
        std::printf("SocketCAN %s, standard ID\n",name);
    } else {
        transport=std::make_unique<UsbLink>(mode=="trace");
        std::puts("XCAN-USB classic 500000 bps, standard ID");
    }
    CanLink& link=*transport;
    for(int k=0;k<16;++k) {
        const auto now=Clock::now();
        try { link.receive(3); }
        catch(const CanUnavailable&) { if(!continuous) throw; break; }
        if(Clock::now()-now>=std::chrono::milliseconds(2)) break;
    }
    if(mode=="reconcile-test") {
        BootReadLoss loss(link);
        if(!NodeClient(loss).reconcile("") || !loss.dropped || loss.requests<5)
            throw std::runtime_error("未验证查询丢失后的稳定结果");
        std::printf("PASS 真实节点只读恢复，查询 %u 次，忽略 1 条回复，写命令 0 次。\n",loss.requests);
        return 0;
    }
    if(mode=="stress") {
        can_stress::Bench(link).run();
        return 0;
    }
    if(watching) {
        MonitorWire test(link);
        const bool simulated=mode=="monitor-test";
        NodeClient node(simulated?static_cast<CanLink&>(test):link);
        node.monitor(simulated?&test:nullptr);
        return 0;
    }
    if(transfer || diagnostic) {
        DropOneAck test_link(link);
        if(continuous) {
            ImuFaultOnce fault(link);
            CanSilenceOnce silence(link);
            CanLink* selected=&link;
            if(mode=="pose-fault-stream") selected=&fault;
            if(mode=="can-fault-stream") selected=&silence;
            NodeClient(*selected).live_imu();
            return 0;
        }
        NodeClient node(mode=="retry" ? static_cast<CanLink&>(test_link) : link);
        if(reconcile) return node.reconcile(argc==3?argv[2]:"") ? 0:3;
        node.status(mode=="status");
        if(mode=="trial" || mode=="upgrade") node.update_inactive(mode=="upgrade");
        if(mode=="temp") node.sensor().watch();
        if(mode=="rate") node.sensor().rate();
        if(mode=="install-temp") node.update_inactive(true,NodeClient::Upgrade::Temperature);
        if(mode=="install-inventory") node.update_inactive(true,NodeClient::Upgrade::Inventory);
        if(mode=="install-wide") node.update_inactive(true,NodeClient::Upgrade::Wide);
        if(mode=="install-imu") node.update_inactive(true,NodeClient::Upgrade::Motion);
        if(mode=="imu") node.imu().watch();
        if(mode=="pose-watch") node.imu().watch(600,false,true,50);
        if(mode=="imu-watch") node.imu().watch(200,false,true);
        if(mode=="verify") node.exercise();
        if(transfer) node.upload(argv[2]);
        if(mode=="retry") {
            if(!test_link.dropped || !test_link.repeats) throw std::runtime_error("no matching retry observed");
            std::printf("PASS host ACK-loss injection, identical retransmissions=%u\n",test_link.repeats);
        }
        if(mode!="status") node.status();
        return 0;
    }
    if(mode=="check") {
        if(!ping(link,uint8_t(start-1))) return 1; // live positive control
        if(!expect_silence(link,Frame{0x302,2,{1,0xd1}}) ||
           !expect_silence(link,Frame{0x301,2,{0x7e,0xd2}}) ||
           !expect_silence(link,Frame{0x301,1,{1}})) return 1;
    }
    int valid=0;
    for(;valid<count;++valid) {
        if(valid) std::this_thread::sleep_for(std::chrono::milliseconds(25));
        if(!ping(link,uint8_t(start+valid))) break;
    }
    std::printf("matched=%d/%d\n",valid,count);
    return valid==count ? 0:1;
} catch(const std::exception& e) { std::fprintf(stderr,"error: %s\n",e.what()); return 2; }
