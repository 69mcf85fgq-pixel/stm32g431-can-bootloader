// No hardware backend: run the production client, staging engine and boot policy.
// Hardware reset, flash, sensor health and CAN delivery are simulated here.
extern "C" {
#include "../boot/layout.h"
}
#include "node_client.hpp"
#include <cassert>
#include <iostream>
#include <limits>

namespace {
bool demonstrating=false;
enum class Fault { None, InstallAck, ConfirmAck, Both, NotDelivered, ConfirmNotDelivered,
    BadAck, Rejected, WrongVersion, WrongGeneration, Torn, NoReadback, RetryRead,
    Rollback, ResetFlag, TrialFault, Health, LateAck, Watchdog, WrongFinal, Wrap };
struct Bench final : CanLink {
    const Fault mode;
    BootState state{4,0x10200,0,SLOT_A,NO_SLOT,STABLE};
    Transfer stage{};
    unsigned installs=0,confirms=0,reads=0,clocks=0,reason=NORMAL,flags=0;
    uint8_t running=SLOT_A;
    Frame reply{};
    bool drop=false;
    explicit Bench(Fault f): mode(f) {
        if(mode==Fault::Wrap) state.generation=UINT32_MAX-1;
    }
    void rollback() {
        auto d=choose_boot(&state,true,true);
        assert(d.commit_first && d.slot==SLOT_A);
        state=d.next;running=d.slot;reason=REVERTED;flags=1u<<29;
    }
    void send(const Frame& f) override {
        assert(f.id==0x301);
        const auto& p=f.data;
        reply=Frame{0x381,8,{uint8_t(p[0]|0x80),p[1]}};
        drop=false;
        auto& b=reply.data;
        if(p[0]>=0x10 && p[0]<=0x13) {
            assert(!installs);
            if(demonstrating && p[0]==0x11 && get16(&p[2])%256==0)
                std::this_thread::sleep_for(std::chrono::milliseconds(65));
            assert(transfer_cmd(&stage,p.data(),f.len,1,b.data())==8);
            return;
        }
        if(p[0]==INSTALL) {
            assert(++installs==1 && !confirms && stage.state==VERIFIED && p[1]==stage.token &&
                   f.len==8 && p[2]==SLOT_B && p[3]==0xa5 && get32(&p[4])==stage.actual_crc);
            if(mode==Fault::Rejected) { b[2]=2; return; }
            if(mode==Fault::NotDelivered) {drop=true;return;}
            BootState ready{};
            assert(propose(&state,SLOT_B,0x10300,&ready));
            auto d=choose_boot(&ready,true,true);
            assert(d.commit_first && d.slot==SLOT_B);
            state=d.next; running=d.slot;reason=TEST_BOOT;flags=1u<<28;
            b[3]=SLOT_A; put32(&b[4],mode==Fault::BadAck ? 0x10200 : 0x10300);
            drop=mode==Fault::InstallAck || mode==Fault::Both;
            if(mode==Fault::Rollback) rollback();
            return;
        }
        if(p[0]==CONFIRM) {
            assert(++confirms==1 && installs==1 && f.len==8 && p[2]==SLOT_B &&
                   p[3]==0xa5 && get32(&p[4])==state.generation);
            if(mode==Fault::ConfirmNotDelivered) {drop=true;return;}
            BootState next{};
            assert(confirm_trial(&state,SLOT_B,0x10300,true,&next));
            state=next; reason=ACCEPTED;
            b[3]=running;put32(&b[4],0x10300);
            drop=mode==Fault::ConfirmAck || mode==Fault::Both;
            if(mode==Fault::WrongFinal) state.generation++;
            return;
        }
        assert(f.len==2 && p[0]>=1 && p[0]<=7);
        if(installs && p[0]==6) {
            ++reads;
            if(mode==Fault::NoReadback || (mode==Fault::RetryRead && reads==1)) drop=true;
            if(mode==Fault::Watchdog && clocks>=2 && state.phase==TRIAL) rollback();
        }
        switch(p[0]) {
        case 1: reply.len=4; b[2]=1;b[3]=running==SLOT_A ? 2 : mode==Fault::WrongVersion ? 5:3;break;
        case 2: put32(&b[4],200+(++clocks)*150);break;
        case 3: b[6]=(mode==Fault::Health && installs);break;
        case 4: put16(&b[2],200);put16(&b[4],260);break;
        case 5: break;
        case 6:
            b[2]=running;b[3]=state.phase;
            put32(&b[4],state.generation+(installs && (mode==Fault::WrongGeneration ||
                                            (mode==Fault::Torn && !(reads%2)))));
            break;
        case 7:
            b[2]=uint8_t(reason);b[3]=installs && mode==Fault::TrialFault;
            put32(&b[4],mode==Fault::ResetFlag?0:flags);break;
        }
    }
    std::vector<Frame> receive(unsigned ms) override {
        if(drop) {
            if(mode==Fault::InstallAck) { // real call() clock, no transport exception
                std::this_thread::sleep_for(std::chrono::milliseconds(ms));
                return {};
            }
            throw QueryTimeout("test silence");
        }
        if(mode==Fault::LateAck && installs && reply.data[0]==0x86) {
            auto stale=reply; stale.data[1]--;stale.data[2]^=1;
            return {Frame{0x381,8,{0xa0,1}},stale,reply};
        }
        return {reply};
    }
};

void no_wait(unsigned) {}
void scenario(const char* name,Fault fault,bool expected,unsigned confirms) {
    Bench link(fault);
    bool success=false;
    try {
        NodeClient node(link,no_wait);
        node.update_inactive(fault!=Fault::Watchdog);
        success=true;
    } catch(const std::runtime_error& e) {
        std::cout<<"STOP "<<e.what()<<"\n";
    }
    assert(success==expected && link.installs==1 && link.confirms==confirms);
    if(fault==Fault::NoReadback) assert(link.reads==4);
    if(fault==Fault::Torn) assert(link.reads==8);
    std::cout<<"CASE "<<name<<" install="<<link.installs<<" confirm="<<link.confirms
             <<" result="<<(success?"verified":"blocked")<<"\n";
}

void read_only() {
    Bench b(Fault::None);
    NodeClient client(b,no_wait);
    assert(client.reconcile(""));
    assert(!client.reconcile("A-2-3-4"));
    b.state.generation=7;b.running=SLOT_B;b.reason=ACCEPTED;b.flags=1u<<28;
    assert(client.reconcile("A-2-3-4"));
    assert(!client.reconcile("A-2-3-5"));
    b.reason=NORMAL;
    assert(!client.reconcile("A-2-3-4"));
    for(auto key:{"X-2-3-4","A-2-3-4294967296","A-2-3-04","A-2-3","A-3-4-4","A-2-3-4x"}) {
        bool rejected=false;
        try {client.reconcile(key);} catch(const std::runtime_error&) { rejected=true; }
        assert(rejected);
    }
    assert(b.installs==0 && b.confirms==0 && b.stage.state==IDLE);
}
}
int main(int argc,char** argv) {
    using F=Fault;
    if(argc==3 && std::string(argv[1])=="--demo") {
        const std::string name=argv[2];
        if(name!="normal" && name!="lost" && name!="rollback" && name!="blocked") return 2;
        std::setvbuf(stdout,nullptr,_IOLBF,0);
        demonstrating=true;
        const auto fault=name=="normal" ? F::None : name=="lost" ? F::Both :
                         name=="rollback" ? F::Watchdog : F::NotDelivered;
        Bench link(fault);
        std::puts("SIMULATION  内存节点 A v1.2 → B v1.3，不打开 CAN 设备");
        try {
            NodeClient node(link,[](unsigned ms){
                std::this_thread::sleep_for(std::chrono::milliseconds(std::min(2400u,ms)));
            });
            node.status();
            node.update_inactive(fault!=F::Watchdog);
            std::printf("SIM_DONE install=%u confirm=%u\n",link.installs,link.confirms);
            return 0;
        } catch(const std::exception& e) {
            std::printf("STOP %s\nSIM_STOP install=%u confirm=%u\n",e.what(),link.installs,link.confirms);
            return 3;
        }
    }
    if(argc!=1) return 2;
    // The GUI approval must bind both the initial generation and the selected image.
    auto bytes=package::read("build/ab/app-b.bin",LIMIT_BYTES);
    std::string token=std::to_string(get32(bytes.data()+bytes.size()-4));
    for(auto stale:{std::string("A-2-3-4-invalid"),"A-2-3-5-"+token}) {
        Bench b(F::None);
        NodeClient c(b,no_wait);
        assert(setenv("K8C_UI_EXPECT",stale.c_str(),1)==0);
        bool rejected=false;
        try { c.update_inactive(true); } catch(const std::runtime_error& e) {
            rejected=std::string(e.what()).find("设备代次或固件已改变")!=std::string::npos;
        }
        assert(rejected && !b.installs && !b.confirms && b.stage.state==IDLE);
    }
    assert(setenv("K8C_UI_EXPECT",("A-2-3-4-"+token).c_str(),1)==0);
    scenario("desktop-guard",F::None,true,1);
    assert(unsetenv("K8C_UI_EXPECT")==0);

    scenario("baseline",F::None,true,1);
    scenario("install-ACK-lost",F::InstallAck,true,1);
    scenario("confirm-ACK-lost",F::ConfirmAck,true,1);
    scenario("both-ACKs-lost",F::Both,true,1);
    scenario("install-never-arrived",F::NotDelivered,false,0);
    scenario("confirm-never-arrived",F::ConfirmNotDelivered,false,1);
    scenario("invalid-ACK",F::BadAck,false,0);
    scenario("explicit-reject",F::Rejected,false,0);
    scenario("wrong-version",F::WrongVersion,false,0);
    scenario("wrong-generation",F::WrongGeneration,false,0);
    scenario("changing-snapshot",F::Torn,false,0);
    scenario("no-readback",F::NoReadback,false,0);
    scenario("one-read-lost",F::RetryRead,true,1);
    scenario("already-rolled-back",F::Rollback,false,0);
    scenario("reset-cause-mismatch",F::ResetFlag,false,0);
    scenario("boot-fault",F::TrialFault,false,0);
    scenario("health-failed",F::Health,false,0);
    scenario("stale-replies",F::LateAck,true,1);
    scenario("intentional-watchdog",F::Watchdog,true,0);
    scenario("wrong-final-generation",F::WrongFinal,false,1);
    scenario("generation-wrap",F::Wrap,true,1);
    read_only();
    std::puts("PASS 21 upgrade paths and read-only reconciliation (simulation only)");
}
