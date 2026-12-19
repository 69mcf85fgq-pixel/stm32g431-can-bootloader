// No CAN hardware. Exercise retries through the actual NodeClient + latch.
#include "node_client.hpp"
#include <cassert>
#include <cstring>

struct Bench : CanLink {
    Frame tx{}, delayed{};
    ImuLatch latch{};
    ImuSample sample{};
    unsigned versions=0, group=0;
    bool invalid=false;

    void send(const Frame& f) override {
        assert(f.id==0x301 && f.len==2);
        tx=f;
        const auto op=f.data[0];
        assert(op==1 || op==6 || op==7 || (op>=0x30 && op<=0x34));
        if(op==1 && ++versions<=3 && !invalid)
            throw QueryTimeout("simulated startup timeout");
        if(op==0x30) {
            ++group;
            sample.addr=sample.who=0x68;
            sample.tick=group*50;
            sample.seq=uint16_t(group);
            sample.axis[2]=16384;
            if(group==5) throw CanUnavailable("simulated bus off during confirmation");
            if(group==9) throw std::runtime_error("done");
        }
    }
    std::vector<Frame> receive(unsigned) override {
        auto op=tx.data[0], key=tx.data[1];
        Frame rx{0x381,8,{uint8_t(op|0x80),key}};
        if(op==1) {
            rx.len=4; rx.data[2]=1; rx.data[3]=invalid?4:(versions==4?6:5);
        } else if(op>=0x30) {
            assert(imu_reply(&latch,&sample,sample.tick,op,key,rx.data.data())==8);
            if(group==4 && op==0x32) {
                delayed=rx;
                throw QueryTimeout("missing middle fragment");
            }
            if(group==6 && op==0x32) {
                assert(delayed.data[1]!=key);
                return {delayed,rx};
            }
        }
        return {rx};
    }
};
int main() {
    Bench b;
    try { NodeClient(b).live_imu(); assert(false); }
    catch(const std::runtime_error& e) { assert(!std::strcmp(e.what(),"done")); }
    assert(b.versions==6 && b.group==9);
    b.invalid=true;
    try { NodeClient(b).live_imu(); assert(false); }
    catch(const std::runtime_error& e) { assert(std::strstr(e.what(),"版本")); }
    assert(b.versions==7 && b.group==9);
}
