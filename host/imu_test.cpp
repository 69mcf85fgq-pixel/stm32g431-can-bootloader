#include "imu_reader.hpp"
#include <cassert>
#include <cstring>
#include <stdexcept>
#include "node_client.hpp"

// No hardware. Feed a real protocol latch with a startup failure, a
// second fault during confirmation, a wrap and a frozen sample.
static void recovery_trace() {
    unsigned i=0;
    ImuLatch latch{};
    ImuReader reader([&](Frame f) {
        std::array<uint8_t,8> b{};
        ImuSample s{};
        s.who=s.addr=0x68;
        s.axis[2]=16384;
        if(f.data[0]==0x30) ++i;
        if(i==1) s.code=IMU_STARTING;
        if(i==4) s.code=IMU_BUS;
        if(i==12) throw std::runtime_error("end of synthetic CAN");
        unsigned j=i==8 ? 7 : i;
        s.seq=uint16_t(65530+j);
        s.tick=uint32_t(j*50-300u);
        assert(imu_reply(&latch,&s,s.tick,f.data[0],f.data[1],b.data())==8);
        return b;
    },true);
    try { reader.live(); assert(false); }
    catch(const std::runtime_error& e) {
        assert(std::string(e.what())=="end of synthetic CAN");
    }
}

int main(int argc,char** argv) {
    if(argc==2 && std::string(argv[1])=="--recovery") {
        recovery_trace();
        return 0;
    }
    ImuSample s{};
    uint8_t raw[14]={0xc0,0,0,0,0,0,0x66,0x66,0xff,0x7d,0x80,0,0x7f,0xff};
    assert(!imu_unpack(&s,raw));
    assert(s.axis[0]==-16384 && s.axis[3]==-131 && s.axis[4]==-32768 && s.axis[5]==32767);
    assert(ImuReader::norm(s)==1.0);
    s.tick=0xfffffff0u; s.seq=65535; s.addr=0x69; s.who=0x68;
    ImuLatch latch{};
    std::array<uint8_t,8> buf{};
    assert(!imu_reply(&latch,nullptr,1,0x31,5,buf.data()));
    assert(imu_reply(&latch,&s,0x10,0x30,5,buf.data())==8 && buf[4]==0 && buf[7]==32);
    assert(!imu_reply(&latch,nullptr,0x10,0x31,6,buf.data()));
    assert(imu_reply(&latch,&s,0x50,0x30,6,buf.data())==8 && buf[4]==IMU_STALE);
    assert(!imu_reply(&latch,nullptr,0x50,0x31,6,buf.data()));
    // A publication timestamp in the future is invalid even near tick wrap.
    ImuSample future=s; future.tick=20;
    assert(imu_reply(&latch,&future,16,0x30,7,buf.data())==8 && buf[4]==IMU_STALE);
    for(unsigned fail=0;fail<4;fail++) {
        ImuSample live=s;
        ImuReader r([&](Frame f){
            assert(f.id==0x301 && f.len==2);
            std::array<uint8_t,8> b{};
            assert(imu_reply(&latch,&live,0x10,f.data[0],f.data[1],b.data())==8);
            // Another sample was published immediately after the latch.
            live.seq=0;live.tick=8;live.axis[3]=444; // 8ms before the next query
            if(fail==1 && b[0]==0xb4) b[2]^=1;
            if(fail==2 && b[0]==0xb1) b[1]^=1;
            if(fail==3 && b[0]==0xb0) b[6]=0x70;
            return b;
        });
        try {
            auto t=r.snapshot();
            assert(!fail && t.seq==65535 && t.tick==s.tick && t.addr==0x69);
            assert(!std::memcmp(t.axis,s.axis,sizeof(s.axis)));
            assert(r.snapshot().seq==0);
        } catch(const std::runtime_error& e) {
            if(!fail) throw;
            const char *why=fail==1?"跨帧":fail==2?"请求号":"WHO_AM_I";
            assert(std::strstr(e.what(),why));
        }
    }
    std::memset(raw,0,sizeof(raw));
    assert(imu_unpack(&s,raw)==IMU_BAD_DATA);
    std::memset(raw,255,sizeof(raw));
    assert(imu_unpack(&s,raw)==IMU_BAD_DATA);
    struct Guard:CanLink {
        bool status_test=false,changed=false;
        unsigned boot_reads=0;
        uint8_t version=4,slot=1,phase=0,q=0,op=0;
        unsigned sent=0;
        void send(const Frame& f) override {
            assert(f.len==2 && f.id==0x301);
            op=f.data[0]; q=f.data[1]; ++sent;
            assert(op==1 || op==6 || op==7 || (status_test && ((op>=2 && op<=5) || op==0x36 || op==0x37)));
        }
        std::vector<Frame> receive(unsigned) override {
            Frame f{0x381,uint8_t(op==1?4:8),{uint8_t(0x80|op),q}};
            if(op==1){f.data[2]=1;f.data[3]=version;}
            if(op==6){f.data[2]=slot;f.data[3]=phase;f.data[4]=13+(changed && ++boot_reads>1);}
            return {f};
        }
    } guard;
    auto denied=[&](NodeClient::Upgrade kind){
        try { NodeClient(guard).update_inactive(true,kind);assert(false); }
        catch(const std::runtime_error&) {}
    };
    denied(NodeClient::Upgrade::Motion); // v1.4 unexpected slot
    guard.slot=0; guard.phase=2;denied(NodeClient::Upgrade::Motion);
    guard.phase=0;guard.version=5;
    denied(NodeClient::Upgrade::Motion);
    denied(NodeClient::Upgrade::Temperature);
    denied(NodeClient::Upgrade::Legacy);
    denied(NodeClient::Upgrade::Wide); // v1.5 in the wrong slot
    guard.slot=1; guard.phase=2; denied(NodeClient::Upgrade::Wide);
    guard.phase=0; guard.version=6; guard.slot=0;
    denied(NodeClient::Upgrade::Wide);
    denied(NodeClient::Upgrade::Motion);
    denied(NodeClient::Upgrade::Temperature);
    denied(NodeClient::Upgrade::Legacy);
    assert(matches(Frame{0x381,4,{0x81,11,1,6}},11));
    assert(matches(Frame{0x381,4,{0x81,11,1,7}},11));
    assert(!matches(Frame{0x381,4,{0x81,11,1,8}},11));
    guard.slot=1;denied(NodeClient::Upgrade::Inventory);
    guard.slot=0;guard.phase=2;denied(NodeClient::Upgrade::Inventory);
    guard.phase=0;guard.version=4;denied(NodeClient::Upgrade::Inventory);
    guard.version=7;guard.slot=1;
    denied(NodeClient::Upgrade::Inventory);denied(NodeClient::Upgrade::Wide);
    guard.version=6;guard.slot=0;
    guard.status_test=true;
    guard.phase=2;
    NodeClient(guard).status();
    guard.phase=0;
    NodeClient(guard).status();
    guard.version=7;guard.slot=1;
    NodeClient(guard).status();
    guard.changed=true;
    try { NodeClient(guard).status(); assert(false); }
    catch(const std::runtime_error& e){
        assert(std::string(e.what()).find("读分区期间")!=std::string::npos);
    }
    std::puts("PASS v1.7 inventory across distinct request IDs, changed generation rejected");
    std::puts("PASS IMU signed axes, temperature skip, WHO, bad data, stale, wrap, pinning, mixed frames, activation guards");
}
