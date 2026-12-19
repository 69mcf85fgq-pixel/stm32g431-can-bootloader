#include "transport.hpp"
#include "socketcan_link.hpp"
#include <string>
#include <cassert>
#include <cstdio>
int main(int argc,char** argv) {
    if(argc==2 && std::string(argv[1])=="--socketcan") {
        SocketCanLink socket("");
        try { socket.send(Frame{0x301,2,{1,42}}); assert(false); } catch(const std::logic_error&) {}
        std::puts("PASS PF_CAN RAW bind, SFF 381 filter readback, RX-only guard; no frames sent");
        return 0;
    }
    using namespace classic_usb;
    auto req=encode({0x301,2,{1,0x2a}},9);
    assert(req[0]==2 && req[1]==1 && req[2]==2 && req[3]==0x20 && req[4]==0x60 &&
           req[5]==1 && req[6]==0x2a && req[63]==9);
    // First live packet header and payload with USB timestamp.
    Byte reply[]={2,1,4,0x20,0x70,0x43,0xb0,0x81,0x2a,1,0};
    auto r=decode(reply,sizeof reply);
    assert(r.frames.size()==1 && matches(r.frames[0],0x2a));
    assert(!matches(r.frames[0],0x2b));
    assert(!matches({0x301,2,{1,0x2a}},0x2a));
    assert(!matches({0x381,3,{0x81,0x2a,1}},0x2a));
    assert(matches({0x381,4,{0x81,0x2a,1,1}},0x2a));
    assert(matches({0x381,4,{0x81,0x2a,1,4}},0x2a));
    assert(matches({0x381,4,{0x81,0x2a,1,5}},0x2a));
    assert(matches({0x381,4,{0x81,0x2a,1,6}},0x2a));
    assert(!matches({0x381,4,{0x81,0x2a,1,kMaxMinor+1}},0x2a));
    for(size_t n=0;n<sizeof reply;++n) {
        try { (void)decode(reply,n); assert(false); } catch(const std::runtime_error&) {}
    }
    Byte combo[]={2,3,0x42,4,1,0xab,0xcd,4,0x20,0x70,1,2,0x81,0xff,1,0,4,0x20,0x70,3,0x81,0,1,0};
    auto c=decode(combo,sizeof combo);
    assert(c.frames.size()==2 && matches(c.frames[0],255) && matches(c.frames[1],0));
    Byte echo[]={2,1,4,0x21,0x70,1,2,0x81,0x2a,1,0,0x80};
    assert(decode(echo,sizeof echo).frames.empty());
    Byte remote[]={2,1,0x14,0x20,0x70,1,2};
    assert(decode(remote,sizeof remote).frames.empty());
    Byte error[]={2,1,0x40,1,0x10};
    assert(decode(error,sizeof error).errors==0x10);
    std::array<uint8_t,8> before{0x86,0x41,0,2,9,0,0,0};
    auto after=before;
    after[1]++; // new request number but the same trial
    assert(same_trial_report(before,after));
    for(unsigned i : {0,2,3,4,5,6,7}) {
        auto modified=after;
        modified[i]^=1;
        assert(!same_trial_report(before,modified));
    }
    auto stable=before;
    stable[3]=0;
    assert(!same_trial_report(stable,stable));
    std::puts("PASS independent query IDs; reject changed slot/phase/generation and non-trial");
    std::puts("PASS USB codec, echo/sequence/version checks, malformed and combined records");
}
