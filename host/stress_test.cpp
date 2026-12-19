#include "stress.hpp"
#include "node_client.hpp"
#include <cassert>
#include <set>

using namespace can_stress;

struct Fake final : CanLink {
    std::set<unsigned> tokens;
    std::vector<Frame> pending;
    unsigned total=0, biggest=0;
    bool trial=false, corrupt=false, fail_count=false;
    void send(const Frame& f) override {
        auto op=f.data[0], q=f.data[1];
        assert(f.id==0x301 && f.len==2 && tokens.insert(q).second);
        ++total;
        Frame r{0x381,uint8_t(op==1?4:8),{uint8_t(op|0x80),q}};
        switch(op) {
        case 1: r.data[2]=1; r.data[3]=4; break;
        case 5: case 7: break;
        case 6: r.data[3]=trial?2:0; break;
        case 2: put32(&r.data[4],uint32_t(0xffffffd0u+total)); break;
        case 3:
            put16(&r.data[2],uint16_t(65500+total));
            if(fail_count && total>=10) r.data[6]=1;
            put16(&r.data[4],uint16_t(65499+total));
            break;
        case 4: put16(&r.data[6],7); break;
        case 0xe: break;
        default: assert(false && "unexpected opcode");
        }
        pending.insert(pending.begin(),r);
        biggest=std::max(biggest,unsigned(pending.size()));
    }
    std::vector<Frame> receive(unsigned) override {
        std::vector<Frame> all;
        all.swap(pending);
        if(corrupt && all.size()==4) {
            all[1].data[0]=0x83; // wrong operation for Q corresponding to 04
            corrupt=false;
        }
        return all;
    }
};

int main() {
    // Direct matching tests with controlled time, independent of sleep jitter.
    Clock::time_point t{};
    Frame f{0x381,8,{0x83,10}};
    Group g(10,2);
    assert(g.accept(f,t+Ms(300))==0 && g.got==1);
    assert(g.accept(f,t)<0 && g.dup==1);
    f.data[1]=9;
    assert(g.accept(f,t)<0);
    f.data[1]=11; f.len=4;
    assert(g.accept(f,t)<0);
    f.len=8; f.data[0]=0x82;
    assert(g.accept(f,t)<0);
    f.data[0]=0x83; f.id=0x301;
    assert(g.accept(f,t)<0 && g.stray==4);
    f.id=0x381;
    assert(g.accept(f,t+Ms(301))<0 && g.late==1 && g.got==1);
    assert(rank_us({},95)==-1 && rank_us({1,2,3,4},95)==4 && rank_us({2,3},50)==2);
    Counts a(Data{0,0,255,255,254,255,255,254});
    Counts b(Data{0,0,1,0,0,0,0,1});
    auto diff=b.delta(a);
    assert(diff.rx==2 && diff.tx==2 && diff.lost==1 && diff.failed==3 && !diff.exact(2));
    try { Group bad(254,4); assert(false); } catch(const std::invalid_argument&) {}
    std::puts("OFFLINE synthetic nodes only. Timing is not hardware evidence.");
    Fake normal;
    NodeClient(normal).status(true);
    assert(normal.total==7 && normal.biggest==4);
    Fake boot;
    NodeClient(boot).status();
    assert(boot.total==7 && boot.biggest==1);
    Fake missing;
    missing.corrupt=true;
    NodeClient(missing).status(true);
    assert(missing.total==11 && !missing.corrupt);
    Fake lost;
    lost.fail_count=true;
    try { Bench(lost).run(); assert(false); } catch(const std::runtime_error&) {}
    assert(lost.total==6+4+4+4+8+4 && lost.biggest==1);
    Fake trial;
    trial.trial=true;
    try { Bench(trial).run(); assert(false); } catch(const std::runtime_error&) {}
    assert(trial.total==2);
    Fake ok;
    Bench(ok).run();
    assert(ok.biggest==8 && ok.total==251);
    std::puts("PASS batched status, serial boot path, fallback with fresh IDs, early stop, read-only budget, merged/reordered replies, duplicates, stale frames, deadlines, wrap, trial guard");
}
