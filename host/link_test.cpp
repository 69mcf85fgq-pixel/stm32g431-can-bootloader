#include "link_health.hpp"
#include <cassert>
#include <cstdio>
// Reproduce the sample order in evidence/retry-button-uRitYM.log. The
// original host did not log uptime per round, so the ticks here are synthetic.
static void button_reset() {
    LinkHealth h;
    for(unsigned i=0;i<4;++i) h.observe(760000u+500*i,1521+i,500,0);
    for(unsigned i=1;i<=6;++i) {
        h.timeout();
        assert(h.misses==i);
        assert(h.state==(i<3?LinkHealth::Suspect:LinkHealth::Offline));
        assert(h.outages==unsigned(i>=3));
    }
    h.observe(40,1,500,0);
    assert(!h.misses && h.state==LinkHealth::Recovering && h.restarts==1);
    h.observe(490,1,500,0);
    assert(!h.recoveries && h.state==LinkHealth::Recovering);
    for(unsigned n=2;n<=13;++n) {
        h.observe(490+(n-1)*500,n,500,0);
        assert(h.state==LinkHealth::Online);
    }
    assert(h.outages==1 && h.recoveries==1 && h.restarts==1);
    std::puts("PASS button-reset pattern: six missing replies, one outage, #1 #1 #2, one recovery");
}
int main() {
    button_reset();
    LinkHealth h;
    h.observe(0xfffffff0u,65535,500,0);
    h.observe(484,0,500,0);
    assert(h.state==LinkHealth::Online && !h.restarts);
    h.timeout(); h.timeout();
    assert(h.state==LinkHealth::Suspect && !h.outages);
    h.observe(1984,3,500,0);
    assert(h.state==LinkHealth::Online && !h.misses);
    for(int i=0;i<5;++i) h.timeout();
    assert(h.state==LinkHealth::Offline && h.outages==1);
    h.observe(4984,9,500,0);
    h.observe(4990,9,500,0);
    assert(h.state==LinkHealth::Recovering);
    h.timeout(); assert(h.state==LinkHealth::Offline);
    h.observe(6200,12,500,0);
    h.observe(6700,13,500,0);
    assert(h.state==LinkHealth::Online && h.recoveries==1);
    h.observe(7800,13,500,0); assert(h.state==LinkHealth::SampleFault);
    h.observe(8300,14,500,2); assert(h.state==LinkHealth::SampleFault);
    h.observe(200,1,500,0);
    assert(h.state==LinkHealth::Online && h.restarts==1);
    std::puts("PASS communication loss, recovery, stale data, invalid sensor, wrap and restart");
}
