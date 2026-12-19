// Passive, bounded observation of the G431 bench. No send/write on the CAN fd.
#include <linux/can.h>
#include <linux/can/error.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/epoll.h>
#include <sys/socket.h>
#include <sys/timerfd.h>
#include <unistd.h>
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <stdexcept>
#include <system_error>

static int checked(int rc, const char *what) {
    if (rc < 0) throw std::system_error(errno, std::generic_category(), what);
    return rc;
}
struct Fd {
    int n;
    explicit Fd(int fd) : n(checked(fd,"open fd")) {}
    ~Fd() { close(n); }
    Fd(const Fd&) = delete;
    Fd& operator=(const Fd&) = delete;
};
int main(int argc, char **argv) try {
    if (argc != 2) throw std::runtime_error("usage: can-watch IFACE");
    const auto index = if_nametoindex(argv[1]);
    if (!index) throw std::runtime_error("invalid CAN interface");
    Fd can(socket(PF_CAN, SOCK_RAW|SOCK_NONBLOCK|SOCK_CLOEXEC, CAN_RAW));
    constexpr canid_t mask = CAN_SFF_MASK|CAN_EFF_FLAG|CAN_RTR_FLAG;
    const can_filter ids[] = {{0x301,mask},{0x381,mask}};
    const can_err_mask_t errors=CAN_ERR_MASK;
    const int enable=1;
    checked(setsockopt(can.n,SOL_CAN_RAW,CAN_RAW_FILTER,ids,sizeof(ids)),"filters");
    checked(setsockopt(can.n,SOL_CAN_RAW,CAN_RAW_ERR_FILTER,&errors,sizeof(errors)),"errors");
    checked(setsockopt(can.n,SOL_SOCKET,SO_RXQ_OVFL,&enable,sizeof(enable)),"overflow");
    sockaddr_can addr{};
    addr.can_family=AF_CAN;
    addr.can_ifindex=static_cast<int>(index);
    checked(bind(can.n,reinterpret_cast<sockaddr*>(&addr),sizeof(addr)),"bind");
    Fd timer(timerfd_create(CLOCK_MONOTONIC,TFD_NONBLOCK|TFD_CLOEXEC));
    Fd poller(epoll_create1(EPOLL_CLOEXEC));
    const itimerspec spec{{0,0},{5,0}};
    checked(timerfd_settime(timer.n,0,&spec,nullptr),"timer");
    for(int fd : {timer.n,can.n}) {
        epoll_event event{};
        event.events=EPOLLIN;
        event.data.fd=fd;
        checked(epoll_ctl(poller.n,EPOLL_CTL_ADD,fd,&event),"epoll add");
    }
    unsigned tx=0,rx=0,err=0,busoff=0,restarted=0,drops=0;
    std::printf("READY %s 5s filters=301,381 + error frames\n",argv[1]);
    std::fflush(stdout);
    bool done=false;
    while(!done) {
        epoll_event events[2]{};
        int count=epoll_wait(poller.n,events,2,-1);
        if (count<0 && errno==EINTR) continue;
        checked(count,"epoll wait");
        for(int i=0;i<count;i++) {
            if(events[i].events & (EPOLLHUP|EPOLLERR))
                throw std::runtime_error("interface down or descriptor error");
            if(events[i].data.fd==timer.n) { done=true; break; }
            // Bound work even on a busy bus so the deadline is still serviced.
            for(int k=0;k<64;k++) {
                can_frame frame{};
                iovec io{&frame,sizeof(frame)};
                alignas(cmsghdr) unsigned char control[CMSG_SPACE(sizeof(unsigned))]{};
                msghdr msg{};
                msg.msg_iov=&io; msg.msg_iovlen=1;
                msg.msg_control=control; msg.msg_controllen=sizeof(control);
                const int n=recvmsg(can.n,&msg,0);
                if(n<0 && (errno==EAGAIN||errno==EINTR)) break;
                checked(n,"recvmsg");
                if(n!=CAN_MTU || msg.msg_flags & (MSG_TRUNC|MSG_CTRUNC))
                    throw std::runtime_error("truncated message");
                for(auto *c=CMSG_FIRSTHDR(&msg);c;c=CMSG_NXTHDR(&msg,c))
                    if(c->cmsg_level==SOL_SOCKET && c->cmsg_type==SO_RXQ_OVFL &&
                       c->cmsg_len>=CMSG_LEN(sizeof(drops)))
                        std::memcpy(&drops,CMSG_DATA(c),sizeof(drops));
                if(frame.can_id & CAN_ERR_FLAG) {
                    ++err;
                    busoff+=!!(frame.can_id&CAN_ERR_BUSOFF);
                    restarted+=!!(frame.can_id&CAN_ERR_RESTARTED);
                } else if(frame.can_id==0x301) ++tx;
                else if(frame.can_id==0x381) ++rx;
            }
        }
    }
    std::printf("301=%u 381=%u error_frames=%u bus_off=%u restarted=%u rxq_overflow=%u\n",
                tx,rx,err,busoff,restarted,drops);
    return (err||drops||!tx||tx!=rx) ? 1 : 0;
} catch(const std::exception &e) {
    std::fprintf(stderr,"watch: %s\n",e.what());
    return 2;
}
