#pragma once
#include "transport.hpp"
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/socket.h>
#include <poll.h>
#include <unistd.h>
#include <algorithm>
#include <cerrno>
#include <system_error>
#include <string>

/* The launcher resolves the device by its USB parent. Index 0 is reserved
 * for an RX-only kernel/API test, never for a transmit operation. */
class SocketCanLink final : public CanLink {
    int fd=-1;
    unsigned index=0;
    static void syscheck(int rc,const char* msg) {
        if(rc<0) throw std::system_error(errno,std::generic_category(),msg);
    }
public:
    SocketCanLink(const SocketCanLink&)=delete;
    SocketCanLink& operator=(const SocketCanLink&)=delete;
    explicit SocketCanLink(const std::string& name) {
        if(!name.empty()) {
            index=::if_nametoindex(name.c_str());
            if(!index) throw std::runtime_error("unknown CAN interface");
        }
        fd=::socket(PF_CAN,SOCK_RAW|SOCK_CLOEXEC|SOCK_NONBLOCK,CAN_RAW);
        syscheck(fd,"PF_CAN");
        try {
            constexpr can_filter mask{0x381,CAN_SFF_MASK|CAN_EFF_FLAG|CAN_RTR_FLAG};
            syscheck(::setsockopt(fd,SOL_CAN_RAW,CAN_RAW_FILTER,&mask,sizeof(mask)),"set CAN filter");
            sockaddr_can addr{};
            addr.can_family=AF_CAN; addr.can_ifindex=static_cast<int>(index);
            syscheck(::bind(fd,reinterpret_cast<sockaddr*>(&addr),sizeof(addr)),"bind CAN");
            can_filter got{};
            socklen_t sz=sizeof(got);
            syscheck(::getsockopt(fd,SOL_CAN_RAW,CAN_RAW_FILTER,&got,&sz),"get CAN filter");
            if(sz!=sizeof(got) || got.can_id!=mask.can_id || got.can_mask!=mask.can_mask)
                throw std::runtime_error("unexpected filter readback");
        } catch(...) { ::close(fd); throw; }
    }
    ~SocketCanLink() override { ::close(fd); }
    void send(const Frame& f) override {
        if(!index) throw std::logic_error("RX-only test");
        if(f.id>CAN_SFF_MASK || f.len>CAN_MAX_DLEN) throw std::invalid_argument("classic SFF only");
        can_frame raw{};
        raw.can_id=f.id;
        raw.can_dlc=f.len;
        std::copy_n(f.data.begin(),f.len,raw.data);
        auto n=::write(fd,&raw,sizeof raw);
        if(n<0 && (errno==ENETDOWN || errno==ENOBUFS || errno==EAGAIN))
            throw CanUnavailable("SocketCAN 暂时无法发送");
        syscheck(int(n),"write CAN");
        if(n!=CAN_MTU) throw std::runtime_error("short CAN write");
    }
    std::vector<Frame> receive(unsigned ms) override {
        pollfd p{fd,POLLIN,0};
        int rc=::poll(&p,1,static_cast<int>(ms));
        if(rc<0 && errno==EINTR) return {};
        syscheck(rc,"CAN poll");
        if(!rc) return {};
        if(p.revents&(POLLHUP|POLLNVAL)) throw std::runtime_error("CAN link closed");
        if(p.revents&POLLERR) throw CanUnavailable("SocketCAN 链路异常");
        can_frame raw{};
        auto n=::read(fd,&raw,sizeof raw);
        if(n<0 && (errno==EAGAIN || errno==EINTR)) return {};
        if(n<0 && errno==ENETDOWN) throw CanUnavailable("SocketCAN 接口未就绪");
        syscheck(int(n),"read CAN");
        if(n!=CAN_MTU || raw.can_id!=0x381 || raw.can_dlc>8) return {};
        Frame f{0x381,raw.can_dlc,{}};
        std::copy_n(raw.data,f.len,f.data.begin());
        return {f};
    }
};
