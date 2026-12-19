#pragma once
#include "transport.hpp"
#include <cstdio>
#include <thread>
#include <string>
#if __has_include(<libusb-1.0/libusb.h>)
#include <libusb-1.0/libusb.h>
#else
// The K8C image ships the shared library without the development package.
extern "C" {
struct libusb_context;
struct libusb_device_handle;
int libusb_init(libusb_context**);
void libusb_exit(libusb_context*);
libusb_device_handle* libusb_open_device_with_vid_pid(libusb_context*,uint16_t,uint16_t);
void libusb_close(libusb_device_handle*);
int libusb_claim_interface(libusb_device_handle*,int);
int libusb_release_interface(libusb_device_handle*,int);
int libusb_bulk_transfer(libusb_device_handle*,unsigned char,unsigned char*,int,int*,unsigned int);
const char* libusb_error_name(int);
}
#endif

class UsbLink final : public CanLink {
    libusb_context* ctx=nullptr;
    libusb_device_handle* dev=nullptr;
    bool claimed=false;
    bool bus_off=false;
    uint8_t count=0;
    bool trace=false;
    static void check(int status) {
        if(status<0) throw std::runtime_error(libusb_error_name(status));
    }
    int transfer(unsigned char ep,uint8_t* p,int len,unsigned timeout) {
        int done=0;
        int status=libusb_bulk_transfer(dev,ep,p,len,&done,timeout);
        // libusb timeout can coexist with received bytes. Only pass those
        // bytes to the bounded record decoder, never replay a timed-out write.
        if(ep==0x82 && status==-7) {
            if(!done) return 0;
            std::fprintf(stderr,"USB read timeout with %d bytes, checking record\n",done);
        } else if(status<0) {
            throw std::runtime_error(std::string(libusb_error_name(status))+" endpoint="+
                std::to_string(ep)+" transferred="+std::to_string(done)+"/"+std::to_string(len));
        }
        if(!(ep&0x80) && done!=len) throw std::runtime_error("short USB write");
        if(trace && ep==0x82 && done) {
            std::fprintf(stderr,"RX USB [%d]",done);
            for(int i=0;i<done && i<36;++i) std::fprintf(stderr," %02X",p[i]);
            std::fprintf(stderr,"\n");
        }
        return done;
    }
    void ctrl(uint8_t op,uint8_t sub,uint8_t a=0,uint8_t b=0) {
        uint8_t cmd[16]={op,sub,a,b};
        transfer(1,cmd,16,250);
    }
    void close() noexcept {
        if(claimed) {
            try { ctrl(3,2,0); } catch(...) { std::fprintf(stderr,"USB bus-off command failed\n"); }
            libusb_release_interface(dev,0);
        }
        if(dev) libusb_close(dev);
        if(ctx) libusb_exit(ctx);
    }
public:
    UsbLink(const UsbLink&)=delete;
    UsbLink& operator=(const UsbLink&)=delete;
    explicit UsbLink(bool debug=false):trace(debug) {
        check(libusb_init(&ctx));
        try {
            dev=libusb_open_device_with_vid_pid(ctx,0x0c72,0x000c);
            if(!dev) throw std::runtime_error("0c72:000c unavailable (check USB and write permission)");
            check(libusb_claim_interface(dev,0)); // never detach a kernel driver
            claimed=true;
            ctrl(3,2,0);            // bus off before changing timing
            ctrl(1,2,0x1c,0x00);    // BTR1, BTR0 = 500 kbit/s
            ctrl(3,3,0);            // normal mode
            ctrl(3,2,1);            // bus on
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        } catch(...) { close(); throw; }
    }
    ~UsbLink() override { close(); }
    void send(const Frame& f) override {
        if(bus_off) {
            // Only the next new request can re-arm the claimed USB adapter.
            // Never replay the interrupted frame, especially a flash command.
            ctrl(3,2,0);
            ctrl(3,2,1);
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
            bus_off=false;
        }
        auto p=classic_usb::encode(f,count++);
        transfer(2,p.data(),int(p.size()),150);
    }
    std::vector<Frame> receive(unsigned timeout_ms) override {
        classic_usb::Packet p{};
        int n=transfer(0x82,p.data(),int(p.size()),timeout_ms);
        if(!n) return {};
        auto report=classic_usb::decode(p.data(),size_t(n));
        if(report.errors) std::fprintf(stderr,"USB CAN status=0x%02X\n",report.errors);
        if(report.errors & 0x10) {
            bus_off=true;
            throw CanUnavailable("XCAN-USB 报告 Bus-Off");
        }
        return report.frames;
    }
};
