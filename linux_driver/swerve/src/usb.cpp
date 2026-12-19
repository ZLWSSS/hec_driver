#include "usb.hpp"
#include <libusb.h>
#include <cstring>
#include <stdexcept>

namespace beast {
constexpr uint32_t magic=0x31525753;
static_assert(__BYTE_ORDER__==__ORDER_LITTLE_ENDIAN__ && sizeof(Target)==8 && sizeof(Feedback)==16);
static uint32_t word(const unsigned char* p) {
    uint32_t value; std::memcpy(&value,p,4); return value;
}
static void put(unsigned char* p,uint32_t value) { std::memcpy(p,&value,4); }
uint32_t checksum(const unsigned char* p,size_t n) {
    uint32_t value=0;
    for (size_t i=0;i<n;i+=4) value^=word(p+i);
    return value;
}

Tx pack(uint32_t seq,bool enable,const Four<Target>& targets,bool diagnostic,unsigned tracking) {
    Tx buf{};
    for (int i=0;i<2;i++) {
        auto p=buf.data()+124*i;
        put(p,seq ^ (diagnostic && i?0x80000000u:0u));
        unsigned axes=(tracking>>(2*i))&3u;
        put(p+4,enable && !diagnostic ? 1u|(axes<<1) : 0u);
        std::memcpy(p+8,&targets[i*2],16);
        put(p+120,magic);
    }
    put(buf.data()+372,checksum(buf.data(),372));
    return buf;
}

Tx roll_packet(uint32_t seq,bool enable,const Four<Target>& targets) {
    Tx buf=pack(seq,false,enable ? targets : Four<Target>{});
    for (int base : {0,124}) put(buf.data()+base+4,enable ? 0x524F4C12u : 0x524F4C10u);
    put(buf.data()+372,checksum(buf.data(),372));
    return buf;
}

Tx zero_packet(uint32_t seq,int wheel,int32_t angle,bool apply) {
    if (wheel<0 || wheel>=4) throw std::invalid_argument("wheel index");
    Four<Target> targets{};
    targets[wheel].angle=angle;
    auto data=pack(seq,false,targets);
    put(data.data()+124*(wheel/2)+4,(apply?0x5A410100u:0x5A430100u)+(wheel%2));
    put(data.data()+372,checksum(data.data(),372));
    return data;
}

Report unpack(const Rx& data) {
    Report r;
    if (word(data.data()+504)!=magic || checksum(data.data(),512)) return r;
    for (int i=0;i<2;i++) {
        auto p=data.data()+168*i;
        if (word(p)!=magic || checksum(p,76)) continue;
        r.valid|=1u<<i;
        r.seq[i]=word(p+4);
        std::memcpy(&r.wheel[2*i],p+8,32);
        std::memcpy(&r.holding[2*i],p+40,8);
        std::memcpy(&r.zero[2*i],p+48,8);
        std::memcpy(&r.steer_mode[2*i],p+56,8);
        std::memcpy(&r.torque_pct[2*i],p+64,8);
    }
    return r;
}

Usb::Usb() {
    int rc=libusb_init(&context);
    if (rc<0) throw std::runtime_error(libusb_error_name(rc));
    handle=libusb_open_device_with_vid_pid(context,0x1111,0x2222);
    if (!handle) {
        libusb_exit(context);
        throw std::runtime_error("Cannot open 1111:2222. Check USB connection and permissions.");
    }
    libusb_set_auto_detach_kernel_driver(handle,1);
    rc=libusb_claim_interface(handle,0);
    if (rc<0) {
        libusb_close(handle); libusb_exit(context);
        throw std::runtime_error(libusb_error_name(rc));
    }
}
Usb::~Usb() {
    libusb_release_interface(handle,0);
    libusb_close(handle);
    libusb_exit(context);
}
Report Usb::exchange(Tx cmd) {
    int n=0;
    int rc=libusb_interrupt_transfer(handle,0x01,cmd.data(),cmd.size(),&n,50);
    if (rc<0) throw std::runtime_error(libusb_error_name(rc));
    if (n!=int(cmd.size())) throw std::runtime_error("Short USB command");
    Rx data{};
    rc=libusb_interrupt_transfer(handle,0x81,data.data(),data.size(),&n,20);
    if (rc==LIBUSB_ERROR_TIMEOUT) return {};
    if (rc<0) throw std::runtime_error(libusb_error_name(rc));
    return n==int(data.size())?unpack(data):Report{};
}
}
