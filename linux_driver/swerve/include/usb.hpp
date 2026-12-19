#pragma once
#include "swerve.hpp"
struct libusb_context;
struct libusb_device_handle;

namespace beast {
using Tx = std::array<unsigned char,376>;
using Rx = std::array<unsigned char,512>;
struct Report {
    Four<Feedback> wheel{};
    Four<uint32_t> holding{};
    Four<uint32_t> zero{};
    Four<uint32_t> steer_mode{};
    Four<int32_t> torque_pct{};
    std::array<uint32_t,2> seq{};
    unsigned valid{};
};
uint32_t checksum(const unsigned char* bytes,size_t length);
Tx pack(uint32_t seq,bool enable,const Four<Target>& targets,bool diagnostic=false,unsigned tracking=0);
Tx roll_packet(uint32_t seq,bool enable,const Four<Target>& targets);
Tx zero_packet(uint32_t seq,int wheel,int32_t angle,bool apply);
Report unpack(const Rx& data);
class Usb {
    libusb_context* context{};
    libusb_device_handle* handle{};
public:
    Usb();
    ~Usb();
    Usb(const Usb&)=delete;
    Usb& operator=(const Usb&)=delete;
    Report exchange(Tx cmd);
};
}
