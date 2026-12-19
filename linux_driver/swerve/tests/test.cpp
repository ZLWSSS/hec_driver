#include "swerve.hpp"
#include "usb.hpp"
#include <cmath>
#include <cstring>
#include <iostream>
#include <stdexcept>

using namespace beast;
#define CHECK(x) do { if (!(x)) throw std::runtime_error(#x); } while (0)
int main() {
    auto cfg=load("config/config.json",true,false);
    CHECK(cfg.limit==30583 && cfg.wheel[0].x==.305 && cfg.wheel[0].y==.165);
    Four<int32_t> angles{};
    Solver s(cfg);
    double now=0;
    auto run=[&](double deg,double speed,int count) {
        Four<Target> t{};
        while (count--) {
            now+=.02;
            t=s.step({speed*std::cos(deg*rad),speed*std::sin(deg*rad),0},angles,now,true);
            for (int i=0;i<4;i++) {
                CHECK(std::abs(t[i].angle)<=cfg.limit);
                CHECK(std::abs(t[i].angle-angles[i])<=std::ceil(cfg.rate*.02));
                angles[i]=t[i].angle;
            }
        }
        return t[0];
    };
    auto forward=s.step({1,0,0},angles,now,true);
    CHECK(forward[0].speed<0 && forward[2].speed==forward[0].speed);
    CHECK(forward[1].speed==-forward[0].speed && forward[3].speed==forward[1].speed);
    for (int j=0;j<4;j++) cfg.wheel[j].drive=1; // remaining tests in chassis coordinates
    CHECK(run(0,1,1).speed>0);
    CHECK(run(180,1,1).speed<0 && angles[0]==0);
    run(89,1,100);
    auto lateral=run(91,1,80);
    CHECK(std::abs(lateral.angle/inc/rad-91)<.02);
    auto rev=run(-89,1,2);
    CHECK(rev.speed<0 && rev.angle==lateral.angle);
    run(165,1,100);
    auto edge=run(171,1,3);
    CHECK(edge.speed==0 && edge.angle>160*rad*inc);
    CHECK(run(165,1,2).angle>160*rad*inc);
    CHECK(run(171,1,140).speed<0 && std::abs(angles[0]/inc/rad+9)<.02);
    for (int i=-360;i<=360;++i) run(i,1,1);
    CHECK(run(0,0,1).speed==0);
    s.reset(); angles={};
    for (int i=0;i<80;i++) {
        auto t=s.step({0,0,1},angles,now+=.02,true);
        for (int j=0;j<4;j++) angles[j]=t[j].angle;
    }
    CHECK(std::abs(angles[1]/inc/rad-61.59)<.02 && angles[0]==-angles[1]);
    CHECK(angles[1]==angles[2] && angles[0]==angles[3]);
    // Only FL is near the stop. All four drives must stay at zero until
    // measured standstill, the confirmation time, and steering completion.
    s.reset(); angles={30000,0,0,0};
    Motion blocked{-1,.1,0};
    for (int i=0;i<25;i++) {
        auto t=s.step(blocked,angles,now+=.02,i>=21);
        for (int j=0;j<4;j++) CHECK(t[j].speed==0 && t[j].angle==angles[j]);
    }
    bool resumed=false;
    for (int i=0;i<100;i++) {
        auto t=s.step(blocked,angles,now+=.02,true);
        for (int j=0;j<4;j++) {
            if (t[j].speed) {
                CHECK(std::abs(angles[0]/inc/rad+5.71)<2.1);
                CHECK(t[j].speed<0);
                resumed=true;
            }
            angles[j]=t[j].angle;
        }
    }
    CHECK(resumed);
    s.reset(); angles={30000,0,0,0};
    for (int i=0;i<12;i++) {
        auto t=s.step(blocked,angles,now+=.02,true);
        for (int j=0;j<4;j++) angles[j]=t[j].angle;
    }
    auto halted=s.step({},angles,now+=.02,true);
    for (int j=0;j<4;j++) CHECK(!halted[j].speed && halted[j].angle==angles[j]);
    for (int j=0;j<4;j++) angles[j]+=120;
    auto held=s.step({},angles,now+=.02,true);
    for (int j=0;j<4;j++) CHECK(!held[j].speed && held[j].angle==halted[j].angle);
    s.reset(); angles={};
    for (int j=0;j<50;j++) CHECK(run(j%2?.15:-.15,1,1).angle==0);
    CHECK(run(10,1,1).angle>0 && angles[0]<.5*rad*inc);
    CHECK(run(10,1,75).angle>9.98*rad*inc);
    s.reset(); angles={};
    Motion pivot{.165,-.305,1};
    s.step(pivot,angles,now+=.02,true);
    angles[0]=200;
    CHECK(s.step(pivot,angles,now+=.02,true)[0].angle==0);
    CHECK(s.tracking()==14);
    auto flags=pack(1,true,{},false,s.tracking());
    CHECK(flags[4]==5 && flags[128]==7 && !checksum(flags.data(),376));
    s.step({},angles,now+=.02,true);
    CHECK(s.tracking()==0);
    Pad pad(cfg);
    for (auto a:cfg.axes) pad.update({0,0,JS_EVENT_AXIS,(uint8_t)a});
    pad.update({0,0,JS_EVENT_BUTTON,1});
    pad.update({0,1,JS_EVENT_BUTTON,4});
    pad.update({0,-32767,JS_EVENT_AXIS,1});
    CHECK(pad.active() && pad.command().vx>0);
    pad.update({0,0,JS_EVENT_BUTTON,4});
    CHECK(!pad.active() && pad.command().vx==0);
    pad.update({0,0,JS_EVENT_AXIS,1});
    pad.update({0,1,JS_EVENT_BUTTON,4});
    bool crossedZero=false;
    for (int direction:{1,-1}) {
        pad.update({0,(int16_t)(-24000*direction),JS_EVENT_AXIS,1});
        pad.update({0,(int16_t)(-12000*direction),JS_EVENT_AXIS,0});
        for (int i=0;i<40;i++) {
            auto cmd=pad.command();
            CHECK(std::abs(cmd.vx-2*cmd.vy)<1e-8);
            if (!cmd.vx && direction<0) crossedZero=true;
            if (cmd.vx<0) CHECK(crossedZero);
        }
    }
    CHECK(crossedZero && pad.command().vx<0);
    Four<Target> cmd{{{123,-456},{0,1},{-321,789},{0,0}}};
    Pad roll(cfg);
    for (auto axis:cfg.axes) roll.update({0,0,JS_EVENT_AXIS,(uint8_t)axis});
    roll.update({0,0,JS_EVENT_BUTTON,1});
    roll.update({0,1,JS_EVENT_BUTTON,4});
    roll.update({0,1,JS_EVENT_BUTTON,5});
    for (int axis:{0,3}) roll.update({0,32767,JS_EVENT_AXIS,(uint8_t)axis});
    auto m=roll.command(true);
    CHECK(!m.vx && !m.vy && !m.wz);
    roll.update({0,-32767,JS_EVENT_AXIS,1});
    for (int k=0;k<100;k++) m=roll.command(true);
    CHECK(std::abs(m.vx*60*cfg.ratio/(pi*cfg.diameter)-60)<1e-6 && !m.vy && !m.wz);
    roll.update({0,0,JS_EVENT_BUTTON,4});
    CHECK(!roll.active() && !roll.command(true).vx);
    for(bool en:{false,true}) {
        auto packet=roll_packet(42,en,cmd);
        CHECK(!checksum(packet.data(),376));
        for(int base:{0,124}) {
            uint32_t tag=0;
            std::memcpy(&tag,&packet[base+4],4);
            CHECK(tag==(en?0x524f4c12u:0x524f4c10u));
            if (!en) for(int k=8;k<24;k++) CHECK(!packet[base+k]);
        }
    }
    auto tx=pack(32,true,cmd);
    CHECK(!checksum(tx.data(),372+4) && tx[4]==1 && tx[120]==0x53 && tx[244]==0x53);
    CHECK(std::memcmp(tx.data()+132,&cmd[2],16)==0);
    auto bench=pack(33,false,cmd);
    CHECK(!checksum(bench.data(),376) && !bench[4] && !bench[128]);
    CHECK(!std::memcmp(bench.data()+8,&cmd[0],16));
    CHECK(!std::memcmp(bench.data()+132,&cmd[2],16));
    for (int i=0;i<4;i++) for (bool apply:{false,true}) {
        auto z=zero_packet(34,i,-125,apply);
        auto base=124*(i/2);
        CHECK(!checksum(z.data(),376) && !z[124-base+4]);
        CHECK(z[base+4]==i%2 && z[base+6]==(apply?'A':'C') && z[base+7]=='Z');
        CHECK(z[base+8+8*(i%2)]==131);
    }
    Rx rx{};
    auto put=[&](int off,uint32_t val){ std::memcpy(rx.data()+off,&val,4); };
    for (int i:{0,168}) {
        put(i,0x31525753); put(i+4,32); put(i+8,-12); put(i+40,1);
        put(i+52,2); put(i+56,4); put(i+64,-8); put(i+72,checksum(rx.data()+i,72));
    }
    put(504,0x31525753); put(508,checksum(rx.data(),508));
    auto r=unpack(rx);
    CHECK(r.steer_mode[2]==4 && r.torque_pct[0]==-8);
    CHECK(r.zero[1]==2 && r.zero[3]==2 && !r.zero[2]);
    CHECK(r.valid==3 && r.wheel[2].angle==-12 && r.holding[0]==1);
    rx[8]^=1;
    CHECK(unpack(rx).valid==0);
    std::cout<<"PASS steering, reversal, stops, spin, gamepad, USB packets\n";
}
