#include "swerve.hpp"
#include "usb.hpp"
#include <chassis_cmd_t.hpp>
#include <chassis_state_t.hpp>
#include <wheel_preview_t.hpp>
#include <lcm/lcm-cpp.hpp>
#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <csignal>
#include <fcntl.h>
#include <iostream>
#include <optional>
#include <stdexcept>
#include <thread>
#include <unistd.h>

using namespace beast;
using Clock=std::chrono::steady_clock;
using namespace std::chrono_literals;
static volatile std::sig_atomic_t running=1;
static double seconds() {
    return std::chrono::duration<double>(Clock::now().time_since_epoch()).count();
}

class Joystick {
    const char* device;
    int fd=-1;
    std::optional<Pad> pad;
    double retry=0;
public:
    explicit Joystick(const char* path):device(path){}
    ~Joystick() { if (fd>=0) close(fd); }
    bool poll(const Config& cfg,double now,Motion& cmd,bool roll=false) {
        if (now<retry) return false;
        if (fd<0) {
            fd=open(device,O_RDONLY|O_NONBLOCK|O_CLOEXEC);
            if (fd<0) {
                if (errno!=ENOENT && errno!=ENODEV) throw std::runtime_error("Cannot open joystick");
                retry=now+.5;
                return false;
            }
            pad.emplace(cfg);
        }
        js_event events[128];
        ssize_t n=read(fd,events,sizeof events);
        if (n==0 || (n<0 && errno!=EAGAIN && errno!=EINTR)) {
            close(fd); fd=-1; pad.reset(); cmd={}; retry=now+.5;
            return true;
        }
        for (ssize_t i=0;i<n/ssize_t(sizeof(js_event));i++) pad->update(events[i]);
        cmd=pad->command(roll);
        return true;
    }
    bool active() const { return pad && pad->active(); }
    bool started() const { return pad && pad->started; }
};

static void preview(lcm::LCM& bus,const Config& cfg,uint32_t seq,bool armed,
                    Motion cmd,const Four<Target>& targets) {
    wheel_preview_t m{};
    m.seq=seq; m.armed=armed;
    m.length=cfg.length; m.width=cfg.width;
    m.vx=cmd.vx; m.vy=cmd.vy; m.wz=cmd.wz;
    for (int i=0;i<4;i++) {
        const auto& w=cfg.wheel[i];
        m.angle[i]=w.mount+(targets[i].angle-w.center)*w.steer/inc;
        m.rpm[i]=targets[i].speed*w.drive/(rpm_raw*cfg.ratio);
    }
    bus.publish("SWERVE_PREVIEW",&m);
}

constexpr auto previewUrl="udpm://239.255.76.68:17668?ttl=1";
static void joystick(const Config& cfg,const std::string& mode,const char* device) {
    bool sender=mode=="gamepad";
    lcm::LCM bus(sender?"":previewUrl);
    if (!bus.good()) throw std::runtime_error("LCM init");
    Solver solver(cfg);
    Joystick pad(device);
    std::optional<Usb> usb;
    if (mode=="bench") usb.emplace();
    Four<int32_t> angles;
    bool stopped=true,started=false;
    for (int i=0;i<4;i++) angles[i]=cfg.wheel[i].center;
    uint32_t seq=0;
    Motion cmd{};
    auto next=Clock::now();
    while (running) {
        double now=seconds();
        pad.poll(cfg,now,cmd);
        if (sender) {
            if (started || pad.started()) {
                chassis_cmd_t m{};
                m.vx=cmd.vx; m.vy=cmd.vy; m.wz=cmd.wz;
                bus.publish("CHASSIS_CMD",&m);
            }
            started=pad.started();
        } else {
            auto targets=solver.step(cmd,angles,now,stopped);
            stopped=true;
            for (int i=0;i<4;i++) {
                angles[i]=targets[i].angle;
                stopped &= targets[i].speed==0;
            }
            ++seq;
            if (usb) {
                auto r=usb->exchange(pack(seq,false,targets));
                if (pad.active() || seq%50==1 || started) {
                    std::cout<<"bench "<<seq<<" "<<cmd.vx<<" "<<cmd.vy<<" "<<cmd.wz;
                    for (auto t:targets) std::cout<<" "<<t.angle<<" "<<t.speed;
                    std::cout<<" echo "<<r.seq[0]<<" "<<r.seq[1]<<std::endl;
                }
                started=pad.active();
            }
            preview(bus,cfg,seq,pad.active(),cmd,targets);
        }
        next=std::max(next+20ms,Clock::now());
        std::this_thread::sleep_until(next);
    }
    if (sender && started) {
        chassis_cmd_t zero{};
        bus.publish("CHASSIS_CMD",&zero);
    }
    if (usb) usb->exchange(pack(++seq,false,{}));
}

struct Input {
    Motion cmd{};
    double received=-1;
    void read(const lcm::ReceiveBuffer*,const std::string&,const chassis_cmd_t* m) {
        cmd={m->vx,m->vy,m->wz};
        received=seconds();
    }
};

static void chassis(const Config& cfg,bool drive,const char* device,bool roll) {
    Joystick pad(device);
    std::optional<lcm::LCM> view;
    if (device) {
        view.emplace(previewUrl);
        if (!view->good()) throw std::runtime_error("Preview LCM init");
    }
    double nextPad=0;
    lcm::LCM bus;
    if (!bus.good()) throw std::runtime_error("LCM init");
    Input input;
    if (drive && !device) bus.subscribe("CHASSIS_CMD",&Input::read,&input)->setQueueCapacity(1);
    Solver solver(cfg);
    Usb usb;
    Four<uint32_t> samples{};
    Four<double> fresh{-1,-1,-1,-1};
    Four<Target> targets{};
    Four<int32_t> angles{};
    uint32_t seq=0;
    double display=0,publish=0;
    bool enable=false;
    while (running) {
        if (drive && !device) bus.handleTimeout(0);
        double now=seconds();
        bool show=device && now>=nextPad;
        if (show) {
            nextPad=now+.02;
            if (pad.poll(cfg,now,input.cmd,roll) && pad.started()) input.received=now;
            else input.received=-1;
            if (!pad.active()) {
                for (auto& target:targets) target.speed=0;
                if (roll) enable=false;
            }
        }
        if (now-input.received>=.2 || now-*std::min_element(fresh.begin(),fresh.end())>=.1)
            enable=false;
        if (!enable) {
            solver.reset();
            for (int i=0;i<4;i++) targets[i]={angles[i],0};
        }
        unsigned tracking=device && !pad.active() ? 0 : solver.tracking();
        ++seq;
        Report r=usb.exchange(roll ? roll_packet(seq,enable,targets) :
                              pack(seq,enable,targets,false,tracking));
        if (show) preview(*view,cfg,seq,enable && pad.active(),input.cmd,targets);
        if (r.valid!=3 || seq-r.seq[0]>32 || seq-r.seq[1]>32) continue;
        now=seconds();
        chassis_state_t m{};
        bool ready=true, valid=true, stopped=true;
        for (int i=0;i<4;i++) {
            auto f=r.wheel[i];
            if (f.samples!=samples[i]) { samples[i]=f.samples; fresh[i]=now; }
            angles[i]=m.angle_inc[i]=f.angle;
            m.speed_raw[i]=f.speed; m.samples[i]=f.samples; m.ready[i]=f.ready;
            ready &= f.ready==1;
            stopped &= f.speed>=-112 && f.speed<=112; // 0.1 rpm at 4096 inc/rev
            if (roll) {
                // In bench mode the spare telemetry word is 0x6041 from node 2.
                ready &= r.steer_mode[i]==0 && (r.torque_pct[i]&0x4f)==0x40;
            } else valid &= f.angle>=cfg.wheel[i].center-cfg.limit && f.angle<=cfg.wheel[i].center+cfg.limit;
        }
        if (now>=publish) { bus.publish("CHASSIS_STATE",&m); publish=now+.01; }
        if (now>=display) {
            for (int i=0;i<4;i++) std::cout<<" ["<<angles[i]<<","<<m.speed_raw[i]<<","
                <<m.samples[i]<<","<<m.ready[i]<<","<<r.holding[i]<<","
                <<r.steer_mode[i]<<","<<r.torque_pct[i]<<"]";
            std::cout<<std::endl;
            display=now+.5;
        }
        enable=drive && valid && now-input.received<.2 &&
            now-*std::min_element(fresh.begin(),fresh.end())<.1;
        if (roll) enable = enable && pad.active();
        if (roll && enable && ready) {
            const double rpm=input.cmd.vx*60*cfg.ratio/(pi*cfg.diameter);
            for (int i=0;i<4;i++)
                targets[i]={angles[i],int32_t(std::lround(std::clamp(rpm,-60.,60.)*rpm_raw))*cfg.wheel[i].drive};
        } else if (enable && ready) targets=solver.step(input.cmd,angles,now,stopped);
        else {
            solver.reset();
            for (int i=0;i<4;i++) targets[i]={angles[i],0};
        }
    }
    if (drive) usb.exchange(pack(++seq,false,{}));
}

static int link_test(int count) {
    if (count<10 || count>1000000) throw std::runtime_error("Expected 10..1000000 packets");
    Usb usb;
    int matches[2]{},distinct[2]{},missing=0,wrong=0;
    uint32_t base=uint32_t(Clock::now().time_since_epoch().count())&0x3fffffff;
    uint32_t last[2]{};
    double start=seconds();
    for (int n=1;n<=count && running;n++) {
        auto r=usb.exchange(pack(base+n,false,{},true));
        if (r.valid!=3) missing++;
        for (int j=0;j<2;j++) if (r.valid & (1u<<j)) {
            uint32_t echo=r.seq[j]&0x7fffffffu;
            if (echo<=base || echo>base+n) continue;
            if ((r.seq[j]>>31)!=unsigned(j)) { ++wrong; continue; }
            matches[j]++;
            if (echo>last[j]) { distinct[j]++; last[j]=echo; }
        }
    }
    std::cout<<"writes="<<count<<" seconds="<<seconds()-start<<" incomplete="<<missing
             <<" wrong_slot="<<wrong<<" SPI3="<<matches[0]<<" SPI1="<<matches[1]
             <<" distinct="<<distinct[0]<<","<<distinct[1]<<std::endl;
    return wrong || missing || std::min(distinct[0],distinct[1])<count*.9;
}

// Exclusive maintenance mode. No traction command or normal drive enable.
static int zero_wheels(int argc,char** argv) {
    const char* names[]={"FL","FR","RL","RR"};
    std::string which=argc>2?argv[2]:"all";
    bool check=which=="--check" || (argc==4 && std::string(argv[3])=="--check");
    if (which=="--check") which="all";
    int first=0,end=4;
    if (which!="all") {
        while (first<4 && which!=names[first]) ++first;
        end=first+1;
    }
    if (first==4 || argc>4 || (argc==4 && std::string(argv[3])!="--check"))
        throw std::runtime_error("zero [all|FL|FR|RL|RR] [--check]");
    Usb usb;
    uint32_t seq=uint32_t(Clock::now().time_since_epoch().count());
    auto read_still=[&](int i) {
        uint32_t samples=0;
        int32_t pos=0;
        int count=0;
        auto deadline=Clock::now()+2s;
        while (running && Clock::now()<deadline) {
            auto r=usb.exchange(pack(++seq,false,{}));
            if (r.valid!=3 || seq-r.seq[i/2]>32 || r.zero[i]) continue;
            auto f=r.wheel[i];
            if (samples==f.samples) continue;
            samples=f.samples;
            if (!count) pos=f.angle;
            if (f.ready || f.speed < -112 || f.speed > 112 ||
                f.angle < -32768 || f.angle > 32767 || std::abs(double(f.angle)-pos)>25)
                throw std::runtime_error(std::string(names[i])+" 请保持静止并先退出驱动模式");
            if (++count>=100) return f.angle;
        }
        throw std::runtime_error(std::string(names[i])+" 无连续反馈");
    };
    auto request=[&](int i,int32_t pos,bool apply) {
        auto deadline=Clock::now()+(apply?7s:2s);
        while (running && Clock::now()<deadline) {
            auto r=usb.exchange(zero_packet(++seq,i,pos,apply));
            if (!(r.valid&(1u<<(i/2))) || seq-r.seq[i/2]>32) continue;
            auto z=r.zero[i];
            if (z==(apply?2u:1u)) return;
            if (z>2) {
                const char* errors[]={"","","","位置变化","检查驱动状态或工作模式",
                    "原点未完成","未确认失能，请断开驱动电源","恢复参数失败",
                    "保存未确认，先复查掉电结果","零点回读异常"};
                throw std::runtime_error(std::string(names[i])+" "+(z<10?errors[z]:"未知状态"));
            }
        }
        throw std::runtime_error(std::string(names[i])+" 操作中断或超时，请先检查读数及 G4 固件");
    };
    try {
        Four<int32_t> before{};
        for (int i=first;i<end;i++) {
            before[i]=read_still(i);
            request(i,before[i],false);
            std::cout<<names[i]<<"  "<<before[i]<<" inc  OK"<<std::endl;
        }
        usb.exchange(pack(++seq,false,{}));
        if (!check) {
            std::cout<<"将短暂锁轴并保存所选转向轮的当前位置为零点。确认架空、朝前、清场后输入 ZERO，其他输入取消。"<<std::endl;
            std::string answer;
            if (!std::getline(std::cin,answer) || answer!="ZERO" || !running) return 1;
            for (int i=first;i<end;i++) {
                if (std::abs(read_still(i)-before[i])>25)
                    throw std::runtime_error(std::string(names[i])+" 确认期间位置变化");
                request(i,before[i],false);
                request(i,before[i],true);
                auto pos=read_still(i);
                if (std::abs(pos)>10) throw std::runtime_error(std::string(names[i])+" 保存后位置异常");
                std::cout<<names[i]<<" 已保存，回读 "<<pos<<" inc"<<std::endl;
            }
        }
    } catch (...) {
        usb.exchange(pack(++seq,false,{}));
        throw;
    }
    return 0;
}

int main(int argc,char** argv) try {
    std::signal(SIGINT,[](int){ running=0; });
    std::signal(SIGTERM,[](int){ running=0; });
    std::string mode=argc>1?argv[1]:"help";
    if (mode=="zero") return zero_wheels(argc,argv);
    if (mode=="link") return link_test(argc>2?std::stoi(argv[2]):1000);
    bool simulated=mode=="preview" || mode=="bench";
    bool roll=mode=="roll";
    bool drive=mode=="drive" || mode=="live" || roll;
    if (!simulated && !drive && mode!="gamepad" && mode!="read") {
        std::cerr<<"swerve {preview|bench|live|roll|gamepad|read|drive} [config/config.json] [/dev/input/js0]\n"
                 <<"swerve link [count]\nswerve zero [all|FL|FR|RL|RR] [--check]\n";
        return 2;
    }
    auto cfg=load(argc>2?argv[2]:"config/config.json",simulated,drive);
    const char* device=argc>3?argv[3]:"/dev/input/js0";
    if (simulated || mode=="gamepad") joystick(cfg,mode,device);
    else chassis(cfg,drive,(mode=="live" || roll)?device:nullptr,roll);
    return 0;
} catch (const std::exception& e) {
    std::cerr<<e.what()<<std::endl;
    return 1;
}
