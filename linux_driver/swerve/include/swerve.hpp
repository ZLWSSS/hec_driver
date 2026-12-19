#pragma once
#include <array>
#include <cstdint>
#include <string>
#include <linux/joystick.h>

namespace beast {
constexpr double pi = 3.141592653589793, rad = pi/180, inc = 65536/(2*pi);
constexpr double rpm_raw = 512.*4096/1875;
template<class T> using Four = std::array<T,4>; // FL FR RL RR
struct Motion { double vx{}, vy{}, wz{}; };
struct Target { int32_t angle{}, speed{}; };
struct Feedback { int32_t angle{}, speed{}; uint32_t samples{}, ready{}; };
struct Wheel { double x, y, mount; int center, steer, drive; };
struct Config {
    double length, width, diameter, ratio, rpm, fraction, rate, tau, confirm;
    int limit;
    std::array<double,2> yaw;
    std::array<int,3> axes, buttons;
    Four<Wheel> wheel;
};
Config load(const std::string& file, bool preview, bool drive);
class Solver {
    const Config& cfg;
    struct State { double pos{}, goal{}, output{}; bool holding{}; };
    Four<State> state{};
    bool initialized = false;
    bool repositioning = false;
    double stoppedSince = -1;
    double last{};
public:
    explicit Solver(const Config& c):cfg(c){}
    unsigned tracking() const {
        unsigned mask=0;
        if (initialized) for (int i=0;i<4;i++) if (!state[i].holding) mask|=1u<<i;
        return mask;
    }
    void reset() { initialized=false; repositioning=false; stoppedSince=-1; }
    Four<Target> step(Motion cmd, const Four<int32_t>& angles, double now, bool stopped);
};
class Pad {
    const Config& cfg;
    std::array<double,3> sticks{};
    std::array<bool,3> seen{};
    bool fast{}, stop{}, stopSeen{}, armed{};
    Motion velocity{};
public:
    explicit Pad(const Config& c):cfg(c){}
    void update(js_event e);
    Motion command(bool roll=false);
    bool active() const { return armed; }
    bool started{};
};
}
