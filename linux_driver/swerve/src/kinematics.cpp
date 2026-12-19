#include "swerve.hpp"
#include <algorithm>
#include <cmath>
#include <json-c/json.h>
#include <memory>
#include <stdexcept>

namespace beast {
Config load(const std::string& file, bool preview, bool drive) {
    std::unique_ptr<json_object,decltype(&json_object_put)> root(json_object_from_file(file.c_str()),json_object_put);
    if (!root) throw std::runtime_error("Cannot read "+file);
    auto number = [&](const char* key, int index=-1) {
        auto obj = json_object_object_get(root.get(),key);
        if (index>=0) {
            if (!json_object_is_type(obj,json_type_array) || json_object_array_length(obj)<=size_t(index))
                throw std::runtime_error(key);
            obj = json_object_array_get_idx(obj,index);
            if (!obj && !drive && std::string(key)=="center_inc") return 0.;
        }
        if (!obj || !(json_object_is_type(obj,json_type_int)||json_object_is_type(obj,json_type_double))
            || !std::isfinite(json_object_get_double(obj))) throw std::runtime_error(std::string("Check ")+key);
        return json_object_get_double(obj);
    };
    auto integer = [&](const char* key, int i, int lo, int hi) {
        double v=number(key,i);
        if (v<lo || v>hi || std::trunc(v)!=v) throw std::runtime_error(key);
        return int(v);
    };
    Config c{};
    c.length=number("wheelbase_m"); c.width=number("track_m");
    c.diameter=number("diameter_m"); c.ratio=number("drive_ratio");
    c.rpm=number(preview?"preview_max_rpm":"max_rpm");
    c.fraction=number("normal_fraction");
    c.rate=number("steer_max_deg_s")*rad*inc;
    c.tau=number("filter_tau_s"); c.confirm=number("flip_confirm_s");
    double mech=number("mechanical_limit_deg"), margin=number("end_clearance_deg");
    if (mech>170 || margin<0 || mech-margin<90 || c.length<=0 || c.width<=0 ||
        c.diameter<=0 || c.ratio<=0 || c.rate<=0 || c.tau<=0 || c.confirm<0 ||
        c.rpm<=0 || c.rpm>INT32_MAX/rpm_raw || c.fraction<=0 || c.fraction>1)
        throw std::runtime_error("Invalid geometry or limits");
    c.limit=int(std::floor((mech-margin)*rad*inc));
    for (int i=0;i<2;i++) {
        c.yaw[i]=number("yaw_rad_s",i);
        if (c.yaw[i]<=0) throw std::runtime_error("yaw_rad_s");
    }
    for (int i=0;i<3;i++) {
        c.axes[i]=integer("axes",i,0,255);
        c.buttons[i]=integer("buttons",i,0,255);
    }
    for (int i=0;i<4;i++) {
        auto& w=c.wheel[i];
        w.x=(i<2?.5:-.5)*c.length; w.y=(i%2?-.5:.5)*c.width;
        w.mount=number("mount_deg",i)*rad;
        w.center=integer("center_inc",i,-32768+c.limit,32767-c.limit);
        w.steer=integer("steer_sign",i,-1,1);
        w.drive=integer("drive_sign",i,-1,1);
        if (!w.steer || !w.drive || std::abs(w.mount)>pi) throw std::runtime_error("Wheel calibration");
    }
    return c;
}

Four<Target> Solver::step(Motion cmd,const Four<int32_t>& angles,double now,bool stopped) {
    Four<Target> out{};
    bool valid=std::isfinite(cmd.vx)&&std::isfinite(cmd.vy)&&std::isfinite(cmd.wz);
    for (int i=0;i<4;i++) {
        const auto& w=cfg.wheel[i];
        out[i].angle=angles[i];
        valid &= angles[i]>=w.center-cfg.limit && angles[i]<=w.center+cfg.limit;
        if (!initialized) state[i]={double(angles[i]),double(angles[i]),double(angles[i])};
    }
    if (!valid) { reset(); return out; }
    if (cmd.vx==0 && cmd.vy==0 && cmd.wz==0) {
        repositioning=false;
        stoppedSince=-1;
    }
    double dt=initialized?std::clamp(now-last,0.,.05):0.;
    initialized=true; last=now;
    const double alpha=-std::expm1(-dt/cfg.tau), maxStep=cfg.rate*dt;
    // Smooth the actual position packet after the slew limiter, including rate reversals.
    const double outputAlpha=-std::expm1(-dt/.05);
    Four<double> rpm{}, goals{};
    bool needsSwap=false;
    double peak=cfg.rpm;
    for (int i=0;i<4;i++) {
        const auto& w=cfg.wheel[i];
        auto& s=state[i];
        double u=cmd.vx-cmd.wz*w.y, v=cmd.vy+cmd.wz*w.x;
        double speed=std::hypot(u,v);
        if (speed<1e-6) {
            // Latch feedback once. Reusing every encoder sample lets the wheel drift.
            if (!s.holding) s={double(angles[i]),double(angles[i]),double(angles[i]),true};
            goals[i]=out[i].angle=std::lround(s.pos);
            continue;
        }
        s.holding=false;
        // Equivalent headings are pi apart with opposite rolling signs.
        // Compare actual mechanical travel, never wrap through an end stop.
        double base=std::remainder(std::atan2(v,u)-w.mount,2*pi);
        double cost=1e10, goal=s.goal, shortest=1e10;
        int sign=1;
        for (int k=-2;k<=2;k++) {
            double p=w.center+w.steer*std::round((base+k*pi)*inc);
            if (std::abs(p-w.center)>cfg.limit) continue;
            double travel=std::abs(p-angles[i]);
            shortest=std::min(shortest,travel);
            // Keep the previous branch near a tie, then favor more end clearance.
            double score=travel+(std::abs(p-s.goal)>16384?5*rad*inc:0)
                         +.01*std::abs(p-w.center);
            if (score<cost) { cost=score; goal=p; sign=k%2?-1:1; }
        }
        // Ignore small stick noise around a steady heading before filtering.
        if (std::abs(goal-s.goal)<.25*rad*inc) goal=s.goal;
        goals[i]=goal;
        // A move over 90 degrees is only necessary if the opposite
        // rolling solution falls outside the mechanical travel.
        needsSwap |= shortest>16384; // quarter turn
        double align=std::max(0.,std::cos((goal-angles[i])/inc));
        rpm[i]=sign*w.drive*speed*60*cfg.ratio/(pi*cfg.diameter)*align;
        peak=std::max(peak,std::abs(rpm[i]));
    }
    // A single blocked wheel stops the whole chassis. First request zero
    // without changing steering. Count dwell only after speed feedback settles.
    if (needsSwap && !repositioning) {
        if (!stopped) stoppedSince=-1;
        else if (stoppedSince<0) stoppedSince=now;
        if (stoppedSince<0 || now-stoppedSince<cfg.confirm) {
            for (int i=0;i<4;i++) state[i].output=state[i].pos=out[i].angle;
            return out;
        }
        repositioning=true;
        for (int i=0;i<4;i++) state[i].goal=goals[i];
    }
    stoppedSince=-1;
    bool aligned=true;
    for (int i=0;i<4;i++) {
        auto& s=state[i];
        if (!repositioning) s.goal=goals[i];
        if (!repositioning || stopped) {
            s.pos+=std::clamp(alpha*(s.goal-s.pos),-maxStep,maxStep);
            s.output+=std::clamp(outputAlpha*(s.pos-s.output),-maxStep,maxStep);
        }
        out[i].angle=std::lround(s.output);
        aligned &= std::abs(s.goal-angles[i])<=2*rad*inc;
    }
    if (repositioning) {
        // Keep the chosen side until settled. Next cycle uses the latest input.
        if (aligned && stopped) repositioning=false;
        return out;
    }
    for (int i=0;i<4;i++) out[i].speed=std::lround(rpm[i]*(cfg.rpm/peak)*rpm_raw);
    return out;
}
}
