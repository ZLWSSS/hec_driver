#include "swerve.hpp"
#include <algorithm>
#include <cmath>

namespace beast {
static double shape(double x) {
    double r=std::clamp((std::abs(x)-.08)/.92,0.,1.);
    return std::copysign((r+r*r*r)*.5,x);
}

void Pad::update(js_event e) {
    if (e.type & JS_EVENT_AXIS) {
        for (int i=0;i<3;i++) if (e.number==cfg.axes[i]) {
            sticks[i]=std::clamp(-double(e.value)/32767.,-1.,1.);
            seen[i]=true;
        }
    }
    if (!(e.type & JS_EVENT_BUTTON)) return;
    if (e.number==cfg.buttons[1]) fast=e.value;
    if (e.number==cfg.buttons[2]) { stop=e.value; stopSeen=true; }
    if (stop || (e.number==cfg.buttons[0] && !e.value)) {
        armed=false; velocity={};
    } else if (e.number==cfg.buttons[0] && e.value && !(e.type & JS_EVENT_INIT)) {
        armed=stopSeen && seen[0] && seen[1] && seen[2] &&
              std::hypot(sticks[0],sticks[1])<=.08 && std::abs(sticks[2])<=.08;
        started |= armed;
    }
}

Motion Pad::command(bool roll) {
    if (!armed) return {};
    const double top=pi*cfg.diameter*cfg.rpm/(60*cfg.ratio);
    // A radial dead zone and a common interpolation factor preserve diagonals.
    double r=std::hypot(sticks[0],sticks[1]);
    double scale=r>0 ? top*(fast?1.:cfg.fraction)*shape(r)/r : 0;
    double radius=.5*std::hypot(cfg.length,cfg.width);
    double omega=std::min(cfg.yaw[fast],top/radius);
    Motion goal{sticks[0]*scale,sticks[1]*scale,shape(sticks[2])*omega};
    if (roll) {
        // Only the longitudinal axis matters. RB cannot raise bench speed.
        double vmax = pi*cfg.diameter*std::min(60.,cfg.rpm)/(60*cfg.ratio);
        goal = {vmax*shape(sticks[0]),0,0};
    }
    // Brake through zero for nearly opposite twists, not through a sideways arc.
    auto dot=[radius](Motion a,Motion b) {
        return a.vx*b.vx+a.vy*b.vy+radius*radius*a.wz*b.wz;
    };
    if (dot(velocity,goal)<-.94*std::sqrt(dot(velocity,velocity)*dot(goal,goal))) goal={};
    const double dv=std::min(top*4.,roll ? 0.8 : 2.5)*.02;
    double dx=goal.vx-velocity.vx, dy=goal.vy-velocity.vy, dw=goal.wz-velocity.wz;
    double steps=std::max({1.,std::hypot(dx,dy)/dv,std::abs(dw)/.08});
    if (steps==1.) velocity=goal;
    else {
        velocity.vx+=dx/steps;
        velocity.vy+=dy/steps;
        velocity.wz+=dw/steps;
    }
    return velocity;
}
}
