#pragma once
#include <algorithm>
#include <cmath>

namespace oring::extraction {
// Keep the vertical retreat's height profile. Follow the unloaded flank
// for the first 120 um, then ease out of the turn over the next 240 um.
struct Roll {
  double trim=0,rate=0,stamp=0;
  static constexpr double limit=.00004;

  double inward(double t,double rise,double radial,double height) const {
    const double u=std::clamp((rise-.00012)/.00024,0.,1.);
    const double h=std::min(rise,.00036)-.00024*u*u*u*(1-.5*u);
    const double arc=radial-std::sqrt(radial*radial-h*(2*height+h));
    return arc+std::clamp(trim+rate*(t-stamp),-limit,limit);
  }

  void update(double time,double radial,double dt) {
    // Positive radial reaction on the ring points inward. Limit speed,
    // travel and the time spent seeking load after separation.
    const double demand=time<.215 ? std::clamp(.45*(.006-radial),-.002,.002) : 0.;
    rate+=(demand-rate)*dt/.002;
    trim=std::clamp(trim+dt*rate,-limit,limit);
    stamp=time+dt;
  }
};
}  // namespace oring::extraction
