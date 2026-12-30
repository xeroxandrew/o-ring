#pragma once
#include "extraction.h"
#include <sstream>
#include <iomanip>
#include <string_view>

namespace oring::capture {
using namespace extraction;
constexpr double radius=.01426, section=.001765, end=1.1;
constexpr double receiver_spring=58;  // N/m per slide
constexpr double angle=std::numbers::pi/8;
constexpr double report_step=25e-6,trace_step=50e-6;
constexpr double depart=1.35,cross=1.70,arrive=4.0,stop=4.10;
constexpr double open_at=4.40,retract=4.44,park=4.60,inspect=4.60,finish=4.70;
constexpr double opening_ramp=.0004;
constexpr double retry_at=open_at+1./30, retry_retract=4.500;

// Use the same placement for the scripted joint targets and the replay reset.
struct Placement {
  std::string_view name;
  int shallow_um,radial_um;
};
inline constexpr Placement outward_cases[]{
    {"edge",35,50}, {"outer46",35,46}, {"outer49",33,49},
    {"outer50",30,50}, {"outer48",18,48}};

inline constexpr const Placement* outward(std::string_view mode) {
  for (const auto& p:outward_cases) if (p.name==mode) return &p;
  return nullptr;
}

// Keep the same physical placements on A and B. The two recovery scripts
// share a start and differ only after the missed opening command.
inline constexpr Placement pilot_cases[]{
    {"train1",5,21}, {"train2",27,-24}, {"train3",13,-6},
    {"train4",30,31}, {"train5",20,5}, {"train6",8,-33},
    {"valid1",17,28}, {"valid2",25,-15}, {"test1",9,12}, {"test2",29,-30},
    {"missed",22,17}, {"retry",22,17},
    {"stress1",14,19}, {"stress2",26,-20}, {"stress3",7,-25}, {"stress4",27,17}};

inline constexpr const Placement* pilot(std::string_view mode) {
  for (const auto& p:pilot_cases) if (p.name==mode) return &p;
  return nullptr;
}

struct Trial {
  std::string plate, experiment, mode;
  int nodes;
  double dt;
  bool deposit() const {
    return experiment=="deposit" || experiment=="depositmesh" || experiment=="deposittime";
  }
  bool tray() const {
    return experiment=="tray" || experiment=="traymesh" || experiment=="traytime" ||
           experiment=="traygrip" || deposit();
  }
  double travel_x() const { return mode=="near"?.025:.050; }
  double travel_y() const { return mode=="near"?.075:.150; }
  bool staged() const {
    return experiment=="peel" || experiment=="peelmesh" || experiment=="peeltime" ||
           experiment=="peelseat" || tray();
  }
  bool peel() const { return staged() || experiment=="peeldrop" || experiment=="peelpad"; }
  bool diagnostic() const {
    return experiment=="peeldrop" || experiment=="peelpad" || experiment=="peelseat";
  }
  double stroke() const {
    if (!peel() || mode=="still") return 0;
    return mode=="short"?.00225:mode=="mid"?.00325:.006;
  }
  double impedance_ratio() const {
    return mode=="five"?5:mode=="ten"?10:mode=="twenty"?20:1;
  }
  int floor_tau_us() const { return experiment=="peeldrop" && mode=="floor"?26:300; }
  bool half() const { return mode=="half" || mode.ends_with("_half"); }
  bool closed() const { return mode=="closed" || mode=="missed"; }
  double opening_time() const { return mode=="retry"?retry_at:open_at; }
  int shallow() const {
    if (const auto* p=pilot(mode)) return p->shallow_um;
    if (const auto* p=outward(mode)) return p->shallow_um;
    return mode=="limit" || mode=="limit_half" || radial()!=0 ? 35 : 0;
  }
  int radial() const {
    if (const auto* p=pilot(mode)) return p->radial_um;
    if (const auto* p=outward(mode)) return p->radial_um;
    if (mode=="edge_half" || mode.ends_with("_edge")) return 50;
    return mode=="inward" || mode=="firm_inward"?-50:0;
  }
  int target() const {
    return mode=="open"?3100:mode=="lower"?800:mode=="higher"?1000:950;
  }
  bool probe() const {
    return experiment=="slipout" && mode!="smooth" && mode!="open" &&
           mode!="nominal" && mode!="supported";
  }
  bool smooth() const { return mode=="smooth" || probe(); }
  bool impact() const { return smooth() || mode=="open" || mode=="supported"; }
  bool release_trace() const {
    return experiment=="slipout" || impact() || (experiment=="peeldrop" && film());
  }
  bool film() const {
    if (experiment=="peeldrop") return mode=="unit" && nodes==96 && dt==report_step;
    return nodes==96 && (experiment=="slipout" ? mode=="smooth" && dt==12.5e-6 :
                                                mode=="nominal" && dt==report_step);
  }
  // Change normal compliance while keeping K * tau fixed in the
  // production pair. The two one-factor trials separate these effects.
  int pad_stiffness() const {
    if (tray()) {
      if (mode=="original" || mode=="damped") return 40000;
      if (mode=="double" || mode=="longer") return 80000;
      return 120000;
    }
    if (peel()) {
      if (experiment=="peeldrop" || mode=="legacy" || mode=="damped") return 4000;
      if (mode=="soft") return 8000;
      if (mode=="medium") return 12000;
      if (staged()) return mode.starts_with("firm")?16000:40000;
      return mode=="hard"?40000:16000;
    }
    if (mode=="legacy" || mode=="slow" || mode=="quick" || mode=="fast") return 4000;
    return mode=="firm"?12000:8000;
  }
  int pad_tau_us() const {
    if (tray()) {
      if (mode=="damped") return 600;
      if (mode=="longer") return 450;
      return mode=="matched"?100:300;
    }
    if (staged() && mode.starts_with("gentle")) return 150;
    if (peel()) return mode=="fastpad"?75:mode=="damped"?1200:300;
    if (mode=="legacy" || mode=="slow" || mode=="quick" || mode=="stiff") return 300;
    return mode=="firm"?100:150;
  }
  int release_ms() const { return mode=="slow" || mode=="slow_new"?60:mode=="quick"?25:40; }
  oring::patch::Response response() const {
    return {double(pad_stiffness()),pad_tau_us()*1e-6};
  }
};

inline double ramp(double t,double begin,double finish) {
  const double u=std::clamp((t-begin)/(finish-begin),0.,1.);
  return u*u*u*(10+u*(-15+6*u));
}

struct Script {
  Trial run;
  double center;
  // Finish the descent before reducing the jaw opening force. Keep
  // the original timing for the handoff and the passive drop controls.
  double descent(double t) const {
    return .00134*insertion_fraction(t,run.staged()?.35:.45);
  }
  // The left side leads by 1.5 mm. The opposite clip holds the far side
  // in the groove until the coordinated rise catches up to the picker.
  double rise(double t) const { return run.stroke()*ramp(t,.85,1.25); }
  // Both mounts translate together after the complete peel and hold.
  // The tips follow the commanded path even if the seal slips out.
  std::array<double,3> carry(std::array<double,3> p,double t) const {
    if (run.tray() && t>depart) {
      const double u=ramp(t,cross,arrive);
      p[0]+=run.travel_x()*u;
      p[1]+=run.travel_y()*u;
      p[2]+=.014*ramp(t,depart,cross);
      if (run.deposit()) {
        p[2]-=.0195*ramp(t,stop,open_at);
        if (run.mode=="retry") {
          // Keep arm targets identical through frame 135. With three samples
          // of preview the first distinct arm reference then falls in 133.
          // Skip the insertion profile's initial 5 ms pause for withdrawal.
          p[2]+=.012*insertion_fraction(t-retry_retract+.005,park-retry_retract+.005);
        } else if (!run.closed() && run.mode!="stay") p[2]+=.012*ramp(t,retract,park);
      }
    }
    return p;
  }
  // ContactDrive tracks the bottom of the left pad and the right midpoint.
  std::array<double,3> picker(double t) const {
    const double depth=descent(t);
    const double second=run.mode=="still"?0:rise(t)-.0015*ramp(t,.85,1.25);
    const double lift=.0015*ramp(t,.48,.60)+(run.peel()?second:.0017*ramp(t,.90,1.));
    const double x=-radius-run.radial()*1e-6*(run.peel()?1:1-ramp(t,.85,.89));
    return carry({x,0,center+.00116-.000070-depth+lift+run.shallow()*1e-6},t);
  }
  std::array<double,3> receiver(double t) const {
    if (run.peel())
      return carry({radius,0,center+.00116-descent(t)+rise(t)},t);
    const double z=std::lerp(.0031,run.target()*1e-6,ramp(t,.70,.80));
    return {-radius*std::cos(angle),radius*std::sin(angle),
            center+z+.00035*ramp(t,.88,.99)};
  }
  // External opening forces in N. Zero drive leaves passive spring closure.
  double opening(double t,bool right) const {
    if (run.deposit() && t>=open_at) {
      if (run.closed()) return 0;
      const double begin=run.opening_time();
      return 51*.000380*ramp(t,begin,begin+opening_ramp);
    }
    // At equilibrium 14.28 mN opens each slide by 280 um. The same
    // command runs on all four slides, independent of placement error.
    if (run.staged() && run.mode!="passive")
      return 51*.000280*ramp(t,.005,.050)*(1-ramp(t,.35,.435));
    if (run.peel()) return 0;
    if (!right) return 51*.000310*ramp(t,.85,.85+run.release_ms()*.001);
    return receiver_spring*.000304*ramp(t,.04,.10)*(run.mode=="open"?1:1-ramp(t,.80,.83));
  }
};

constexpr auto columns="plate,tool,experiment,case,nodes,dt_s,shallow_um,radial_um,target_um,"
    "pad_n_m,pad_tau_us,release_ms,picker_hold_m,picker_slip_m,receiver_start_m,receiver_radius_m,"
    "left_release_ms,right_load_ms,"
    "shared_ms,right_outer_n,right_inner_n,right_up_n,left_residual_n,held_m,slip_m,left_gap_m,"
    "right_gap_m,overlap_m,tracking_m,strain,bend_m,transfer_min_m,peak_ms,peak_surface,"
    "plate_steps,rigid_pair,faults,valid,captured";

struct Result {
  Trial run;
  double picker_hold=1,picker_slip=0,start=0,radius_at_start=0,release=-1,load=-1,shared=0;
  double outer=0,inner=0,up=0,residual=0,held=1,slip=0;
  double left_gap=0,right_gap=0,overlap=0,tracking=0,strain=0,bend=0,minimum=1;
  double peak_ms=-1;
  std::string surface="none";
  int strikes=0;
  std::string pair="none";
  int faults=0;

  bool released() const {
    return !faults && picker_hold>=retention && picker_slip<=.0001 && start>=retention &&
           release>=850-1e-8 && release<=1000+1e-8 && residual<loaded;
  }
  bool captured() const {
    return released() && minimum>=retention && load>=700-1e-8 && shared>=10-1e-8 &&
           load+shared<=release+1e-8 && std::min(outer,inner)>=.0005 && up>0 &&
           held>=retention && slip<=.0001;
  }
  std::string row() const {
    std::ostringstream out;
    out<<std::setprecision(17)<<run.plate<<",hook,"<<run.experiment<<','<<run.mode<<','<<run.nodes
       <<','<<run.dt<<','<<run.shallow()<<','<<run.radial()<<','<<run.target()
       <<','<<run.pad_stiffness()<<','<<run.pad_tau_us()<<','<<run.release_ms()<<','<<picker_hold
       <<','<<picker_slip<<','<<start<<','<<radius_at_start<<','<<release<<','<<load<<','<<shared
       <<','<<outer<<','<<inner<<','<<up<<','<<residual<<','<<held<<','<<slip<<','<<left_gap
       <<','<<right_gap<<','<<overlap<<','<<tracking<<','<<strain<<','<<bend<<','<<minimum
       <<','<<peak_ms<<','<<surface<<','<<strikes
       <<','<<pair<<','<<faults<<','<<(!faults)<<','<<captured()<<'\n';
    return out.str();
  }
};

// A single interruption invalidates the continuous interval. Measure slip
// against each wrist at the start of its respective stationary hold.
struct Transfer {
  Result r;
  double left_zero=0,right_zero=0;
  bool continuous=true;
  int samples=0;
  void sample(double t,const Load& l,const Load& right,double left_z,double right_z,
              double arc,double local,double radial) {
    const bool picker=std::min(l.tip,l.heel)>loaded;
    const bool receiver=std::min(right.tip,right.heel)>loaded;
    const double ms=t*1000;
    constexpr double eps=1e-9;
    if (!r.run.peel() && (t<.70-eps || r.run.mode=="open")) {
      if (right.normal()>loaded) r.faults|=512;
    }
    if (t>=.45-eps && t<.48-eps && !picker) r.faults|=256;
    if (r.run.peel() && t>=.45-eps && !receiver) r.faults|=512;
    if (t>=.48-eps && t<=.85+eps) continuous&=picker;
    if (t>=.60-eps && t<=.70+eps) {
      if (std::abs(t-.60)<eps) left_zero=arc-left_z;
      r.picker_hold=std::min(r.picker_hold,arc);
      r.picker_slip=std::max(r.picker_slip,left_zero-(arc-left_z));
    }
    if (std::abs(t-.70)<eps) { r.start=local; r.radius_at_start=radial; }
    if (t>=.70-eps) r.minimum=std::min(r.minimum,local);
    if (receiver && r.load<0) r.load=ms;
    if (!receiver) { r.load=-1; r.shared=0; }
    if (std::abs(t-.85)<eps && continuous && receiver)
      r.shared=ms-(r.run.peel()?std::max(450.,r.load):r.load);
    if (t>=.85-eps) {
      if (l.normal()>=loaded) r.release=-1;
      else if (r.release<0) r.release=ms;
    }
    if (t>=1.-eps) {
      if (!samples) right_zero=local-right_z;
      ++samples;
      r.outer+=right.tip;
      r.inner+=right.heel;
      r.up+=right.vertical;
      r.residual=std::max(r.residual,l.normal());
      r.held=std::min(r.held,local);
      r.slip=std::max(r.slip,right_zero-(local-right_z));
    }
  }
  void finish() {
    if (!r.run.peel()) {
      if (samples!=1+std::lround(.1/r.run.dt)) throw std::runtime_error("Incomplete receiving hold");
      r.outer/=samples;
      r.inner/=samples;
      r.up/=samples;
    }
    if (r.strikes || r.pair!="none") r.faults|=4;
    if (!(std::min(r.left_gap,r.right_gap)>0)) r.faults|=8;
    if (r.overlap>=5e-6) r.faults|=16;
    if (r.strain>=.05) r.faults|=32;
    if (r.tracking>=.00015) r.faults|=64;
    if (r.bend>=.035*Beam::arm) r.faults|=128;
  }
};

inline double change(const Result& a,const Result& b) {
  if (!a.captured() || !b.captured()) return INFINITY;
  auto relative=[](double x,double reference){return std::abs(x/reference-1);};
  return std::max({relative(a.picker_hold,b.picker_hold),std::abs(a.picker_slip-b.picker_slip)/.0001,
                   relative(a.minimum,b.minimum),relative(a.bend,b.bend),
                   relative(a.held,b.held),relative(a.outer,b.outer),relative(a.inner,b.inner),
                   relative(a.up,b.up),std::abs(a.slip-b.slip)/.0001});
}
}  // namespace oring::capture
