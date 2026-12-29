#pragma once
#include "capture.h"
#include <fstream>
#include <set>
#include <filesystem>
#include <tuple>

namespace oring::peel {
using namespace capture;
constexpr double finish=1.35, hold=1.25, interval=.0005;

constexpr auto header="plate,tool,experiment,case,nodes,dt_s,shallow_um,radial_um,stroke_m,"
    "picker_hold_m,picker_slip_m,shared_ms,peak_fraction,held_fraction,clear_ms,gap_m,"
    "left_slip_m,right_slip_m,left_up_n,right_up_n,left_gap_m,right_gap_m,overlap_m,"
    "tracking_m,strain,bend_m,peak_ms,peak_surface,plate_steps,rigid_pair,faults,valid,"
    "retained,cleared,outcome";
constexpr auto trace_header="time_s,left_outer_n,left_inner_n,right_outer_n,right_inner_n,"
    "left_tip_m,right_tip_m,left_arc_m,right_arc_m,left_up_n,right_up_n,overlap_m,"
    "clear_fraction,gap_m,left_slip_m,right_slip_m\n";

struct Arc {
  double fraction=0,gap=1;
};

// Uniform rest lengths. Intersect each straight edge with the plane one
// tube radius above the lip. A single point below it rules out full clearance.
inline Arc measure(const mjtNum* vertex,int n) {
  Arc a;
  auto bottom=[&](int i){return vertex[3*i+2]-section-.008;};
  double prev=bottom(n-1);
  for (int i=0;i<n;++i) {
    const double h=bottom(i);
    a.gap=std::min(a.gap,h);
    if (h>0 && prev>0) a.fraction+=1;
    else if (h>0 || prev>0) a.fraction+=std::max(h,prev)/std::abs(h-prev);
    prev=h;
  }
  a.fraction/=n;
  return a;
}

struct Hold {
  double peak=0,fraction=1,clear=-1,gap=1;
  double ls=0,rs=0,left=0,right=0;
  double l0=0,r0=0;
  bool continuous=true;
  int samples=0;

  void sample(double t,const Arc& a,const Load& l,const Load& r,double lp,double rp) {
    if (t<.85-1e-9) return;
    continuous&=std::min({l.tip,l.heel,r.tip,r.heel})>loaded;
    peak=std::max(peak,a.fraction);
    if (a.gap<=0) clear=-1;
    else if (clear<0) clear=t*1000;
    if (t<hold-1e-9) return;
    if (!samples) { l0=lp; r0=rp; }
    ++samples;
    fraction=std::min(fraction,a.fraction);
    gap=std::min(gap,a.gap);
    ls=std::max(ls,l0-lp);
    rs=std::max(rs,r0-rp);
    left+=l.vertical;
    right+=r.vertical;
  }

  bool retained(const Result& r) const {
    return !r.faults && continuous && r.shared>=10-1e-8 && r.picker_hold>=retention &&
           r.picker_slip<=.0001 && ls<=.0001 && rs<=.0001 && left+right>0;
  }
  bool cleared(const Result& r) const {
    return retained(r) && gap>=.0005 && fraction==1 && clear>=0 && clear<=1250+1e-8;
  }
  std::string outcome(const Result& r) const {
    if (r.faults) return "invalid";
    if (cleared(r)) return "clear";
    if (!continuous) return "dropped";
    if (!retained(r) || peak==1) return "unsteady";
    return peak>0?"partial":"seated";
  }

  std::string row(const Result& r) {
    const auto& c=r.run;
    if (samples!=1+std::lround(.1/c.dt)) throw std::runtime_error("Incomplete peel hold");
    left/=samples;
    right/=samples;
    std::ostringstream o;
    o<<std::setprecision(17)<<c.plate<<",hook,"<<c.experiment<<','<<c.mode<<','<<c.nodes<<','
     <<c.dt<<','<<c.shallow()<<','<<c.radial()<<','<<c.stroke()<<','<<r.picker_hold<<','
     <<r.picker_slip<<','<<r.shared<<','<<peak<<','<<fraction<<','<<clear<<','<<gap<<','
     <<ls<<','<<rs<<','<<left<<','<<right<<','<<r.left_gap<<','<<r.right_gap<<','
     <<r.overlap<<','<<r.tracking<<','<<r.strain<<','<<r.bend<<','<<r.peak_ms<<','
     <<r.surface<<','<<r.strikes<<','<<r.pair<<','<<r.faults<<','<<(!r.faults)<<','
     <<retained(r)<<','<<cleared(r)<<','<<outcome(r)<<'\n';
    return o.str();
  }
};

using Key=std::tuple<std::string,int,double>;
inline std::set<Key> cases(const std::string& experiment) {
  std::set<Key> keys;
  for (auto s:{"nominal","limit","edge"}) {
    keys.emplace(s,96,report_step);
    if (experiment=="peelmesh") keys.emplace(s,192,report_step);
    if (experiment=="peeltime") for (double dt:{12.5e-6,6.25e-6}) keys.emplace(s,96,dt);
  }
  if (experiment=="peel") {
    for (auto s:{"still","short","mid","inward","unit","ten","twenty"})
      keys.emplace(s,96,report_step);
  } else if (experiment=="peelmesh") {
    for (auto s:{"half","limit_half","edge_half"}) keys.emplace(s,96,report_step);
  } else if (experiment!="peeltime") throw std::runtime_error("Unknown peel comparison");
  return keys;
}

struct Row {
  Result r;
  Hold h;
  bool good;
};

// Normalize slip by the hold allowance, elapsed time by the peel duration
// and vertical force by ring weight. Either clip may transfer load to its peer.
inline double change(const Row& test,const Row& ref) {
  if (!test.good || !ref.good) return INFINITY;
  const auto& a=test.h;
  const auto& b=ref.h;
  return std::max({std::abs(a.gap/b.gap-1),std::abs(a.clear-b.clear)/400.,
    std::abs(a.left-b.left)/.00981,std::abs(a.right-b.right)/.00981,
    std::abs(a.ls-b.ls)/.0001,std::abs(a.rs-b.rs)/.0001,
    std::abs(test.r.picker_slip-ref.r.picker_slip)/.0001,
    std::abs(test.r.picker_hold/ref.r.picker_hold-1),std::abs(test.r.bend/ref.r.bend-1)});
}

inline void review(std::istream& in,const std::filesystem::path& dir) {
  std::string line;
  std::set<Key> pending;
  std::vector<Row> trials;
  bool passed=true,qualified=true;
  while (std::getline(in,line)) {
    std::replace(line.begin(),line.end(),',',' ');
    std::istringstream is(line);
    Row row{};
    auto& [r,h,good]=row;
    auto& c=r.run;
    int shallow,radial,valid,retained;
    std::string tool,outcome,extra;
    double stroke;
    if (!(is>>c.plate>>tool>>c.experiment>>c.mode>>c.nodes>>c.dt>>shallow>>radial>>stroke
        >>r.picker_hold>>r.picker_slip>>r.shared>>h.peak>>h.fraction>>h.clear>>h.gap>>h.ls
        >>h.rs>>h.left>>h.right>>r.left_gap>>r.right_gap>>r.overlap>>r.tracking>>r.strain
        >>r.bend>>r.peak_ms>>r.surface>>r.strikes>>r.pair>>r.faults>>valid>>retained>>good
        >>outcome) || is>>extra || tool!="hook" || (c.plate!="A" && c.plate!="B") ||
        shallow!=c.shallow() || radial!=c.radial() || stroke!=c.stroke() || valid!=!r.faults ||
        h.fraction<0 || h.peak<h.fraction || h.peak>1 || retained>1 || retained<0)
      throw std::runtime_error("Bad peel row");
    h.continuous=outcome!="dropped";
    if (retained!=h.retained(r) || good!=h.cleared(r) || outcome!=h.outcome(r))
      throw std::runtime_error("Inconsistent peel result");
    if (trials.empty()) {
      if (!c.film()) throw std::runtime_error("Unexpected peel recording");
      pending=cases(c.experiment);
    } else if (trials.front().r.run.plate!=c.plate || trials.front().r.run.experiment!=c.experiment)
      throw std::runtime_error("Mixed peel trials");
    if (!pending.erase({c.mode,c.nodes,c.dt})) throw std::runtime_error("Unexpected peel case");
    passed&=valid;
    if (c.mode=="still") qualified&=!good && h.peak==0;
    else if (c.mode!="short" && c.mode!="mid" && c.impedance_ratio()==5) qualified&=good;
    trials.push_back(row);
  }
  if (trials.empty() || !pending.empty()) throw std::runtime_error("Missing peel trials");
  const auto& first=trials.front();
  const auto& run=first.r.run;
  double worst=0;
  for (const auto& row:trials) {
    const auto& c=row.r.run;
    if (c.nodes==96 && !c.half() && c.dt==report_step) continue;
    const auto mode=c.mode=="half"?"nominal":c.mode.substr(0,c.mode.find("_half"));
    auto compare=[&](double step){
      for (const auto& base:trials)
        if (base.r.run.nodes==96 && base.r.run.mode==mode && base.r.run.dt==step)
          return change(base,row);
      throw std::runtime_error("Missing peel reference");
    };
    worst=std::max(worst,compare(report_step));
    if (c.dt==6.25e-6) worst=std::max(worst,compare(12.5e-6));
  }
  std::ofstream out(dir/"summary.json");
  out.exceptions(std::ios::failbit|std::ios::badbit);
  out<<std::boolalpha<<std::setprecision(17)<<"{\"plate\":\""<<run.plate
     <<"\",\"tool\":\"hook\",\"experiment\":\""<<run.experiment
     <<"\",\"duration_s\":1.35,\"hold_start_s\":1.25,\"timestep_s\":"<<run.dt
     <<",\"trace_step_s\":"<<interval<<",\"mujoco_version\":\""
     <<mj_versionString()<<"\",\"replay_identical\":true,\"passed\":"<<passed
     <<",\"qualified\":"<<(passed && qualified && worst<.1)<<",\"outcome\":\""
     <<first.h.outcome(first.r)<<"\",\"max_change\":";
  if (run.experiment!="peel" && std::isfinite(worst)) out<<worst;
  else out<<"null";
  out<<",\"baseline_change\":null}\n";
  out.close();
}

inline void test() {
  const Trial c{"A","peel","nominal",96,report_step};
  const Script path{c,0};
  if (cases("peel").size()!=10 || cases("peelmesh").size()!=9 || cases("peeltime").size()!=9 ||
      path.opening(hold,false)!=0 || path.opening(hold,true)!=0 ||
      std::abs(path.picker(hold)[2]-path.picker(.45)[2]-c.stroke())>1e-12 ||
      std::abs(path.receiver(.45)[2]+.00018)>1e-12 ||
      std::abs(path.receiver(hold)[2]-path.picker(hold)[2]-.00007)>1e-12 ||
      std::abs(path.receiver(hold)[2]-path.receiver(.85)[2]-c.stroke())>1e-12)
    throw std::runtime_error("Bad peel command");
  const double z=.008+section;
  const mjtNum xyz[]={0,0,z-.001,1,0,z+.001,1,1,z+.001,0,1,z-.001};
  const auto a=measure(xyz,4);
  if (std::abs(a.fraction-.5)>1e-12 || std::abs(a.gap+.001)>1e-12)
    throw std::runtime_error("Bad edge clipping");
  Result r{c};
  r.shared=12;
  const Load grip{.003,.003,0,.0049};
  for (int fault=0;fault<6;++fault) {
    Hold h;
    for (int i=0;i<=5000;++i) {
      // Sample 4000 begins the hold. A one-step slip during the stroke
      // is outside the stationary slip window.
      const bool fail=i==4357;
      h.sample(.85+i*.0001,fail && fault==1?a:Arc{1,.001},
               fail && fault==2?Load{}:grip,grip,fail && fault==3?-.00011:0,0);
    }
    r.faults=fault==4?16:0;
    if (fault==5) h.gap=.0001;
    if (h.cleared(r)!=(fault==0))
      throw std::runtime_error("Bad peel classification for case "+std::to_string(fault));
  }
}
}  // namespace oring::peel
