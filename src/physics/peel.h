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
    "retained,cleared,outcome,ratio,pad_n_m,pad_tau_us,floor_tau_us,first_pad,first_loss_ms,"
    "unload_ms,impact_ms,left_drift_m,right_drift_m,pre_loss_m,pre_impact_m,floor_peak_m,"
    "max_impedance";
constexpr auto drop_header="case,time_s,left_outer_n,left_inner_n,right_outer_n,right_inner_n,"
    "left_outer_m,left_inner_m,right_outer_m,right_inner_m,left_drift_m,right_drift_m,"
    "overlap_m,floor_m,gap_m\n";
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

inline double floor_depth(const mjData* d,int floor) {
  double depth=0;
  for (int i=0;i<d->ncon;++i) {
    const auto& c=d->contact[i];
    if (c.efc_address>=0 && ((c.flex[0]==0 && c.geom[1]==floor) ||
                             (c.flex[1]==0 && c.geom[0]==floor)))
      depth=std::max(depth,-c.dist);
  }
  return depth;
}

// First unloaded pad, complete release and landing can be three distinct
// events. Track the material under each clip, relative to its moving wrist.
struct Loss {
  std::string pad="none";
  double first=-1,unload=-1,impact=-1,left=0,right=0;
  double before=0,flight=0,floor_peak=0,impedance=0;
  double l0=0,r0=0;

  void sample(double t,const Load& l,const Load& r,double lp,double rp,double floor,
              double gap,std::ostream* trace) {
    if (std::abs(t-.85)<1e-9) { l0=lp; r0=rp; }
    if (t>=.85-1e-9) {
      const double a=l0-lp,b=r0-rp;
      if (first<0) {
        if (l.tip<=loaded) pad="left_outer";
        else if (l.heel<=loaded) pad="left_inner";
        else if (r.tip<=loaded) pad="right_outer";
        else if (r.heel<=loaded) pad="right_inner";
        if (pad!="none") first=t*1000;
        else { left=std::max(left,a); right=std::max(right,b); }
      }
      if (unload<0 && std::max({l.tip,l.heel,r.tip,r.heel})<=loaded) unload=t*1000;
      if (first>=0 && floor>0) {
        if (impact<0) impact=t*1000;
        floor_peak=std::max(floor_peak,floor);
      }
      if (trace)
        *trace<<"unit,"<<t<<','<<l.tip<<','<<l.heel<<','<<r.tip<<','<<r.heel<<','
              <<l.tip_overlap<<','<<l.heel_overlap<<','<<r.tip_overlap<<','<<r.heel_overlap
              <<','<<a<<','<<b<<','<<l.overlap<<','<<floor<<','<<gap<<'\n';
    }
    if (first<0) before=std::max(before,l.overlap);
    if (impact<0) flight=std::max(flight,l.overlap);
  }
};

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

  std::string row(const Result& r,const Loss& loss) {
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
     <<retained(r)<<','<<cleared(r)<<','<<outcome(r)<<','<<c.impedance_ratio()<<','
     <<c.pad_stiffness()<<','<<c.pad_tau_us()<<','<<c.floor_tau_us()<<','<<loss.pad<<','
     <<loss.first<<','<<loss.unload<<','<<loss.impact<<','<<loss.left<<','<<loss.right<<','
     <<loss.before<<','<<loss.flight<<','<<loss.floor_peak<<','<<loss.impedance<<'\n';
    return o.str();
  }
};

using Key=std::tuple<std::string,int,double>;
inline std::set<Key> cases(const std::string& experiment) {
  std::set<Key> keys;
  if (experiment=="peelseat") {
    for (auto s:{"nominal","passive","legacy","soft","medium","firm","edge","inward",
                 "firm_edge","firm_inward","gentle","gentle_edge"})
      keys.emplace(s,96,report_step);
    return keys;
  }
  if (experiment=="peeldrop") {
    keys.emplace("unit",96,report_step);
    for (auto s:{"unit","floor"}) for (double dt:{12.5e-6,6.25e-6}) keys.emplace(s,96,dt);
    return keys;
  }
  if (experiment=="peelpad") {
    for (auto s:{"nominal","legacy","soft","medium","hard","damped","fastpad","five","ten","twenty"})
      keys.emplace(s,96,report_step);
    return keys;
  }
  for (auto s:{"nominal","limit","edge"}) {
    keys.emplace(s,96,report_step);
    if (experiment=="peelmesh") keys.emplace(s,192,report_step);
    if (experiment=="peeltime") for (double dt:{12.5e-6,6.25e-6}) keys.emplace(s,96,dt);
  }
  if (experiment=="peel") {
    for (auto s:{"still","short","mid","inward","five","ten","twenty"})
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
    int ratio,stiffness,tau,floor_tau;
    Loss loss;
    std::string tool,outcome,extra;
    double stroke;
    if (!(is>>c.plate>>tool>>c.experiment>>c.mode>>c.nodes>>c.dt>>shallow>>radial>>stroke
        >>r.picker_hold>>r.picker_slip>>r.shared>>h.peak>>h.fraction>>h.clear>>h.gap>>h.ls
        >>h.rs>>h.left>>h.right>>r.left_gap>>r.right_gap>>r.overlap>>r.tracking>>r.strain
        >>r.bend>>r.peak_ms>>r.surface>>r.strikes>>r.pair>>r.faults>>valid>>retained>>good
        >>outcome>>ratio>>stiffness>>tau>>floor_tau>>loss.pad>>loss.first>>loss.unload
        >>loss.impact>>loss.left>>loss.right>>loss.before>>loss.flight>>loss.floor_peak
        >>loss.impedance) || is>>extra || tool!="hook" || (c.plate!="A" && c.plate!="B") ||
        ratio!=c.impedance_ratio() || stiffness!=c.pad_stiffness() || tau!=c.pad_tau_us() ||
        floor_tau!=c.floor_tau_us() || (loss.first<0)!=(loss.pad=="none") ||
        (loss.first>=0 && (loss.first<850-1e-8 || loss.first>1350+1e-8)) ||
        (loss.unload>=0 && (loss.first<0 || loss.unload<loss.first)) ||
        (loss.impact>=0 && (loss.first<0 || loss.impact<loss.first)) ||
        loss.before>loss.flight || loss.flight>r.overlap || loss.floor_peak>r.overlap ||
        (loss.impact<0)!=(loss.floor_peak==0) || (r.overlap>=5e-6 && !(r.faults&16)) ||
        shallow!=c.shallow() || radial!=c.radial() || stroke!=c.stroke() || valid!=!r.faults ||
        h.fraction<0 || h.peak<h.fraction || h.peak>1 || retained>1 || retained<0)
      throw std::runtime_error("Bad peel row");
    h.continuous=loss.first<0;
    if (retained!=h.retained(r) || good!=h.cleared(r) || outcome!=h.outcome(r))
      throw std::runtime_error("Inconsistent peel result");
    if (trials.empty()) {
      if (!c.film()) throw std::runtime_error("Unexpected peel recording");
      pending=cases(c.experiment);
    } else if (trials.front().r.run.plate!=c.plate || trials.front().r.run.experiment!=c.experiment)
      throw std::runtime_error("Mixed peel trials");
    if (!pending.erase({c.mode,c.nodes,c.dt})) throw std::runtime_error("Unexpected peel case");
    passed&=valid;
    if (c.diagnostic()) qualified=false;
    else if (c.mode=="still") qualified&=retained && !good && h.peak==0;
    else if (c.mode!="short" && c.mode!="mid") qualified&=good;
    trials.push_back(row);
  }
  if (trials.empty() || !pending.empty()) throw std::runtime_error("Missing peel trials");
  const auto& first=trials.front();
  const auto& run=first.r.run;
  double worst=0;
  for (const auto& row:trials) {
    const auto& c=row.r.run;
    if (run.diagnostic()) continue;
    if (run.experiment=="peel") {
      // Only the three ratio controls match the nominal placement and
      // stroke. Normalize each against the default solver (ratio 1).
      if (c.impedance_ratio()!=1) worst=std::max(worst,change(row,first));
      continue;
    }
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
  if (!run.diagnostic() && std::isfinite(worst)) out<<worst;
  else out<<"null";
  out<<",\"baseline_change\":null}\n";
  out.close();
}

inline void test() {
  const Trial c{"A","peel","nominal",96,report_step};
  const Script path{c,0};
  const Script passive{{"A","peelseat","passive",96,report_step},0};
  const Script original{{"A","peeldrop","unit",96,report_step},0};
  if (cases("peelseat").size()!=12 || c.pad_stiffness()!=40000 ||
      passive.run.pad_stiffness()!=c.pad_stiffness() || original.run.pad_stiffness()!=4000 ||
      path.descent(.35)!=path.descent(.45) || original.descent(.35)>=original.descent(.45))
    throw std::runtime_error("Incorrect seating control");
  for (int i=0;i<=480;++i) {
    const double t=i*.001,f=path.opening(t,false);
    if (f<0 || f>.020 || (t>=.050 && t<=.35 && std::abs(f-.01428)>1e-12) ||
        (t>=.435 && f!=0) || f!=path.opening(t,true) || passive.opening(t,false)!=0 ||
        original.opening(t,true)!=0 || path.picker(t)!=passive.picker(t) ||
        path.receiver(t)!=passive.receiver(t))
      throw std::runtime_error("Unmatched insertion or jaw drive");
  }
  if (cases("peeldrop").size()!=5 || cases("peelpad").size()!=10 || c.impedance_ratio()!=1 ||
      cases("peel").size()!=10 || cases("peelmesh").size()!=9 || cases("peeltime").size()!=9 ||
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
  Row base{r,Hold{},true};
  base.r.bend=1e-5;
  base.h.gap=.003;
  base.h.clear=1050;
  Row changed=base;
  changed.h.ls=11e-6;
  if (change(base,base)!=0 || std::abs(change(changed,base)-.11)>1e-12)
    throw std::runtime_error("Incorrect slip sensitivity");
  changed.good=false;
  if (std::isfinite(change(changed,base))) throw std::runtime_error("Failed lift compared");
  const Load grip{.003,.003,0,.0049};
  Loss loss;
  Load pair=grip;
  pair.overlap=2e-6;
  loss.sample(.85,pair,grip,.001,0,0,0,nullptr);
  loss.sample(.96,pair,grip,.0008,0,0,0,nullptr);
  loss.sample(1,pair,Load{.003,0},0,0,0,0,nullptr);
  loss.sample(1.1,Load{},Load{},0,0,0,0,nullptr);
  pair.overlap=40e-6;
  loss.sample(1.2,pair,grip,0,0,40e-6,0,nullptr);
  if (loss.pad!="right_inner" || loss.first!=1000 || loss.unload!=1100 || loss.impact!=1200 ||
      std::abs(loss.left-.0002)>1e-12 || loss.before!=2e-6 || loss.flight!=2e-6 ||
      loss.floor_peak!=40e-6) throw std::runtime_error("Incorrect release sequence");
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
