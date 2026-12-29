// Load the outside flank using the assembled YAM. Measure the two pads
// independently, then compare the roll and vertical retreat.
#include "../physics/clearance.h"
#include "../physics/extraction.h"
#include "../physics/shallow.h"
#include "../robotics/contact.h"
#include "../robotics/roll.h"
#include "../rendering/contact.h"
#include <iostream>
#include <memory>
#include <set>
#include <string_view>

namespace fs = std::filesystem;
namespace {
using namespace oring::extraction;
constexpr double section=.001765, pad=.00016, radius=.01426;
constexpr double press=.006;  // combined normal load request in N

double ramp(double t,double begin,double end) {
  const double u=std::clamp((t-begin)/(end-begin),0.,1.);
  return u*u*u*(10+u*(-15+6*u));
}

struct Trial {
  std::string plate,tool,experiment,mode;
  int nodes;
  double dt;
  bool hook() const { return tool=="hook"; }
  bool shallow() const { return shallow_sweep(experiment); }
  bool blades() const { return experiment=="bend" || experiment=="tolerance" || experiment=="margin" || shallow(); }
  bool clip() const { return blades() || experiment=="seat" || experiment=="clasp"; }
  bool lift() const { return experiment=="clasp" || experiment=="lift" || experiment=="replay" ||
                            experiment=="tolerance" || experiment=="margin" || shallow(); }
  bool roll() const { return !clip() && lift() && hook() && mode!="vertical"; }
  double pitch() const { return blades()?79+setting(mode).pitch:!hook() && experiment=="lift"?83:79; }
  bool clear() const { return mode=="clear"; }
  double delay() const { return blades()?.30:0.; }
  double duration() const { return delay()+(lift() ? .4 : .26); }
};

// Integrate the quintic velocity ramps analytically. Constant speed
// through first touch avoids the original peak speed at mid insertion.
double insertion_fraction(double t,double finish) {
  constexpr double brake=.020;
  const double span=finish-.005,u=std::clamp(t-.005,0.,span);
  auto area=[](double x){return x*x*x*x*(2.5+x*(-3+x));};
  if (u<brake) return brake*area(u/brake)/(span-brake);
  if (u>span-brake) return 1-brake*area((span-u)/brake)/(span-brake);
  return (u-brake/2)/(span-brake);
}

// A spherical pad meets the unloaded torus at a specified bearing.
struct Stroke {
  const Trial& run;
  double center, correction=0, rate=0, stamp=0;
  Roll turn{};
  Setting placement=run.blades()?setting(run.mode):Setting{};
  std::array<double,3> operator()(double t) const {
    const double half=run.hook() ? .001 : 0.;
    const double offset=run.mode=="inward" ? -50e-6 : run.mode=="outward" ? 50e-6 : 0.;
    if (run.clip()) {
      // Move only the wrist. Both opposing pads slide on passive springs.
      // Extra approach height keeps even the deepest combined error clear at reset.
      const double start=run.blades()?.00116:.00106;
      const double depth=start+(run.mode=="shallow"?0.:.00018);
      const double progress=run.blades()?insertion_fraction(t,.15+run.delay()):ramp(t,.005,.15);
      const double insertion=run.clear()?0:depth*progress;
      const double travel=run.lift()?.0015*ramp(t-run.delay(),.18,.30):0.;
      return {-radius-(run.blades()?placement.radial*1e-6:offset),placement.tangent*1e-6,
              center+start-.00007-insertion+travel-placement.depth*1e-6};
    }
    const double sine=std::sin(61*std::numbers::pi/180)+offset/(section+pad);
    const double rise=run.lift() ? ramp(t,.18,.30) : 0.;
    const double release=run.lift() ? rise : ramp(t,.18,.245);
    // Approach vertically so the shaft stays in the annulus on plate B.
    const double gap=std::lerp(.00035,run.clear() ? .00015 : .000002,ramp(t,.005,.065));
    // Extrapolate over the servo's centred difference stencil. Without
    // velocity feedforward the small corrections stick in joint friction.
    const double distance=section+pad-(correction+rate*(t-stamp))*(1-release);
    const double height=distance*std::sqrt(1-sine*sine);
    double r=radius+distance*sine;
    if (run.roll() && t>.18) r-=turn.inward(t,.0015*rise,distance*sine,height);
    const double x=-std::sqrt(r*r-half*half);
    return {x,-half,center+height-pad+gap+(run.lift()?.0015:.00035)*release};
  }

  void update(double time,const Load& f) {
    if (run.clip()) return;
    if (run.roll() && !run.clear() && time>=.18) turn.update(time,f.radial,run.dt);
    if (run.clear() || time<.065 || time>=.18) { rate=0; return; }
    // Integrate measured force error into a bounded tip displacement. Use
    // only the combined reading, never the mesh or individual pad balance.
    const double speed=std::clamp(.36*(press*ramp(time,.065,.095)-f.normal()),-.0009,.0009);
    rate+=(speed-rate)*run.dt/.003;
    stamp=time+run.dt;
    correction=std::clamp(correction+run.dt*rate,-.00005,.00009);
  }
};

struct Result {
  Trial run;
  double tip=0,heel=0,radial=0,vertical=0,peak=0,overlap=0,tracking=0;
  int strikes=0,missed=0;
  double lift=0,held=0,retained=0,slip=0;
  double cap=0,shaft=0,hit=-1;
  std::string pair="none";
  double reaction=0,loss=-1,last=-1,peak_up=0,mean_up=0,peak_radial=0;
  int faults=0,valid=0;
  Deflection bend{};

  std::string row() const {
    std::ostringstream s;
    s<<std::setprecision(17)<<run.plate<<','<<run.tool<<','<<run.experiment<<','<<run.mode
     <<','<<run.nodes<<','<<run.dt<<','<<tip<<','<<heel<<','<<radial<<','<<vertical
     <<','<<peak<<','<<overlap<<','<<tracking<<','<<strikes<<','<<missed<<','<<lift
     <<','<<held<<','<<retained<<','<<slip<<','<<cap<<','<<shaft<<','<<hit<<','<<pair
     <<','<<reaction<<','<<loss<<','<<last<<','<<peak_up<<','<<mean_up<<','<<peak_radial;
    if (run.blades()) {
      const auto p=setting(run.mode);
      s<<','<<p.radial<<','<<p.tangent<<','<<p.depth<<','<<p.pitch<<','<<p.young;
      if (run.shallow()) s<<','<<p.ratio;
      s<<','<<bend.peak[0]<<','<<bend.peak[1]<<','<<bend.mean[0]<<','<<bend.mean[1]
       <<','<<bend.stress<<','<<bend.gap<<','<<bend.retained;
    }
    s<<','<<faults<<','<<valid<<'\n';
    return s.str();
  }
  std::string outcome() const {
    if (strikes) return "strike";
    if (run.lift() && peak<=loaded) return "miss";
    if (!valid) return "invalid";
    if (!run.lift()) return "validated";
    if (retained>=100-1e-8 && held>=retention && slip<=.0001 && (!run.blades() || loss<0))
      return "retained";
    return lift>=.00005 ? "temporary" : "slip";
  }
};
std::string columns(bool blades,bool shallow=false) {
  std::string header="plate,tool,experiment,case,nodes,dt_s,tip_n,heel_n,radial_n,vertical_n,peak_n,"
    "overlap_m,tracking_m,plate_steps,missed_steps,peak_lift_m,held_lift_m,retained_ms,slip_m,"
    "tip_gap_m,shaft_gap_m,rigid_time_s,rigid_pair,reaction_n,first_loss_ms,last_load_ms,"
    "peak_up_n,mean_up_n,peak_radial_n,";
  if (blades) {
    header+="radial_um,tangent_um,depth_um,pitch_deg,young_gpa,";
    if (shallow) header+="damping_ratio,";
    header+="outer_bend_m,inner_bend_m,outer_hold_m,inner_hold_m,stress_pa,shape_gap_m,retained_ok,";
  }
  return header+"faults,valid";
}

struct Sample {
  std::string row,trace;
  bool operator==(const Sample&) const = default;
};

Sample simulate(const mjModel* m,mjData* d,Pads& pads,const Blades& blades,const Trial& run,double center,
                oring::ContactViews* views,const fs::path& frames) {
  mj_resetData(m,d);
  Stroke path{run,center};
  Clearance clearance(m);
  oring::ContactDrive arm(m,d,center+section,run.pitch(),run.clear(),std::ref(path),run.delay());
  if (run.clip()) {
    const auto q=arm.point(d);
    for (int sign:{-1,1}) {
      const int geom=mj_name2id(m,mjOBJ_GEOM,sign<0?"left_terminal":"left_heel");
      const auto* p=d->geom_xpos+3*geom;
      const double angle=(run.pitch()-79)*std::numbers::pi/180;
      if (std::hypot(p[0]-q[0]-sign*.00156*std::cos(angle),p[1]-q[1],
                     p[2]-q[2]-.00007+sign*.00156*std::sin(angle))>1e-6)
        throw std::runtime_error("Incorrect jaw orientation");
    }
  } else if (run.hook()) {
    const int heel=mj_name2id(m,mjOBJ_GEOM,"left_heel");
    const auto* p=d->geom_xpos+3*heel;
    const auto q=arm.point(d);
    const double bearing=61*std::numbers::pi/180;
    const double skew=(std::hypot(p[0],p[1])-std::hypot(q[0],q[1]))*std::sin(bearing)
        +(p[2]-pad-q[2])*std::cos(bearing);
    if (std::abs(skew)>1e-7)
      throw std::runtime_error("Hook skew in um: "+std::to_string(skew*1e6));
  }
  const int anchor=run.nodes/2;
  std::array<int,2> slides{};
  if (run.clip()) {
    slides={mj_name2id(m,mjOBJ_JOINT,"left_outer_slide"),mj_name2id(m,mjOBJ_JOINT,"left_inner_slide")};
    for (int j:slides) if (j<0 || !m->jnt_limited[j]) throw std::runtime_error("Missing slide limits");
  }
  if ((std::abs(d->flexvert_xpos[3*anchor+1])>1e-9)!=(run.mode=="half"))
    throw std::runtime_error("Unexpected mesh phase");
  auto ticks=[&](double t){return int(std::lround(t/run.dt));};
  const int steps=ticks(run.duration());
  Result r{run};
  std::ostringstream trace;
  trace<<std::setprecision(17)<<"time_s,tip_n,heel_n,radial_n,vertical_n,tip_z_m,lift_m,overlap_m\n";
  double strain=0,at_hold=0;
  bool other=false,late=false;
  int continuous=0;
  for (int k=0;k<=steps;++k) {
    const double t=k*run.dt;
    if (std::abs(d->time-t)>1e-9) throw std::runtime_error("Unexpected reset");
    // Sample the endpoint from the same discrete solver as every other step.
    arm.command(d);
    mj_step1(m,d);
    const double bend=blades.sample(m,d,r.bend,k>=ticks(.15+run.delay()) && k<ticks(.18+run.delay()));
    pads.prepare(d);
    mj_step2(m,d);
    clearance.sample(m,d,t);
    arm.check(d);
    for (const auto& w:d->warning) if (w.number) throw std::runtime_error("Solver warning");
    const auto f=pads.measure(m,d);
    const double z=arm.point(d)[2],error=arm.error(d,t);
    if (!std::isfinite(error)) throw std::runtime_error("Invalid tip position");
    r.tracking=std::max(r.tracking,error);
    r.peak=std::max(r.peak,f.normal());
    r.overlap=std::max(r.overlap,f.overlap);
    r.strikes+=f.strike;
    other|=f.other;
    if (k>=ticks(.15+run.delay()) && k<ticks(.18+run.delay())) {
      r.tip+=f.tip;
      r.heel+=f.heel;
      r.radial+=f.radial;
      r.vertical+=f.vertical;
      if (!run.clear() && (f.tip<=loaded || (run.hook() && f.heel<=loaded))) ++r.missed;
    }
    if (run.clip()) {
      for (int j:slides) {
        const double q=d->qpos[m->jnt_qposadr[j]];
        if (!(q>m->jnt_range[2*j] && q<m->jnt_range[2*j+1])) r.faults|=1;
      }
      if (!run.lift() && !run.clear() && k>=ticks(.18+run.delay())) late|=std::min(f.tip,f.heel)<=loaded;
    } else if (!run.lift() && k>=ticks(.25+run.delay())) late|=f.normal()>loaded;
    double height=-1;
    for (int i=0;i<run.nodes;++i) {
      const double h=d->flexvert_xpos[3*i+2]-center;
      const double stretch=d->flexedge_length[i]/m->flexedge_length0[i]-1;
      if (!std::isfinite(stretch+h)) throw std::runtime_error("Invalid rod state");
      strain=std::max(strain,std::abs(stretch));
      // Follow the original material within 30 degrees of -X.
      if (std::abs(i-anchor)*12<=run.nodes) height=std::max(height,h);
    }
    if (run.clip() && k<=ticks(.18+run.delay()) && height>=retention) r.faults|=2;
    const bool carrying=(run.clip()?std::min(f.tip,f.heel):f.normal())>loaded;
    if (run.lift() && k>=ticks(.18+run.delay())) {
      if (carrying) {
        r.last=t*1000;
        r.lift=std::max(r.lift,height);
      } else if (r.loss<0 && (r.last>=0 || !run.clear())) r.loss=t*1000;
      r.peak_radial=std::max(r.peak_radial,std::abs(f.radial));
      if (k<ticks(.30+run.delay())) {
        r.peak_up=k==ticks(.18+run.delay()) ? f.vertical : std::max(r.peak_up,f.vertical);
        r.mean_up+=f.vertical;
      }
    }
    if (run.lift() && k>=ticks(.30+run.delay())) {
      if (k==ticks(.30+run.delay())) { r.held=height; at_hold=height-z; }
      r.held=std::min(r.held,height);
      r.slip=std::max(r.slip,at_hold-(height-z));
      if (height>=retention && carrying) {
        ++continuous;
        r.retained=std::max(r.retained,(continuous-1)*run.dt*1000);
      } else continuous=0;
    }
    if (run.lift() || k%ticks(.001)==0)
      trace<<t<<','<<f.tip<<','<<f.heel<<','<<f.radial<<','<<f.vertical<<','<<z<<','<<height
           <<','<<f.overlap<<'\n';
    if (views && (k<steps || run.shallow()) && k%ticks(.01)==0) {
      const double local=t-run.delay();
      const char* phase=local<.065?"ALIGN":local<.18?"PRESS":!run.lift()?"RELEASE":local<.30?"LIFT":"HOLD";
      if (run.clip() && (!run.lift() || local<.18)) phase=local<.15?"INSERT":"SEAT";
      views->save_extraction(m,d,frames/(std::to_string(k/ticks(.01))+".ppm"),
          run.plate,run.clip()?"clip":run.tool,run.experiment,phase,t,f.tip,f.heel,height,f.overlap,
          run.blades()?bend:-1.,run.shallow() && k>=ticks(.30+run.delay())?r.slip:-1.);
    }
    path.update(t,f);
  }
  r.mean_up/=ticks(.30+run.delay())-ticks(.18+run.delay());
  r.cap=clearance.tip;
  r.shaft=clearance.shaft;
  r.hit=clearance.time;
  r.pair=clearance.pair;
  r.reaction=clearance.force;
  const int count=ticks(.18+run.delay())-ticks(.15+run.delay());
  for (auto& value:r.bend.mean) value/=count;
  r.bend.gap=std::min(r.cap,r.shaft)-Beam::allowance(r.bend.maximum());
  for (auto* x:{&r.tip,&r.heel,&r.radial,&r.vertical}) *x/=count;
  const double normal=r.tip+r.heel;
  const bool engaged=!r.missed && r.tip>.0005 && (!run.hook() || r.heel>.0005)
      && (run.clip() ? std::abs(r.radial)<.15*normal :
          r.radial>.45*normal && r.vertical<-.35*normal && std::abs(normal/press-1)<.10);
  if (other) r.faults|=4;
  if (run.clear()?r.peak>loaded:!engaged) r.faults|=8;
  if (late) r.faults|=16;
  if (r.strikes || r.hit>=0) r.faults|=32;
  if (!(r.cap>0 && r.shaft>0)) r.faults|=64;
  if (r.overlap>=5e-6) r.faults|=128;
  if (strain>=.05) r.faults|=256;
  if (r.tracking>=.00015) r.faults|=512;
  if (r.bend.maximum()>=.035*Beam::arm) r.faults|=1024;
  if (run.blades() && r.bend.gap<=0) r.faults|=2048;
  r.valid=!r.faults;
  r.bend.retained=r.outcome()=="retained";
  return {r.row(),trace.str()};
}

double comparison(const Result& a,const Result& b) {
  double worst=0;
  auto check=[&](double x,double reference) {
    const auto delta=std::abs((x-reference)/reference);
    worst=std::max(worst,std::isfinite(delta)?delta:INFINITY);
  };
  check(a.tip,b.tip);
  if (a.run.hook()) check(a.heel,b.heel);
  if (a.run.blades()) for (int i=0;i<2;++i) {
    check(a.bend.mean[i],b.bend.mean[i]);
    check(a.bend.peak[i],b.bend.peak[i]);
  }
  if (a.run.clip()) {
    // Opposing reactions can cancel. Compare force errors to the
    // reference clamp load while still testing each pad independently.
    const double load=b.tip+b.heel;
    if (!(load>0)) return INFINITY;
    worst=std::max({worst,std::abs(a.radial-b.radial)/load,std::abs(a.vertical-b.vertical)/load});
    if (a.run.lift() && b.held>=retention) {
      check(a.held,b.held);
      worst=std::max(worst,std::abs(a.slip-b.slip)/.0001);
      check(a.mean_up,b.mean_up);
    }
  } else {
    check(a.radial,b.radial);
    check(a.vertical,b.vertical);
  }
  // Below the overlap limit a lift is indistinguishable from contact error.
  if (a.run.lift() && std::max(a.lift,b.lift)>=5e-6) check(a.lift,b.lift);
  return worst;
}

void review(const fs::path& dir) {
  std::ifstream in(dir/"validation.csv");
  std::string line;
  if (!std::getline(in,line) || (line!=columns(true) && line!=columns(false) && line!=columns(true,true)))
    throw std::runtime_error("Incorrect trial schema");
  const bool shallow=line==columns(true,true);
  const bool blades=shallow || line==columns(true);
  std::set<std::tuple<std::string,int,double>> seen;
  const std::array<std::string,8> modes={"nominal","nominal","nominal","half","clear","smooth","inward","outward"};
  std::vector<Result> rows;
  bool passed=true;
  while (std::getline(in,line)) {
    const auto i=rows.size();
    std::replace(line.begin(),line.end(),',',' ');
    std::istringstream fields(line);
    Result r{};
    auto& c=r.run;
    std::string extra;
    if (!(fields>>c.plate>>c.tool>>c.experiment>>c.mode>>c.nodes>>c.dt>>r.tip>>r.heel>>r.radial
          >>r.vertical>>r.peak>>r.overlap>>r.tracking>>r.strikes>>r.missed>>r.lift>>r.held
          >>r.retained>>r.slip>>r.cap>>r.shaft>>r.hit>>r.pair>>r.reaction>>r.loss>>r.last
          >>r.peak_up>>r.mean_up>>r.peak_radial) || c.blades()!=blades)
      throw std::runtime_error("Incomplete trial");
    if (blades) {
      Setting p;
      auto& b=r.bend;
      if (c.shallow()!=shallow || !(fields>>p.radial>>p.tangent>>p.depth>>p.pitch>>p.young) ||
          (shallow && !(fields>>p.ratio)) || !(fields>>b.peak[0]>>b.peak[1]
            >>b.mean[0]>>b.mean[1]>>b.stress>>b.gap>>b.retained) || p!=setting(c.mode) ||
          !(shallow ? shallow_case(c.experiment,c.mode,c.nodes,c.dt) :
                      blade_case(c.experiment,i,c.mode,c.nodes,c.dt)))
        throw std::runtime_error("Incorrect blade sweep");
      if (shallow && (!seen.emplace(c.mode,c.nodes,c.dt).second ||
          (!i && (c.mode!=recorded_case(c.experiment) || c.nodes!=96 || c.dt!=50e-6))))
        throw std::runtime_error("Duplicate or incorrect shallow trial");
    } else if (i>modes.size() ||
               c.mode!=(i<modes.size()?modes[i]:c.clip()?"shallow":c.hook()?"vertical":"outward") ||
               c.nodes!=((i==1 || (i==8 && !c.hook()))?192:96) || c.dt!=(i==2?25e-6:50e-6))
      throw std::runtime_error("Incorrect control");
    if (!(fields>>r.faults>>r.valid) || fields>>extra || r.valid!=!r.faults ||
        (blades && r.bend.retained!=(r.outcome()=="retained")) ||
        (r.valid!=0 && r.valid!=1) ||
        (i && (c.plate!=rows[0].run.plate || c.tool!=rows[0].run.tool ||
               c.experiment!=rows[0].run.experiment)))
      throw std::runtime_error("Inconsistent trial");
    rows.push_back(r);
    passed=passed && r.valid==1 && r.cap>0 && r.shaft>0 && !r.strikes && r.hit<0;
  }
  if (in.bad() || rows.empty() || rows.size()!=(shallow?shallow_count(rows[0].run.experiment):
                                                 blades?blade_count(rows[0].run.experiment):
                                                 rows[0].run.lift()?9:6))
    throw std::runtime_error("Incomplete side-contact sweep");
  const auto& base=rows[0];
  const auto& c=base.run;
  std::ofstream out;
  out.exceptions(std::ios::failbit|std::ios::badbit);
  out.open(dir/"summary.json");
  out<<std::boolalpha<<std::setprecision(17)
     <<"{\"plate\":\""<<c.plate<<"\",\"tool\":\""<<c.tool<<"\",\"experiment\":\""<<c.experiment
     <<"\",\"duration_s\":"<<c.duration()<<",\"timestep_s\":"<<c.dt
     <<",\"mujoco_version\":\""<<mj_versionString()<<"\",\"replay_identical\":true";
  auto emit=[&](std::string_view name,const Result& a,const Result& reference) {
    double delta=comparison(a,reference);
    passed=passed && delta<.1 && a.outcome()==reference.outcome();
    out<<",\""<<name<<"_change\":";
    if (std::isfinite(delta)) out<<delta;
    else out<<"null";
  };
  if (shallow) {
    out<<",\"recorded_case\":\""<<c.mode<<'"';
    std::map<Grid,DepthRange> ranges;
    double worst=0;
    int flips=0;
    for (const auto& r:rows) {
      const auto p=setting(r.run.mode);
      if (c.experiment!="damping")
        ranges[{p.radial,r.run.nodes,r.run.dt}].add(-p.depth,r.valid,r.bend.retained);
      for (const auto& ref:rows) {
        if (!r.valid || !ref.valid || ref.run.mode!=r.run.mode) continue;
        const bool mesh=r.run.dt==ref.run.dt && r.run.nodes<ref.run.nodes;
        const bool step=r.run.nodes==ref.run.nodes && r.run.dt>ref.run.dt;
        if (!mesh && !step) continue;
        worst=std::max(worst,comparison(r,ref));
        flips+=r.bend.retained!=ref.bend.retained;
      }
    }
    passed=passed && worst<.1;
    out<<",\"classification_changes\":"<<flips<<",\"max_change\":";
    if (std::isfinite(worst)) out<<worst;
    else out<<"null";
    if (!ranges.empty()) write_brackets(out,ranges);
  } else {
    emit("mesh",base,rows[1]);
    emit("time",base,rows[2]);
    emit("phase",rows[3],base);
  }
  if (blades && !shallow) {
    out<<",\"damping_ratio\":"<<setting(c.mode).ratio;
    if (c.experiment!="margin") {
      emit("fine_time",base,rows[9]);
      emit("finest_time",base,rows[10]);
      emit("last_halving",rows[9],rows[10]);
      if (c.experiment=="bend") emit("smooth_time",rows[5],rows[11]);
    } else {
      emit("outer_mesh",rows[15],rows[16]);
      emit("outer_time",rows[15],rows[17]);
    }
  }
  if (blades) {
    bool qualified=passed;
    for (const auto& r:rows) {
      if (r.run.clear() || r.run.mode=="smooth") {
        if (r.bend.retained) qualified=false;
      } else if (r.run.lift() && !r.bend.retained) qualified=false;
      if (!r.run.clear() && r.run.mode!="rigid") {
        const Beam beam{setting(r.run.mode).young};
        for (int i=0;i<2;++i) {
          const double expected=(i?r.heel:r.tip)/beam.spring();
          if (!(expected>0 && std::abs(r.bend.mean[i]/expected-1)<.10)) qualified=false;
        }
      }
    }
    out<<",\"lift_start_s\":"<<.18+c.delay()<<",\"qualified\":"<<qualified;
  }
  out<<",\"passed\":"<<passed<<",\"outcome\":\""<<base.outcome()<<"\"}\n";
}

// A separate bench fixture removes gravity and contact. Apply opposite
// forces at the actual pad centers, without prescribing either joint.
void bench(const fs::path& tool) {
  std::ifstream file(tool);
  if (!file) throw std::runtime_error("Missing blade fixture");
  std::ostringstream xml;
  xml<<R"(<mujoco><option integrator="discrete" gravity="0 0 0" timestep=".00005">)"
     <<R"(<flag contact="disable"/></option><worldbody>)"<<file.rdbuf()<<"</worldbody></mujoco>";
  char error[1024]{};
  std::unique_ptr<mjSpec,decltype(&mj_deleteSpec)> spec(
      mj_parseXMLString(xml.str().c_str(),nullptr,error,sizeof(error)),mj_deleteSpec);
  if (!spec) throw std::runtime_error(error);
  std::unique_ptr<mjModel,decltype(&mj_deleteModel)> model(mj_compile(spec.get(),nullptr),mj_deleteModel);
  auto* m=model.get();
  if (!m || m->nv!=4) throw std::runtime_error("Invalid clip fixture");
  Blades blades(m,Setting{},"");
  std::unique_ptr<mjData,decltype(&mj_deleteData)> state(mj_makeData(m),mj_deleteData);
  auto* d=state.get();
  if (!d) throw std::runtime_error("Missing fixture state");
  const int slides[]={mj_name2id(m,mjOBJ_JOINT,"outer_slide"),mj_name2id(m,mjOBJ_JOINT,"inner_slide")};
  const int pads[]={mj_name2id(m,mjOBJ_GEOM,"terminal"),mj_name2id(m,mjOBJ_GEOM,"heel")};
  const int center=mj_name2id(m,mjOBJ_SITE,"tool_tip");
  if (center<0) throw std::runtime_error("Missing clip midpoint");
  for (int i:{0,1}) if (slides[i]<0 || pads[i]<0) throw std::runtime_error("Invalid fixture names");
  mj_forward(m,d);
  for (double force:{.007,.014,0.}) {
    for (int k=0;k<1000;++k) {
      mju_zero(d->qfrc_applied,m->nv);
      for (int i:{0,1}) {
        mjtNum load[3];
        mju_scl3(load,d->xaxis+3*slides[i],force);
        mj_applyFT(m,d,load,nullptr,d->geom_xpos+3*pads[i],m->geom_bodyid[pads[i]],d->qfrc_applied);
      }
      mj_step(m,d);
    }
    mj_forward(m,d);
    for (int i:{0,1}) {
      const double slide=d->qpos[m->jnt_qposadr[slides[i]]];
      mjtNum offset[3];
      mju_sub3(offset,d->geom_xpos+3*pads[i],d->site_xpos+3*center);
      const double pad=mju_dot3(offset,d->xaxis+3*slides[i]);
      const double deflection=pad-.00156-slide;
      std::cout<<"Blade "<<i<<" load "<<force*1000<<" mN, deflection "<<deflection*1e6<<" um\n";
      if (!(std::abs(slide-force/51)<1e-7 && std::abs(deflection-force/blades.beam.spring())<1e-7))
        throw std::runtime_error("Blade loading or recovery failed");
    }
  }
}

void test() {
  test_clearance();
  test_blade();
  test_shallow();
  if (insertion_fraction(0,.45)!=0 || insertion_fraction(.46,.45)!=1 ||
      std::abs(insertion_fraction(.2275,.45)-.5)>1e-10)
    throw std::runtime_error("Bad insertion profile");
  Result a{{"A","hook","lift","nominal",96,50e-6}};
  auto straight=a.run;
  straight.mode="vertical";
  Stroke roll{a.run,.007065},vertical{straight,.007065};
  if (roll(.18)!=vertical(.18) || roll(.21)[0]<=vertical(.21)[0] || roll(.21)[2]!=vertical(.21)[2])
    throw std::runtime_error("Unmatched vertical control");
  for (int k=0;k<700;++k) roll.update(.18+k*a.run.dt,{});
  if (!(roll.turn.trim>0 && roll.turn.trim<=Roll::limit)) throw std::runtime_error("Unbounded roll");
  a.tip=.002; a.heel=.004; a.radial=.004; a.vertical=-.004; a.valid=1; a.peak=.006;
  auto b=a;
  std::swap(b.tip,b.heel);
  if (comparison(a,b)<.9 || comparison(a,a)!=0) throw std::runtime_error("Lost separate loads");
  a.lift=a.held=.001;
  a.retained=99.95;
  if (a.outcome()!="temporary") throw std::runtime_error("Accepted lost hold");
  a.retained=100;
  if (a.outcome()!="retained") throw std::runtime_error("Rejected complete hold");
  a.slip=.0001001;
  if (a.outcome()=="retained") throw std::runtime_error("Accepted slip");
  a.slip=0;
  auto clip=a;
  clip.run.experiment="clasp";
  clip.radial=0;
  clip.mean_up=.005;
  if (comparison(clip,clip)!=0) throw std::runtime_error("Opposed pads failed to cancel");
  b=clip;
  b.held=.0008;
  if (comparison(b,clip)<.19) throw std::runtime_error("Ignored held lift");
  a.valid=0;
  if (a.outcome()=="retained") throw std::runtime_error("Accepted invalid hold");
  a.strikes=1;
  if (a.outcome()!="strike") throw std::runtime_error("Accepted plate strike");
  clip.run.experiment="tolerance";
  clip.loss=210;
  if (clip.outcome()=="retained") throw std::runtime_error("Accepted regrip");
  if (blade_case("margin",16,"outward",96,50e-6) || !blade_case("bend",9,"nominal",96,12.5e-6))
    throw std::runtime_error("Accepted wrong refinement");
}
}  // namespace

int main(int argc,char** argv) try {
  if (argc==2 && std::string_view(argv[1])=="--test") { test(); return 0; }
  if (argc==3 && std::string_view(argv[1])=="--bench") { bench(argv[2]); return 0; }
  if (argc==3 && std::string_view(argv[1])=="--review") { review(argv[2]); return 0; }
  if (argc!=7 && argc!=8)
    throw std::runtime_error("Usage: oring_extraction scene output plate tool experiment case [frames]");
  const fs::path dir=argv[2];
  Trial trial{argv[3],argv[4],argv[5],argv[6],0,0};
  const auto& mode=trial.mode;
  if ((trial.plate!="A" && trial.plate!="B") || (!trial.hook() && trial.tool!="probe") ||
      (trial.experiment=="replay" && trial.hook()) || (trial.clip() && !trial.hook()) ||
      (!trial.lift() && ((trial.experiment!="flank" && !trial.clip()) || !trial.hook())) ||
      (!trial.blades() && mode!="nominal" && mode!="half" && mode!="clear" && mode!="smooth" &&
       !(trial.lift() && (mode=="inward" || mode=="outward" || (trial.clip()?mode=="shallow":trial.hook() && mode=="vertical")))))
    throw std::runtime_error("Invalid development case");
  char error[2048]{};
  std::unique_ptr<mjModel,decltype(&mj_deleteModel)> model(
      mj_loadXML(argv[1],nullptr,error,sizeof(error)),mj_deleteModel);
  auto* m=model.get();
  if (!m || *error) throw std::runtime_error(*error ? error : "Station not loaded");
  const int floor=mj_name2id(m,mjOBJ_GEOM,"groove_floor");
  if (floor<0 || m->nflex!=1 || m->nu!=14 || m->flex_vertnum[0]!=m->flex_edgenum[0])
    throw std::runtime_error("Unexpected station");
  trial.nodes=m->flex_vertnum[0];
  trial.dt=m->opt.timestep;
  const double center=m->geom_pos[3*floor+2]+m->geom_size[3*floor+2]+section;
  if (std::abs(center+section-(trial.plate=="A"?.00883:.00833))>1e-9 ||
      std::abs(m->flex_radius[0]-section)>1e-10 || (trial.nodes!=96 && trial.nodes!=192) ||
      (trial.dt!=50e-6 && trial.dt!=25e-6 &&
       !(trial.blades() && (trial.dt==12.5e-6 || trial.dt==6.25e-6))))
    throw std::runtime_error("Wrong fixture");
  if (trial.shallow() && !shallow_case(trial.experiment,mode,trial.nodes,trial.dt))
    throw std::runtime_error("Invalid shallow trial");
  Blades blades(m,trial.blades()?setting(mode):Setting{.young=0});
  Pads pads(m,trial.hook(),mode=="smooth",trial.clip());
  std::unique_ptr<mjData,decltype(&mj_deleteData)> d(mj_makeData(m),mj_deleteData);
  if (!d) throw std::runtime_error("No state");
  const bool record=argc==8;
  const fs::path frames=record?argv[7]:"";
  std::unique_ptr<oring::ContactViews> views;
  if (record) {
    if (mode!=recorded_case(trial.experiment) || trial.nodes!=96 || trial.dt!=50e-6 ||
        !fs::create_directory(frames))
      throw std::runtime_error("Record the reference stroke first");
    views=std::make_unique<oring::ContactViews>(m);
  }
  const auto sample=simulate(m,d.get(),pads,blades,trial,center,views.get(),frames);
  const auto csv=dir/"validation.csv";
  if (record) {
    if (fs::exists(csv) || simulate(m,d.get(),pads,blades,trial,center,nullptr,frames)!=sample)
      throw std::runtime_error("Replay changed after reset");
    if (!(std::ofstream(dir/"trajectory.csv")<<sample.trace) ||
        !(std::ofstream(csv)<<columns(trial.blades(),trial.shallow())<<'\n'))
      throw std::runtime_error("Trace write failed");
  }
  if (!fs::exists(csv) || !(std::ofstream(csv,std::ios::app)<<sample.row))
    throw std::runtime_error("Trial write failed");
  return 0;
} catch (const std::exception& e) {
  std::cerr<<"Side contact failed: "<<e.what()<<'\n';
  return 2;
}
