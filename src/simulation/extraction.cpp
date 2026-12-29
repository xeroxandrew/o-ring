// Load the outside flank using the assembled YAM. Measure the two pads
// independently, then compare the roll and vertical retreat.
#include "../physics/clearance.h"
#include "../physics/extraction.h"
#include "../robotics/contact.h"
#include "../robotics/roll.h"
#include "../rendering/contact.h"
#include <iostream>
#include <memory>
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
  bool clip() const { return experiment=="seat" || experiment=="clasp"; }
  bool lift() const { return experiment=="clasp" || experiment=="lift" || experiment=="replay"; }
  bool roll() const { return !clip() && lift() && hook() && mode!="vertical"; }
  double pitch() const { return !hook() && experiment=="lift" ? 83 : 79; }
  bool clear() const { return mode=="clear"; }
  double duration() const { return lift() ? .4 : .26; }
};

// A spherical pad meets the unloaded torus at a specified bearing.
struct Stroke {
  const Trial& run;
  double center, correction=0, rate=0, stamp=0;
  Roll turn{};
  std::array<double,3> operator()(double t) const {
    const double half=run.hook() ? .001 : 0.;
    const double offset=run.mode=="inward" ? -50e-6 : run.mode=="outward" ? 50e-6 : 0.;
    if (run.clip()) {
      // Move only the wrist. Both opposing pads slide on passive springs.
      const double depth=run.mode=="shallow"?.00106:.00132;
      const double insertion=run.clear()?0:depth*ramp(t,.005,.15);
      const double travel=run.lift()?.0015*ramp(t,.18,.30):0.;
      return {-radius-offset,0,center+.00106-.00007-insertion+travel};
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

  std::string row() const {
    std::ostringstream s;
    s<<std::setprecision(17)<<run.plate<<','<<run.tool<<','<<run.experiment<<','<<run.mode
     <<','<<run.nodes<<','<<run.dt<<','<<tip<<','<<heel<<','<<radial<<','<<vertical
     <<','<<peak<<','<<overlap<<','<<tracking<<','<<strikes<<','<<missed<<','<<lift
     <<','<<held<<','<<retained<<','<<slip<<','<<cap<<','<<shaft<<','<<hit<<','<<pair
     <<','<<reaction<<','<<loss<<','<<last<<','<<peak_up<<','<<mean_up<<','<<peak_radial
     <<','<<faults<<','<<valid<<'\n';
    return s.str();
  }
  std::string outcome() const {
    if (strikes) return "strike";
    if (run.lift() && peak<=loaded) return "miss";
    if (!valid) return "invalid";
    if (!run.lift()) return "validated";
    if (retained>=100-1e-8 && held>=retention && slip<=.0001) return "retained";
    return lift>=.00005 ? "temporary" : "slip";
  }
};
constexpr auto columns="plate,tool,experiment,case,nodes,dt_s,tip_n,heel_n,radial_n,vertical_n,peak_n,"
    "overlap_m,tracking_m,plate_steps,missed_steps,peak_lift_m,held_lift_m,retained_ms,slip_m,"
    "tip_gap_m,shaft_gap_m,rigid_time_s,rigid_pair,reaction_n,first_loss_ms,last_load_ms,"
    "peak_up_n,mean_up_n,peak_radial_n,faults,valid";

struct Sample {
  std::string row,trace;
  bool operator==(const Sample&) const = default;
};

Sample simulate(const mjModel* m,mjData* d,Pads& pads,const Trial& run,double center,
                oring::ContactViews* views,const fs::path& frames) {
  mj_resetData(m,d);
  Stroke path{run,center};
  Clearance clearance(m);
  oring::ContactDrive arm(m,d,center+section,run.pitch(),run.clear(),std::ref(path));
  if (run.clip()) {
    const auto q=arm.point(d);
    for (int sign:{-1,1}) {
      const int geom=mj_name2id(m,mjOBJ_GEOM,sign<0?"left_terminal":"left_heel");
      const auto* p=d->geom_xpos+3*geom;
      if (std::hypot(p[0]-q[0]-sign*.00156,p[1]-q[1],p[2]-q[2]-.00007)>1e-7)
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
    if (k>=ticks(.15) && k<ticks(.18)) {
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
      if (!run.lift() && !run.clear() && k>=ticks(.18)) late|=std::min(f.tip,f.heel)<=loaded;
    } else if (!run.lift() && k>=ticks(.25)) late|=f.normal()>loaded;
    double height=-1;
    for (int i=0;i<run.nodes;++i) {
      const double h=d->flexvert_xpos[3*i+2]-center;
      const double stretch=d->flexedge_length[i]/m->flexedge_length0[i]-1;
      if (!std::isfinite(stretch+h)) throw std::runtime_error("Invalid rod state");
      strain=std::max(strain,std::abs(stretch));
      // Follow the original material within 30 degrees of -X.
      if (std::abs(i-anchor)*12<=run.nodes) height=std::max(height,h);
    }
    if (run.clip() && k<=ticks(.18) && height>=retention) r.faults|=2;
    const bool carrying=(run.clip()?std::min(f.tip,f.heel):f.normal())>loaded;
    if (run.lift() && k>=ticks(.18)) {
      if (carrying) {
        r.last=t*1000;
        r.lift=std::max(r.lift,height);
      } else if (r.loss<0 && (r.last>=0 || !run.clear())) r.loss=t*1000;
      r.peak_radial=std::max(r.peak_radial,std::abs(f.radial));
      if (k<ticks(.30)) {
        r.peak_up=k==ticks(.18) ? f.vertical : std::max(r.peak_up,f.vertical);
        r.mean_up+=f.vertical;
      }
    }
    if (run.lift() && k>=ticks(.30)) {
      if (k==ticks(.30)) { r.held=height; at_hold=height-z; }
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
    if (views && k<steps && k%ticks(.01)==0) {
      const char* phase=t<.065?"ALIGN":t<.18?"PRESS":!run.lift()?"RELEASE":t<.30?"LIFT":"HOLD";
      if (run.clip() && (!run.lift() || t<.18)) phase=t<.15?"INSERT":"SEAT";
      views->save_extraction(m,d,frames/(std::to_string(k/ticks(.01))+".ppm"),
          run.plate,run.clip()?"clip":run.tool,run.experiment,phase,t,f.tip,f.heel,height,f.overlap);
    }
    path.update(t,f);
  }
  r.mean_up/=ticks(.30)-ticks(.18);
  r.cap=clearance.tip;
  r.shaft=clearance.shaft;
  r.hit=clearance.time;
  r.pair=clearance.pair;
  r.reaction=clearance.force;
  const int count=ticks(.18)-ticks(.15);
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
  r.valid=!r.faults;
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
  if (!std::getline(in,line) || line!=columns) throw std::runtime_error("Incorrect trial schema");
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
          >>r.peak_up>>r.mean_up >>r.peak_radial>>r.faults>>r.valid) || fields>>extra || i>modes.size() ||
        c.mode!=(i<modes.size()?modes[i]:c.clip()?"shallow":c.hook()?"vertical":"outward") ||
        c.nodes!=((i==1 || (i==8 && !c.hook()))?192:96) || c.dt!=(i==2?25e-6:50e-6) ||
        (r.valid!=0 && r.valid!=1) ||
        (i && (c.plate!=rows[0].run.plate || c.tool!=rows[0].run.tool ||
               c.experiment!=rows[0].run.experiment)))
      throw std::runtime_error("Inconsistent trial");
    rows.push_back(r);
    passed=passed && r.valid==1 && r.cap>0 && r.shaft>0 && !r.strikes && r.hit<0;
  }
  if (in.bad() || rows.empty() || rows.size()!=(rows[0].run.lift()?9:6))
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
  emit("mesh",base,rows[1]);
  emit("time",base,rows[2]);
  emit("phase",rows[3],base);
  out<<",\"passed\":"<<passed<<",\"outcome\":\""<<base.outcome()<<"\"}\n";
}

void test() {
  test_clearance();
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
}
}  // namespace

int main(int argc,char** argv) try {
  if (argc==2 && std::string_view(argv[1])=="--test") { test(); return 0; }
  if (argc==3 && std::string_view(argv[1])=="--review") { review(argv[2]); return 0; }
  if (argc!=7 && argc!=8)
    throw std::runtime_error("Usage: oring_extraction scene output plate tool experiment case [frames]");
  const fs::path dir=argv[2];
  Trial trial{argv[3],argv[4],argv[5],argv[6],0,0};
  const auto& mode=trial.mode;
  if ((trial.plate!="A" && trial.plate!="B") || (!trial.hook() && trial.tool!="probe") ||
      (trial.experiment=="replay" && trial.hook()) || (trial.clip() && !trial.hook()) ||
      (!trial.lift() && ((trial.experiment!="flank" && !trial.clip()) || !trial.hook())) ||
      (mode!="nominal" && mode!="half" && mode!="clear" && mode!="smooth" &&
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
      (trial.dt!=50e-6 && trial.dt!=25e-6)) throw std::runtime_error("Wrong fixture");
  Pads pads(m,trial.hook(),mode=="smooth",trial.clip());
  std::unique_ptr<mjData,decltype(&mj_deleteData)> d(mj_makeData(m),mj_deleteData);
  if (!d) throw std::runtime_error("No state");
  const bool record=argc==8;
  const fs::path frames=record?argv[7]:"";
  std::unique_ptr<oring::ContactViews> views;
  if (record) {
    if (mode!="nominal" || trial.nodes!=96 || trial.dt!=50e-6 || !fs::create_directory(frames))
      throw std::runtime_error("Record the reference stroke first");
    views=std::make_unique<oring::ContactViews>(m);
  }
  const auto sample=simulate(m,d.get(),pads,trial,center,views.get(),frames);
  const auto csv=dir/"validation.csv";
  if (record) {
    if (fs::exists(csv) || simulate(m,d.get(),pads,trial,center,nullptr,frames)!=sample)
      throw std::runtime_error("Replay changed after reset");
    if (!(std::ofstream(dir/"trajectory.csv")<<sample.trace) || !(std::ofstream(csv)<<columns<<'\n'))
      throw std::runtime_error("Trace write failed");
  }
  if (!fs::exists(csv) || !(std::ofstream(csv,std::ios::app)<<sample.row))
    throw std::runtime_error("Trial write failed");
  return 0;
} catch (const std::exception& e) {
  std::cerr<<"Side contact failed: "<<e.what()<<'\n';
  return 2;
}
