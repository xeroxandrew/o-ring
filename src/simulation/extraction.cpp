// Load the outside flank using the assembled YAM. Measure the two pads
// independently, then attempt a vertical lift only after flank validation.
#include "../physics/extraction.h"
#include "../robotics/contact.h"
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
  bool lift() const { return experiment=="lift"; }
  bool clear() const { return mode=="clear"; }
  double duration() const { return lift() ? .4 : .26; }
};

// A spherical pad meets the unloaded torus at a specified bearing. Align
// the hook chord tangentially with the two pad centres at equal radii.
struct Stroke {
  const Trial& run;
  double center, correction=0, rate=0, stamp=0;
  std::array<double,3> operator()(double t) const {
    const double half=run.hook() ? .001 : 0.;
    const double offset=run.mode=="inward" ? -50e-6 : run.mode=="outward" ? 50e-6 : 0.;
    const double sine=std::sin(61*std::numbers::pi/180)+offset/(section+pad);
    const double rise=run.lift() ? ramp(t,.18,.30) : 0.;
    const double release=run.lift() ? rise : ramp(t,.18,.245);
    // Approach vertically so the shaft stays in the annulus on plate B.
    const double gap=std::lerp(.00035,run.clear() ? .00015 : .000002,ramp(t,.005,.065));
    // Extrapolate over the servo's centred difference stencil. Without
    // velocity feedforward the small corrections stick in joint friction.
    const double distance=section+pad-(correction+rate*(t-stamp))*(1-release);
    const double r=radius+distance*sine;
    const double x=-std::sqrt(r*r-half*half);
    return {x,-half,
            center+distance*std::sqrt(1-sine*sine)-pad+gap+(run.lift()?.0015:.00035)*release};
  }

  void update(double time,double force) {
    if (run.clear() || time<.065 || time>=.18) { rate=0; return; }
    // Integrate measured force error into a bounded tip displacement. Use
    // only the combined reading, never the mesh or individual pad balance.
    const double speed=std::clamp(.14*(press*ramp(time,.065,.095)-force),-.0009,.0009);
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
  int valid=0;

  std::string row() const {
    std::ostringstream s;
    s<<std::setprecision(17)<<run.plate<<','<<run.tool<<','<<run.experiment<<','<<run.mode
     <<','<<run.nodes<<','<<run.dt<<','<<tip<<','<<heel<<','<<radial<<','<<vertical
     <<','<<peak<<','<<overlap<<','<<tracking<<','<<strikes<<','<<missed<<','<<lift
     <<','<<held<<','<<retained<<','<<slip<<','<<valid<<'\n';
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
    "overlap_m,tracking_m,plate_steps,missed_steps,peak_lift_m,held_lift_m,retained_ms,slip_m,valid";

struct Sample {
  std::string row,trace;
  bool operator==(const Sample&) const = default;
};

Sample simulate(const mjModel* m,mjData* d,Pads& pads,const Trial& run,double center,
                oring::ContactViews* views,const fs::path& frames) {
  mj_resetData(m,d);
  Stroke path{run,center};
  oring::ContactDrive arm(m,d,center+section,90,run.clear(),std::ref(path));
  if (run.hook()) {
    const int heel=mj_name2id(m,mjOBJ_GEOM,"left_heel");
    const auto* p=d->geom_xpos+3*heel;
    const auto q=arm.point(d);
    if (std::abs(std::hypot(p[0],p[1])-std::hypot(q[0],q[1]))>1e-7 ||
        std::abs(p[2]-pad-q[2])>1e-7)
      throw std::runtime_error("Hook alignment error in um: "+
            std::to_string((std::hypot(p[0],p[1])-std::hypot(q[0],q[1]))*1e6));
  }
  const int anchor=run.nodes/2;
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
    if (!run.lift() && k>=ticks(.25) && f.normal()>loaded) late=true;
    double height=-1;
    for (int i=0;i<run.nodes;++i) {
      const double h=d->flexvert_xpos[3*i+2]-center;
      const double stretch=d->flexedge_length[i]/m->flexedge_length0[i]-1;
      if (!std::isfinite(stretch+h)) throw std::runtime_error("Invalid rod state");
      strain=std::max(strain,std::abs(stretch));
      // Follow the original material within 30 degrees of -X.
      if (std::abs(i-anchor)*12<=run.nodes) height=std::max(height,h);
    }
    if (run.lift() && k>=ticks(.18) && f.normal()>loaded) r.lift=std::max(r.lift,height);
    if (run.lift() && k>=ticks(.30)) {
      if (k==ticks(.30)) { r.held=height; at_hold=height-z; }
      r.held=std::min(r.held,height);
      r.slip=std::max(r.slip,at_hold-(height-z));
      if (height>=retention && f.normal()>loaded) {
        ++continuous;
        r.retained=std::max(r.retained,(continuous-1)*run.dt*1000);
      } else continuous=0;
    }
    if (k%ticks(.001)==0)
      trace<<t<<','<<f.tip<<','<<f.heel<<','<<f.radial<<','<<f.vertical<<','<<z<<','<<height
           <<','<<f.overlap<<'\n';
    if (views && k<steps && k%ticks(.01)==0) {
      const char* phase=t<.065?"ALIGN":t<.18?"PRESS":!run.lift()?"RELEASE":t<.30?"LIFT":"HOLD";
      views->save_extraction(m,d,frames/(std::to_string(k/ticks(.01))+".ppm"),
          run.plate,run.tool,run.experiment,phase,t,f.tip,f.heel,height,f.overlap);
    }
    path.update(t,f.normal());
  }
  const int count=ticks(.18)-ticks(.15);
  for (auto* x:{&r.tip,&r.heel,&r.radial,&r.vertical}) *x/=count;
  const double normal=r.tip+r.heel;
  const bool engaged=!r.missed && r.tip>.0005 && (!run.hook() || r.heel>.0005)
      && r.radial>.45*normal && r.vertical<-.35*normal && std::abs(normal/press-1)<.10;
  r.valid=(run.clear()?r.peak<=loaded:engaged) && !late && !other && !r.strikes &&
          r.overlap<5e-6 && strain<.05 && r.tracking<.00015;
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
  check(a.radial,b.radial);
  check(a.vertical,b.vertical);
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
          >>r.retained>>r.slip>>r.valid) || fields>>extra || i>=modes.size() || c.mode!=modes[i] ||
        c.nodes!=(i==1?192:96) || c.dt!=(i==2?25e-6:50e-6) || (r.valid!=0 && r.valid!=1) ||
        (i && (c.plate!=rows[0].run.plate || c.tool!=rows[0].run.tool ||
               c.experiment!=rows[0].run.experiment)))
      throw std::runtime_error("Inconsistent trial");
    rows.push_back(r);
    passed=passed && r.valid==1;
  }
  if (in.bad() || rows.empty() || rows.size()!=(rows[0].run.lift()?8:6))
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
  Result a{{"A","hook","lift","nominal",96,50e-6}};
  a.tip=.002; a.heel=.004; a.radial=.004; a.vertical=-.004; a.valid=1; a.peak=.006;
  auto b=a;
  std::swap(b.tip,b.heel);
  if (comparison(a,b)<.9 || comparison(a,a)!=0) throw std::runtime_error("Lost separate loads");
  a.lift=a.held=.001;
  a.retained=99.95;
  if (a.outcome()!="temporary") throw std::runtime_error("Accepted lost hold");
  a.retained=100;
  if (a.outcome()!="retained") throw std::runtime_error("Rejected complete hold");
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
      (!trial.lift() && (trial.experiment!="flank" || !trial.hook())) ||
      (mode!="nominal" && mode!="half" && mode!="clear" && mode!="smooth" &&
       !(trial.lift() && (mode=="inward" || mode=="outward"))))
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
  Pads pads(m,trial.hook(),mode=="smooth");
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
