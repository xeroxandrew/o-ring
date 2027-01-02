#pragma once
#include "tray.h"

namespace oring::deposit {
using namespace capture;
constexpr double weight=.00981, base_tau_us=13;
constexpr auto header="plate,tool,experiment,case,nodes,dt_s,landing_dt_s,base_tau_us,arrived,"
    "release_ms,impact_ms,impact_m_s,tray_overlap_m,overlap_m,inside_m,below_m,speed_m_s,"
    "support_n,withdraw_m,clearance_m,initial_hits,final_hits,empty,regrip,settled,withdrawn,"
    "tracking_m,strain,unloaded_ms,reload_n,reload_ms,other_geom,faults,valid,outcome";
constexpr auto trace_header="time_s,left_outer_n,left_inner_n,right_outer_n,right_inner_n,"
    "bottom_m,top_m,tray_up_n,speed_m_s,left_z_m,right_z_m,inside_m,groove_hits,overlap_m\n";

inline double landing_step(const Trial& t) { return t.dt/4; }

inline int configure(mjModel* m,const Trial& t) {
  const int g=mj_name2id(m,mjOBJ_GEOM,"tray_base");
  const double tau=base_tau_us*1e-6;
  if (g<0 || m->geom_type[g]!=mjGEOM_BOX || tau<2*landing_step(t))
    throw std::runtime_error("Missing tray or underresolved impact");
  // Only the landing surface gets the short response. Require both
  // clips to unload before the first tray reaction.
  m->geom_priority[g]=1;
  m->geom_solref[mjNREF*g]=tau;
  m->geom_solref[mjNREF*g+1]=1;
  mju_copy(m->geom_solimp+mjNIMP*g,m->flex_solimp,mjNIMP);
  mju_copy3(m->geom_friction+3*g,m->flex_friction);
  return g;
}

struct Motion {
  double top=-1,speed=0,vz=0;
  // Sample before step2 so velocities and contact positions refer to
  // the same instant, including on the first step of impact.
  void read(const mjModel* m,const mjData* d) {
    double square=0,mass=0;
    for (int i=0;i<m->flex_vertnum[0];++i) {
      const int b=m->flex_vertbodyid[i];
      if (m->body_dofnum[b]!=3) throw std::runtime_error("Expected translating ring nodes");
      const auto* v=d->qvel+m->body_dofadr[b];
      square=std::max(square,mju_dot3(v,v));
      vz+=m->body_mass[b]*v[2];
      mass+=m->body_mass[b];
      top=std::max(top,d->flexvert_xpos[3*i+2]+section);
    }
    if (std::abs(mass-.001)>1e-10 || !std::isfinite(vz+square+top))
      throw std::runtime_error("Invalid landing state");
    vz/=mass;
    speed=std::sqrt(square);
  }
};

struct Reaction {
  double up=0,overlap=0;
  void read(const mjModel* m,const mjData* d,int base) {
    for (int i=0;i<d->ncon;++i) {
      const auto& c=d->contact[i];
      if (c.efc_address<0) continue;
      const int side=c.flex[0]==0?0:c.flex[1]==0?1:-1;
      if (side<0 || c.geom[1-side]!=base) continue;
      mjtNum f[6]{},world[3]{};
      mj_contactForce(m,d,i,f);
      mju_mulMatTVec3(world,c.frame,f);
      up+=side?world[2]:-world[2];
      overlap=std::max(overlap,-c.dist);
    }
    if (!std::isfinite(up) || up < -1e-8) throw std::runtime_error("Invalid tray support");
  }
};

// Virtual vertical probes sample the annular channel, independent of
// pad state and tray contact. A second conservative test encloses each
// complete capsule, including parts between adjacent probes.
struct Inspection {
  int hits=0;
  bool clear=true;
  Inspection(const mjtNum* p,int n,double floor,double center_x=0) {
    static const auto probes=[] {
      std::array<std::array<double,2>,128> a{};
      for (int i=0;i<128;++i) {
        const double angle=2*std::numbers::pi*i/128;
        a[i]={radius*std::cos(angle),radius*std::sin(angle)};
      }
      return a;
    }();
    std::array<bool,128> blocked{};
    for (int i=0;i<n;++i) {
      const auto* a=p+3*i;
      const auto* b=p+3*((i+1)%n);
      const double low=std::min(a[2],b[2]),high=std::max(a[2],b[2]);
      if (low-section>.008 || high+section<floor) continue;
      const double x=b[0]-a[0],y=b[1]-a[1],rr=x*x+y*y;
      const auto project=[&](double u,double v){
        return rr>0?std::clamp((x*(u-a[0])+y*(v-a[1]))/rr,0.,1.):0.;
      };
      const double s=project(center_x,0);
      if (std::hypot(a[0]-center_x+s*x,a[1]+s*y)>.01626+section ||
          std::max(std::hypot(a[0]-center_x,a[1]),std::hypot(b[0]-center_x,b[1]))<.01225-section) continue;
      clear=false;
      for (int j=0;j<128;++j) {
        if (blocked[j]) continue;
        const double u=probes[j][0]+center_x,v=probes[j][1];
        const double t=project(u,v);
        // For a sloping edge, the nearest point can be at a probe end.
        const double dz=b[2]-a[2],z=a[2]+t*dz;
        const double h=std::clamp(z,floor,.008);
        const double u3=rr+dz*dz;
        const double q=u3>0?std::clamp(((u-a[0])*x+(v-a[1])*y+(h-a[2])*dz)/u3,0.,1.):0.;
        const double dx=a[0]+q*x-u,dy=a[1]+q*y-v,dh=a[2]+q*dz-h;
        if (dx*dx+dy*dy+dh*dh<=section*section) { blocked[j]=true; ++hits; }
      }
    }
  }
};

struct Drop {
  double unloaded=-1,reload=0,reload_ms=-1;
  double release=-1,impact=-1,down=0,overlap=0,inside=1,below=1,speed=0;
  double support=0,withdraw=1,clearance=1;
  int initial=-1,last=-1;
  bool arrived=false,empty=true,regrip=false;

  bool settled() const {
    return release>=open_at*1000 && impact>release && down>0 && !regrip && inside>=.002 &&
           below>=.002 && speed<=.005 && std::abs(support-weight)<=.05*weight;
  }
  bool withdrawn() const { return withdraw>=.010 && clearance>=.010; }
  std::string outcome(int faults) const {
    if (faults || !arrived) return "invalid";
    if (release<0) return "held";
    if (regrip || impact<0 || inside<.002) return "lost";
    if (!settled()) return "moving";
    if (!empty || initial!=128 || last!=0) return "occupied";
    if (!withdrawn()) return "blocked";
    return "deposited";
  }
};

struct Check : Drop {
  double left=0,right=0;
  int samples=0;

  void sample(double t,const Load& l,const Load& r,const tray::Position& p,const Motion& v,
              const Reaction& f,double rim,double lz,double rz,const Inspection& scan) {
    if (t==0) initial=scan.hits;
    last=scan.hits;
    overlap=std::max(overlap,f.overlap);
    if (f.up>loaded && impact<0) { impact=t*1000; down=-v.vz; }
    if (t<stop-1e-9) return;
    if (std::abs(t-open_at)<1e-9) { left=lz; right=rz; }
    inside=std::min(inside,p.inside);
    // A damped contact can briefly carry zero force while surfaces
    // still overlap. Record the entire transient, including any return
    // of load before separation. Reject even unloaded contact after it.
    const double force=std::max({l.tip,l.heel,r.tip,r.heel});
    const double depth=std::max({l.tip_overlap,l.heel_overlap,r.tip_overlap,r.heel_overlap});
    if (force<=loaded && unloaded<0) unloaded=t*1000;
    if (unloaded>=0 && force>loaded && force>reload) { reload=force; reload_ms=t*1000; }
    if (force<=loaded && depth<=0) {
      if (release<0) release=t*1000;
    } else if (release>=0) regrip=true;
    if (t<inspect-1e-9) return;
    ++samples;
    empty&=scan.clear && !scan.hits;
    below=std::min(below,rim-v.top);
    speed=std::max(speed,v.speed);
    support+=f.up;
    withdraw=std::min({withdraw,lz-left,rz-right});
    clearance=std::min(clearance,std::min(lz,rz)-v.top);
  }

  std::string row(const Result& r,const tray::Carry& carry) {
    const auto& c=r.run;
    if (samples!=1+std::lround((finish-inspect)/landing_step(c)))
      throw std::runtime_error("Incomplete deposit inspection");
    support/=samples;
    std::ostringstream o;
    o<<std::setprecision(17)<<c.plate<<",hook,"<<c.experiment<<','<<c.mode<<','<<c.nodes<<','
     <<c.dt<<','<<landing_step(c)<<','<<base_tau_us<<','<<arrived<<','<<release<<','<<impact
     <<','<<down<<','<<overlap<<','<<r.overlap<<','<<inside<<','<<below<<','<<speed<<','
     <<support<<','<<withdraw<<','<<clearance<<','<<initial<<','<<last<<','<<empty<<','
     <<regrip<<','<<settled()<<','<<withdrawn()<<','<<r.tracking<<','<<r.strain<<','
     <<unloaded<<','<<reload<<','<<reload_ms<<','<<carry.other<<','<<r.faults<<','
     <<(!r.faults)<<','<<outcome(r.faults)<<'\n';
    return o.str();
  }
};

inline std::set<peel::Key> cases(const std::string& experiment) {
  if (experiment=="deposittime") {
    auto keys=tray::cases("traytime");
    // Repeat both meshes that showed contact one step after separation.
    keys.emplace("edge",192,12.5e-6);
    keys.emplace("edge_half",96,12.5e-6);
    return keys;
  }
  std::set<peel::Key> keys;
  if (experiment=="depositmesh") keys=tray::cases("traymesh");
  else if (experiment!="deposit") throw std::runtime_error("Unknown deposit experiment");
  for (auto name:{"nominal","limit","edge","inward","closed","stay"})
    keys.emplace(name,96,report_step);
  return keys;
}

inline double change(const Drop& a,const Drop& b) {
  if (a.outcome(0)!="deposited" || b.outcome(0)!="deposited") return INFINITY;
  return std::max({std::abs(a.release-b.release)/(1000*opening_ramp),
      std::abs((a.impact-a.release)/(b.impact-b.release)-1),std::abs(a.down/b.down-1),
      std::abs(a.inside/b.inside-1),std::abs(a.below/b.below-1),
      std::abs(a.withdraw/b.withdraw-1),std::abs(a.clearance/b.clearance-1),
      std::abs(a.speed-b.speed)/.005,std::abs(a.support-b.support)/weight});
}

inline void review(std::istream& in,const std::filesystem::path& dir) {
  struct Row { Trial run; Drop drop; };
  std::vector<Row> rows;
  std::set<peel::Key> pending;
  bool passed=true,qualified=true;
  std::string line,filmed;
  while (std::getline(in,line)) {
    std::replace(line.begin(),line.end(),',',' ');
    std::istringstream is(line);
    Row row{};
    auto& [t,c]=row;
    std::string tool,other,result,extra;
    double step,tau,peak,tracking,strain;
    int faults;
    bool settled,withdrawn,valid;
    if (!(is>>t.plate>>tool>>t.experiment>>t.mode>>t.nodes>>t.dt>>step>>tau>>c.arrived>>c.release
          >>c.impact>>c.down>>c.overlap>>peak>>c.inside>>c.below>>c.speed>>c.support>>c.withdraw
          >>c.clearance>>c.initial>>c.last>>c.empty>>c.regrip>>settled>>withdrawn>>tracking
          >>strain>>c.unloaded>>c.reload>>c.reload_ms>>other>>faults>>valid>>result) ||
        is>>extra || tool!="hook" || (c.release>=0 && (c.unloaded<0 || c.release<c.unloaded)) ||
        (c.reload>0 && (c.reload_ms<c.unloaded || c.unloaded<0)) ||
        (!c.regrip && c.reload_ms>=0 && c.release>=0 && c.reload_ms>=c.release) ||
        (t.plate!="A" && t.plate!="B") || step!=landing_step(t) || tau!=base_tau_us ||
        valid!=!faults || settled!=c.settled() || withdrawn!=c.withdrawn() ||
        result!=c.outcome(faults) || c.overlap>peak || c.overlap<0 || c.initial!=128 ||
        c.last<0 || c.last>128 || (c.empty && c.last) || ((other!="none")!=bool(faults&2)) ||
        (valid && (!c.arrived || peak>=5e-6 || tracking>=.00015 || strain>=.05)))
      throw std::runtime_error("Invalid deposit measurement");
    if (rows.empty()) {
      if (!t.film()) throw std::runtime_error("Wrong deposit recording");
      filmed=result;
      pending=cases(t.experiment);
    } else if (t.plate!=rows.front().run.plate || t.experiment!=rows.front().run.experiment)
      throw std::runtime_error("Mixed deposit cases");
    if (!pending.erase({t.mode,t.nodes,t.dt})) throw std::runtime_error("Unexpected deposit case");
    passed&=valid;
    if (t.mode=="closed") qualified&=result=="held" && c.impact<0 && !withdrawn && c.empty;
    else if (t.mode=="stay") qualified&=result=="blocked" && settled && c.empty;
    else qualified&=result=="deposited";
    rows.push_back(row);
  }
  if (rows.empty() || !pending.empty()) throw std::runtime_error("Incomplete deposit sweep");
  double worst=0;
  for (const auto& [t,c]:rows) {
    if (t.nodes==96 && !t.half() && t.dt==report_step) continue;
    auto mode=t.mode=="half"?"nominal":t.mode.substr(0,t.mode.find("_half"));
    auto compare=[&](double dt){
      for (const auto& [x,y]:rows)
        if (x.mode==mode && x.nodes==96 && x.dt==dt) return change(y,c);
      throw std::runtime_error("Missing deposit reference");
    };
    // Hold the step fixed for mesh comparisons, including the two
    // outward release checks at 12.5 us. Otherwise vary only the step.
    worst=std::max(worst,compare(t.half() || t.nodes!=96?t.dt:report_step));
    if (t.dt==6.25e-6) worst=std::max(worst,compare(12.5e-6));
  }
  const auto& run=rows.front().run;
  std::ofstream out(dir/"summary.json");
  out.exceptions(std::ios::failbit|std::ios::badbit);
  out<<std::boolalpha<<std::setprecision(17)<<"{\"plate\":\""<<run.plate
     <<"\",\"tool\":\"hook\",\"experiment\":\""<<run.experiment
     <<"\",\"duration_s\":"<<finish<<",\"hold_start_s\":"<<inspect<<",\"timestep_s\":"<<run.dt
     <<",\"steps\":"<<std::lround(open_at/run.dt)+std::lround((finish-open_at)/landing_step(run))
     <<",\"open_s\":"<<open_at
     <<",\"landing_dt_s\":"<<landing_step(run)
     <<",\"trace_step_s\":"<<tray::interval<<",\"mujoco_version\":\""<<mj_versionString()
     <<"\",\"replay_identical\":true,\"passed\":"<<passed
     <<",\"qualified\":"<<(passed && qualified && worst<.1)<<",\"outcome\":\""<<filmed
     <<"\",\"max_change\":";
  if (run.experiment!="deposit" && std::isfinite(worst)) out<<worst;
  else out<<"null";
  out<<",\"baseline_change\":null}\n";
  out.close();
}

inline void test() {
  Check check;
  Load contact;
  contact.tip_overlap=1e-8;
  const Inspection none(nullptr,0,.0053);
  auto observe=[&](double t) {
    check.sample(t,contact,Load{},tray::Position{},Motion{},Reaction{},.017,0,0,none);
  };
  observe(4.401);
  contact.tip=.0003;
  observe(4.402);
  contact={};
  observe(4.403);
  if (check.release<4402.9 || check.regrip || check.reload!=.0003 || check.unloaded>4401.1)
    throw std::runtime_error("Missed force transient");
  contact.heel_overlap=1e-9;
  observe(4.404);
  if (!check.regrip) throw std::runtime_error("Missed pad recontact");
  std::array<mjtNum,96*3> v{};
  for (int i=0;i<96;++i) {
    const double a=i*std::numbers::pi/48;
    v[3*i]=radius*std::cos(a);
    v[3*i+1]=radius*std::sin(a);
    v[3*i+2]=.0053+section;
  }
  const Inspection full(v.data(),96,.0053);
  for (int i=1;i<96;++i) v[3*i+2]+=.010;
  const Inspection partial(v.data(),96,.0053);
  v[2]+=.010;
  const Inspection high(v.data(),96,.0053);
  if (full.hits!=128 || full.clear || partial.hits==0 || partial.hits==128 || partial.clear ||
      high.hits || !high.clear) throw std::runtime_error("Groove probe failed");
  // A point just beyond the outermost probe moves into range only when
  // the plate moves toward it. Test the wider conservative bound too.
  const mjtNum near[]{radius+section+10e-6,0,.007},far[]{.01626+section+10e-6,0,.007};
  if (Inspection(near,1,.0053,-25e-6).hits || Inspection(near,1,.0053,25e-6).hits!=1 ||
      !Inspection(far,1,.0053,-25e-6).clear || Inspection(far,1,.0053,25e-6).clear)
    throw std::runtime_error("Misplaced groove probe or bound");
  const Trial t{"A","deposit","nominal",96,report_step};
  Script script{t,0};
  const Script baseline{{"A","tray","nominal",96,report_step},0};
  for (bool right:{false,true}) {
    if (script.opening(open_at,right)!=0 ||
        std::abs(script.opening(open_at+opening_ramp/2,right)-.00969)>1e-12 ||
        std::abs(script.opening(open_at+opening_ramp,right)-.01938)>1e-12)
      throw std::runtime_error("Incorrect opening ramp");
  }
  for (int k=0;k<=4100;++k) {
    const double time=k*.001;
    if (script.picker(time)!=baseline.picker(time) || script.receiver(time)!=baseline.receiver(time) ||
        script.opening(time,true)!=baseline.opening(time,true))
      throw std::runtime_error("Changed tray approach");
  }
  Drop a;
  a.arrived=a.empty=true;
  a.initial=128; a.last=0;
  a.release=4403; a.impact=4420; a.down=.16;
  a.below=a.inside=a.withdraw=a.clearance=.011;
  a.support=weight;
  if (a.outcome(0)!="deposited" || a.outcome(2)!="invalid" || change(a,a)!=0)
    throw std::runtime_error("Incorrect deposit");
  for (int fault=0;fault<9;++fault) {
    Drop b=a;
    if (fault==0) b.release=-1;
    if (fault==1) b.impact=-1;
    if (fault==2) b.regrip=true;
    if (fault==3) b.inside=.001;
    if (fault==4) b.withdraw=.009;
    if (fault==5) b.speed=.006;
    if (fault==6) b.empty=false;
    if (fault==7) b.support=0;
    if (fault==8) b.inside=.009;
    if (change(a,b)<.1 || (fault<8 && b.outcome(0)=="deposited"))
      throw std::runtime_error("Missed deposit fault");
  }
}
}  // namespace oring::deposit
