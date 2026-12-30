#pragma once
#include "peel.h"

namespace oring::tray {
using namespace capture;
static_assert(depart==peel::finish);
constexpr double interval=.001;
constexpr auto header="plate,tool,experiment,case,nodes,dt_s,shallow_um,radial_um,ratio,pad_n_m,"
    "pad_tau_us,target_x_m,target_y_m,peel_gap_m,peel_slip_m,travel_gap_m,rim_gap_m,inside_m,"
    "error_m,drift_m,left_slip_m,right_slip_m,left_up_n,right_up_n,left_gap_m,right_gap_m,"
    "overlap_m,tracking_m,strain,bend_m,speed_rad_s,first_loss_ms,peak_ms,peak_surface,"
    "rigid_pair,faults,valid,retained,arrived,outcome,other_geom,other_ms";
constexpr auto trace_header="time_s,left_outer_n,left_inner_n,right_outer_n,right_inner_n,"
    "center_x_m,center_y_m,bottom_m,rim_gap_m,inside_m,left_up_n,right_up_n,drift_m,overlap_m\n";

struct Position {
  double x=0,y=0,bottom=1,rim=1,inside=1;
};

struct Opening {
  double xmin=-1,xmax=1,ymin=-1,ymax=1,top=0;

  // Use the inside faces of the four fixed walls, not the footprint of
  // the base. Read world coordinates after forward kinematics at reset.
  static Opening from(const mjModel* m,const mjData* d) {
    const int base=mj_name2id(m,mjOBJ_GEOM,"tray_base");
    const int body=mj_name2id(m,mjOBJ_BODY,"collection");
    if (base<0 || body<=0 || m->geom_bodyid[base]!=body || m->body_weldid[body]!=0)
      throw std::runtime_error("Expected fixed collection tray");
    const auto* center=d->geom_xpos+3*base;
    Opening a;
    int walls=0;
    for (int i=0;i<m->ngeom;++i) {
      if (m->geom_bodyid[i]!=body || i==base) continue;
      const auto* p=d->geom_xpos+3*i;
      const auto* h=m->geom_size+3*i;
      const auto* r=d->geom_xmat+9*i;
      if (m->geom_type[i]!=mjGEOM_BOX || r[0]<.999999 || r[4]<.999999 || r[8]<.999999)
        throw std::runtime_error("Expected axis aligned tray walls");
      if (h[0]<h[1]) {
        if (p[0]<center[0]) a.xmin=p[0]+h[0];
        else a.xmax=p[0]-h[0];
      } else {
        if (p[1]<center[1]) a.ymin=p[1]+h[1];
        else a.ymax=p[1]-h[1];
      }
      ++walls;
      a.top=std::max(a.top,p[2]+h[2]);
    }
    if (walls!=4 || !(a.xmin>0 && a.xmin<a.xmax && a.xmax<1 &&
                      a.ymin>0 && a.ymin<a.ymax && a.ymax<1 && a.top>.008))
      throw std::runtime_error("Bad tray opening");
    return a;
  }

  Position measure(const mjtNum* v,int n) const {
    Position p;
    // For straight segments the extrema along each face normal are at
    // vertices. Include the tube radius even when the centroid is inside.
    for (int i=0;i<n;++i,v+=3) {
      p.x+=v[0];
      p.y+=v[1];
      p.bottom=std::min(p.bottom,v[2]-section);
      p.inside=std::min({p.inside,v[0]-xmin-section,xmax-v[0]-section,
                         v[1]-ymin-section,ymax-v[1]-section});
    }
    p.x/=n;
    p.y/=n;
    p.rim=p.bottom-top;
    return p;
  }
};

struct Carry {
  double peel_gap=1,peel_slip=0,travel=1,rim=1,inside=1,error=0,drift=0;
  double ls=0,rs=0,left=0,right=0,speed=0,loss=-1;
  double lp0=0,rp0=0,lh=0,rh=0;
  int samples=0;
  std::string other="none";
  double other_ms=-1;

  void contact(const mjModel* m,double t,int geom) {
    if (other_ms>=0 || geom<0) return;
    const char* name=mj_id2name(m,mjOBJ_GEOM,geom);
    other=name?name:"geom_"+std::to_string(geom);
    other_ms=t*1000;
  }

  void sample(const Trial& c,double t,const Position& p,const Load& l,const Load& r,
              double lp,double rp) {
    if (t>=.45-1e-9 && loss<0 && std::min({l.tip,l.heel,r.tip,r.heel})<=loaded)
      loss=t*1000;
    if (t<depart-1e-9) return;
    if (std::abs(t-depart)<1e-9) { lp0=lp; rp0=rp; }
    travel=std::min(travel,p.bottom-.008);
    drift=std::max({drift,lp0-lp,rp0-rp});
    if (t>=cross-1e-9) rim=std::min(rim,p.rim);
    if (t<arrive-1e-9) return;
    if (!samples) { lh=lp; rh=rp; }
    ++samples;
    ls=std::max(ls,lh-lp);
    rs=std::max(rs,rh-rp);
    left+=l.vertical;
    right+=r.vertical;
    inside=std::min(inside,p.inside);
    error=std::max(error,std::hypot(p.x-c.travel_x(),p.y-c.travel_y()));
  }

  bool retained(const Result& r) const {
    return !r.faults && loss<0 && peel_gap>=.0005 && peel_slip<=.0001 && travel>=.0005 &&
           std::max(ls,rs)<=.0001 && left+right>0;
  }
  bool arrived(const Result& r) const {
    return retained(r) && rim>=.002 && inside>=.002 && error<=.001;
  }
  std::string outcome(const Result& r) const {
    if (r.faults) return "invalid";
    if (loss>=0) return "lost";
    if (arrived(r)) return "arrived";
    if (retained(r) && inside<0 && rim>=.002 && error<=.001) return "short";
    return "unsafe";
  }
  void finalize(Result& r,const peel::Hold& h,double peak) {
    const auto& c=r.run;
    if (samples!=1+std::lround((stop-arrive)/c.dt) ||
        h.samples!=1+std::lround((depart-peel::hold)/c.dt))
      throw std::runtime_error("Incomplete tray trial");
    speed=peak;
    left/=samples;
    right/=samples;
    peel_gap=h.gap;
    peel_slip=std::max(h.ls,h.rs);
    if (!r.faults && !h.cleared(r)) r.faults|=1024;
  }
  std::string row(Result& r,const peel::Hold& h,double peak) {
    finalize(r,h,peak);
    const auto& c=r.run;
    std::ostringstream o;
    o<<std::setprecision(17)<<c.plate<<",hook,"<<c.experiment<<','<<c.mode<<','<<c.nodes<<','
     <<c.dt<<','<<c.shallow()<<','<<c.radial()<<','<<c.impedance_ratio()<<','
     <<c.pad_stiffness()<<','<<c.pad_tau_us()<<','<<c.travel_x()<<','<<c.travel_y()<<','
     <<peel_gap<<','<<peel_slip<<','<<travel<<','<<rim<<','<<inside<<','<<error<<','
     <<drift<<','<<ls<<','<<rs<<','<<left<<','<<right<<','<<r.left_gap<<','<<r.right_gap<<','
     <<r.overlap<<','<<r.tracking<<','<<r.strain<<','<<r.bend<<','<<speed<<','<<loss<<','
     <<r.peak_ms<<','<<r.surface<<','<<r.pair<<','<<r.faults<<','<<(!r.faults)<<','
     <<retained(r)<<','<<arrived(r)<<','<<outcome(r)<<','<<other<<','<<other_ms<<'\n';
    return o.str();
  }
};

inline std::set<peel::Key> cases(const std::string& experiment) {
  if (experiment=="traymesh") return peel::cases("peelmesh");
  if (experiment=="traytime") return peel::cases("peeltime");
  if (experiment=="traygrip") {
    std::set<peel::Key> probes;
    for (auto name:{"nominal","original","damped","double","matched","longer","edge","five"})
      probes.emplace(name,96,report_step);
    return probes;
  }
  if (experiment!="tray") throw std::runtime_error("Unknown tray experiment");
  std::set<peel::Key> keys;
  for (auto name:{"nominal","limit","edge","inward","near","five"})
    keys.emplace(name,96,report_step);
  return keys;
}

struct Row {
  Result r;
  Carry c;
};

inline double change(const Row& a,const Row& b) {
  const auto& x=a.c;
  const auto& y=b.c;
  if (!x.arrived(a.r) || !y.arrived(b.r)) return INFINITY;
  return std::max({std::abs(x.peel_gap/y.peel_gap-1),std::abs(x.travel/y.travel-1),
      std::abs(x.rim/y.rim-1),std::abs(x.inside/y.inside-1),std::abs(x.error-y.error)/.001,
      std::abs(x.ls-y.ls)/.0001,std::abs(x.rs-y.rs)/.0001,
      std::abs(x.left-y.left)/.00981,std::abs(x.right-y.right)/.00981,
      std::abs(a.r.bend/b.r.bend-1),std::abs(x.speed/y.speed-1)});
}

inline void review(std::istream& in,const std::filesystem::path& dir) {
  std::vector<Row> rows;
  std::set<peel::Key> pending;
  std::string line;
  bool passed=true,qualified=true;
  while (std::getline(in,line)) {
    std::replace(line.begin(),line.end(),',',' ');
    std::istringstream is(line);
    Row row{};
    auto& [r,c]=row;
    auto& t=r.run;
    std::string tool,result,extra;
    int shallow,radial,ratio,pad,tau,valid,held,arrived;
    double x,y;
    if (!(is>>t.plate>>tool>>t.experiment>>t.mode>>t.nodes>>t.dt>>shallow>>radial>>ratio
          >>pad>>tau>>x>>y>>c.peel_gap>>c.peel_slip>>c.travel>>c.rim>>c.inside>>c.error
          >>c.drift>>c.ls>>c.rs>>c.left>>c.right>>r.left_gap>>r.right_gap>>r.overlap
          >>r.tracking>>r.strain>>r.bend>>c.speed>>c.loss>>r.peak_ms>>r.surface>>r.pair
          >>r.faults>>valid>>held>>arrived>>result>>c.other>>c.other_ms) || is>>extra || tool!="hook" ||
        ((r.faults&2) ? (c.other=="none" || c.other_ms<0 || c.other_ms>stop*1000+1e-8)
                      : (c.other!="none" || c.other_ms!=-1)) ||
        (t.plate!="A" && t.plate!="B") || shallow!=t.shallow() || radial!=t.radial() ||
        ratio!=t.impedance_ratio() || pad!=t.pad_stiffness() || tau!=t.pad_tau_us() ||
        x!=t.travel_x() || y!=t.travel_y() || valid!=!r.faults || held!=c.retained(r) ||
        arrived!=c.arrived(r) || result!=c.outcome(r) || c.speed<=0 || c.speed>=2 ||
        (valid && (r.overlap>=5e-6 || r.strain>=.05 || r.tracking>=.00015 ||
                   std::min(r.left_gap,r.right_gap)<=0 || r.pair!="none")))
      throw std::runtime_error("Invalid tray result");
    if (rows.empty()) {
      if (!t.film()) throw std::runtime_error("Unexpected tray recording");
      pending=cases(t.experiment);
    } else if (rows.front().r.run.experiment!=t.experiment || rows.front().r.run.plate!=t.plate)
      throw std::runtime_error("Mixed tray trials");
    if (!pending.erase({t.mode,t.nodes,t.dt})) throw std::runtime_error("Unexpected tray case");
    passed&=valid;
    qualified&=t.experiment!="traygrip" && (t.mode=="near"?result=="short":bool(arrived));
    rows.push_back(row);
  }
  if (rows.empty() || !pending.empty()) throw std::runtime_error("Missing tray trials");
  const auto& first=rows.front();
  const auto& run=first.r.run;
  double worst=0;
  for (const auto& row:rows) {
    const auto& t=row.r.run;
    if (t.nodes==96 && !t.half() && t.dt==report_step) continue;
    const auto mode=t.mode=="half"?"nominal":t.mode.substr(0,t.mode.find("_half"));
    auto compare=[&](double step){
      for (const auto& base:rows)
        if (base.r.run.nodes==96 && base.r.run.mode==mode && base.r.run.dt==step)
          return change(base,row);
      throw std::runtime_error("Missing tray reference");
    };
    worst=std::max(worst,compare(report_step));
    if (t.dt==6.25e-6) worst=std::max(worst,compare(12.5e-6));
  }
  std::ofstream out(dir/"summary.json");
  out.exceptions(std::ios::failbit|std::ios::badbit);
  out<<std::boolalpha<<std::setprecision(17)<<"{\"plate\":\""<<run.plate
     <<"\",\"tool\":\"hook\",\"experiment\":\""<<run.experiment
     <<"\",\"duration_s\":"<<stop<<",\"hold_start_s\":"<<arrive<<",\"timestep_s\":"<<run.dt
     <<",\"trace_step_s\":"<<interval<<",\"mujoco_version\":\""
     <<mj_versionString()<<"\",\"replay_identical\":true,\"passed\":"<<passed
     <<",\"qualified\":"<<(passed && qualified && worst<.1)<<",\"outcome\":\""
     <<first.c.outcome(first.r)<<"\",\"max_change\":";
  if ((run.experiment=="traymesh" || run.experiment=="traytime") && std::isfinite(worst)) out<<worst;
  else out<<"null";
  out<<",\"baseline_change\":null}\n";
  out.close();
}

inline void test() {
  const Trial t{"A","tray","nominal",96,report_step};
  const Script script{t,0};
  const Script reference{{"A","peel","nominal",96,report_step},0};
  if (cases("tray").size()!=6 || cases("traymesh").size()!=9 || cases("traytime").size()!=9 ||
      cases("traygrip").size()!=8)
    throw std::runtime_error("Missing tray trials");
  for (int k=0;k<=1350;++k) {
    const double time=k*.001;
    if (script.picker(time)!=reference.picker(time) ||
        script.receiver(time)!=reference.receiver(time))
      throw std::runtime_error("Transfer changed peel");
  }
  auto check=[](double a,double b){
    if (!(std::abs(a-b)<1e-11)) throw std::runtime_error("Wrong tray path or clearance");
  };
  check(script.picker(cross)[0],-radius);
  check(script.receiver(cross)[2]-script.receiver(depart)[2],.014);
  check(script.picker(stop)[0],.05-radius);
  check(script.receiver(stop)[1],.15);
  const Opening tray{.024,.186,.123,.225,.017};
  mjtNum points[]={.036,.150,.025,.064,.150,.025,.050,.136,.024,.050,.164,.025};
  const auto good=tray.measure(points,4);
  check(good.inside,.012-section);
  check(good.rim,.007-section);
  points[0]=.025;
  points[3]=.075;
  const auto outside=tray.measure(points,4);
  check(outside.x,.05);
  check(outside.inside,.001-section);
  const Load grip{.003,.003,0,.004905};
  Result r{t};
  for (int fault=0;fault<=5;++fault) {
    Carry c;
    for (int k=0;k<=4100;++k) {
      auto p=good;
      if (fault==1 && k==4001) p=outside;
      if (fault==2 && k==2621) p.rim=.001;
      c.sample(t,k*.001,p,fault==3 && k==1837?Load{}:grip,grip,
               fault==4 && k==4050?-.00011:0,0);
    }
    r.faults=fault==5?16:0;
    if (c.arrived(r)!=(fault==0) || (fault==1 && c.outcome(r)!="short"))
      throw std::runtime_error("Missed transfer fault");
  }
}
}  // namespace oring::tray
