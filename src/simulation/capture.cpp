// A second YAM takes the lifted arc before the first clip withdraws.
#include "../physics/capture.h"
#include "../physics/clearance.h"
#include "../robotics/contact.h"
#include "../rendering/contact.h"
#include <iostream>
#include <memory>
#include <set>
#include <tuple>

namespace fs=std::filesystem;
namespace {
using namespace oring::capture;

struct Clip {
  Blades blades;
  Pads pads;
  std::array<int,2> joint,drive;
  std::string prefix;
  bool right;
  Clip(mjModel* m,bool receiver,bool smooth,const std::string& side)
      : blades(m,Setting{},side),pads(m,true,smooth,true,side),prefix(side),right(receiver) {
    for (int i:{0,1}) {
      const auto name=prefix+(i?"inner_slide":"outer_slide");
      const int j=joint[i]=mj_name2id(m,mjOBJ_JOINT,name.c_str());
      const int a=drive[i]=mj_name2id(m,mjOBJ_ACTUATOR,(name+"_open").c_str());
      if (j<0 || a<0 || m->actuator_trnid[2*a]!=j || !m->jnt_limited[j] ||
          !m->actuator_forcelimited[a] || m->actuator_forcerange[2*a]!=0 ||
          m->actuator_forcerange[2*a+1]!=.020 || m->jnt_stiffness[j]!=51)
        throw std::runtime_error("Invalid jaw drive");
      if (right) m->jnt_stiffness[j]=receiver_spring;
    }
  }

  void check_pose(const mjModel* m,const mjData* d) const {
    const auto* q=d->site_xpos+3*mj_name2id(m,mjOBJ_SITE,(prefix+"tool_tip").c_str());
    const double a=right?angle:0;
    for (int sign:{-1,1}) {
      const auto name=prefix+(sign<0?"terminal":"heel");
      const auto* p=d->geom_xpos+3*mj_name2id(m,mjOBJ_GEOM,name.c_str());
      const double error=std::hypot(p[0]-q[0]-sign*.00156*std::cos(a),
                                    p[1]-q[1]+sign*.00156*std::sin(a),p[2]-q[2]);
      if (!(error<1e-6)) throw std::runtime_error(prefix+"pad misalignment um "+std::to_string(error*1e6));
    }
  }

  bool at_stop(const mjModel* m,const mjData* d) const {
    for (int j:joint) {
      const double q=d->qpos[m->jnt_qposadr[j]];
      if (!(q>m->jnt_range[2*j] && q<m->jnt_range[2*j+1])) return true;
    }
    return false;
  }
};

// Follow the same material meridian after shifting the mesh by half an edge.
std::array<double,3> material(const mjModel* m,const mjData* d,const Script& s,Result& r) {
  const int n=s.run.nodes;
  double arc=-1;
  for (int i=0;i<n;++i) {
    const double h=d->flexvert_xpos[3*i+2]-s.center;
    const double strain=std::abs(d->flexedge_length[i]/m->flexedge_length0[i]-1);
    if (!std::isfinite(strain+h)) throw std::runtime_error("Invalid rod state");
    r.strain=std::max(r.strain,strain);
    if (std::abs(i-n/2)*12<=n) arc=std::max(arc,h);
  }
  const auto* p=d->flexvert_xpos+3*(7*n/16);
  auto point=[&](int j){return s.run.half()?(p[j]+p[j-3])*.5:p[j];};
  return {arc,point(2)-s.center,std::hypot(point(0),point(1))};
}

using Sample=std::pair<std::string,std::string>;

// Classify the actual pair at peak penetration. A failed drop can also
// hit a side wall or load a pad while sliding out of the clip.
std::string surface(const mjModel* m,const mjData* d,double peak) {
  for (int i=0;i<d->ncon;++i) {
    const auto& contact=d->contact[i];
    if (contact.efc_address<0 || -contact.dist!=peak) continue;
    if (contact.flex[0]<0 && contact.flex[1]<0) return "rigid";
    const int g=contact.geom[contact.flex[0]==0?1:0];
    if (g<0) return "other";
    const char* name=mj_id2name(m,mjOBJ_GEOM,g);
    const std::string_view id=name?name:"";
    if (id=="groove_floor") return "floor";
    if (id=="island" || id.starts_with("rim_")) return "wall";
    if (id=="left_terminal" || id=="left_heel") return "picker";
    if (id=="right_terminal" || id=="right_heel") return "receiver";
    return "other";
  }
  throw std::runtime_error("Missing peak contact");
}

Sample simulate(const mjModel* m,mjData* d,Clip& left,Clip& right,const Script& s,
                bool record,oring::ContactViews* views,const fs::path& frames) {
  mj_resetData(m,d);
  oring::ContactDrive arm(m,d,s.center+section,79,false,[&](double t){return s.picker(t);},
                        .30,[&](double t){return s.receiver(t);},55);
  left.check_pose(m,d);
  right.check_pose(m,d);
  if ((std::abs(d->flexvert_xpos[3*(s.run.nodes/2)+1])>1e-9)!=s.run.half())
    throw std::runtime_error("Unexpected mesh rotation");
  Clearance a(m),b(m,"right_");
  Deflection dl,dr;
  Transfer transfer{{s.run}};
  auto& r=transfer.r;
  std::ostringstream trace;
  trace<<std::setprecision(17)<<"time_s,left_outer_n,left_inner_n,right_outer_n,right_inner_n,"
        "left_tip_m,right_tip_m,arc_m,right_arc_m,right_up_n,overlap_m,slip_m\n";
  const double dt=s.run.dt;
  const int stride=std::lround(.01/dt),steps=std::lround(end/dt);
  for (int k=0;k<=steps;++k) {
    const double t=k*dt;
    if (std::abs(d->time-t)>1e-9) throw std::runtime_error("Unexpected reset");
    arm.command(d);
    for (auto* clip:{&left,&right}) for (int motor:clip->drive)
      d->ctrl[motor]=s.opening(t,clip->right);
    mj_step1(m,d);
    left.blades.sample(m,d,dl,false);
    right.blades.sample(m,d,dr,false);
    left.pads.prepare(d);
    right.pads.prepare(d);
    mj_step2(m,d);
    arm.check(d);
    for (const auto& w:d->warning) if (w.number) throw std::runtime_error("Solver warning");
    a.sample(m,d,t);
    b.sample(m,d,t);
    const auto l=left.pads.measure(m,d,&right.pads),v=right.pads.measure(m,d,&left.pads);
    const double le=arm.error(d,t),re=arm.receiver_error(d,t);
    if (!std::isfinite(le+re)) throw std::runtime_error("Invalid tool position");
    if (left.at_stop(m,d) || right.at_stop(m,d)) r.faults|=1;
    if (l.other || v.other) r.faults|=2;
    r.strikes+=l.strike;
    r.tracking=std::max({r.tracking,le,re});
    if (l.overlap>r.overlap) {
      r.overlap=l.overlap;
      r.peak_ms=t*1000;
      r.surface=surface(m,d,r.overlap);
    }
    const auto [arc,local,radial]=material(m,d,s,r);
    const double z=arm.point(d)[2]+.000070,rz=arm.receiver_point(d)[2];
    transfer.sample(t,l,v,z,rz,arc,local,radial);
    if (record) trace<<t<<','<<l.tip<<','<<l.heel<<','<<v.tip<<','<<v.heel<<','<<z<<','<<rz
                     <<','<<arc<<','<<local<<','<<v.vertical<<','<<l.overlap<<','<<r.slip<<'\n';
    if (views && k%stride==0)
      views->save_capture(m,d,frames/(std::to_string(k/stride)+".ppm"),s.run.plate,
                          t,l.normal(),v.normal(),local,r.slip);
  }
  r.left_gap=std::min(a.tip,a.shaft)-Beam::allowance(dl.maximum());
  r.right_gap=std::min(b.tip,b.shaft)-Beam::allowance(dr.maximum());
  r.pair=a.pair;
  r.bend=std::max(dl.maximum(),dr.maximum());
  transfer.finish();
  return {r.row(),trace.str()};
}

using Key=std::tuple<std::string,int,double>;
std::set<Key> cases(const std::string& experiment) {
  std::set<Key> keys;
  for (auto name:{"nominal","limit","edge"}) keys.emplace(name,96,50e-6);
  if (experiment!="timing")
    for (auto name:{"open","smooth","supported","nominal"})
      keys.emplace(name,96,experiment=="capture"?12.5e-6:6.25e-6);
  if (experiment=="capture") {
    for (auto name:{"lower","higher","inward"}) keys.emplace(name,96,50e-6);
  } else if (experiment=="handoff") {
    for (auto name:{"nominal","limit","edge"}) {
      keys.emplace(name,192,50e-6);
      keys.emplace(name,96,25e-6);
    }
    for (auto name:{"half","limit_half","edge_half"}) keys.emplace(name,96,50e-6);
  } else if (experiment=="timing") {
    for (auto name:{"nominal","limit","edge"})
      for (double dt:{12.5e-6,6.25e-6}) keys.emplace(name,96,dt);
  } else throw std::runtime_error("Unknown experiment");
  return keys;
}

void review(const fs::path& dir) {
  std::ifstream in(dir/"validation.csv");
  std::string line;
  if (!std::getline(in,line) || line!=columns) throw std::runtime_error("Bad capture header");
  std::set<Key> pending;
  std::vector<Result> results;
  bool passed=true,qualified=true;
  while (std::getline(in,line)) {
    std::replace(line.begin(),line.end(),',',' ');
    std::istringstream stream(line);
    Result r{};
    auto& c=r.run;
    std::string tool,extra;
    int shallow,radial,target,valid,captured;
    if (!(stream>>c.plate>>tool>>c.experiment>>c.mode>>c.nodes>>c.dt>>shallow>>radial>>target
          >>r.picker_hold>>r.picker_slip>>r.start>>r.radius_at_start>>r.release>>r.load>>r.shared
          >>r.outer>>r.inner>>r.up>>r.residual>>r.held>>r.slip>>r.left_gap>>r.right_gap>>r.overlap
          >>r.tracking>>r.strain>>r.bend>>r.minimum>>r.peak_ms>>r.surface
          >>r.strikes>>r.pair>>r.faults>>valid>>captured) ||
        stream>>extra || tool!="hook" || (c.plate!="A" && c.plate!="B") || shallow!=c.shallow() ||
        radial!=c.radial() || target!=c.target() || valid!=!r.faults || captured!=r.captured())
      throw std::runtime_error("Inconsistent result");
    if (results.empty()) {
      if (c.mode!="nominal" || c.nodes!=96 || c.dt!=50e-6) throw std::runtime_error("Wrong replay");
      pending=cases(c.experiment);
    } else if (c.plate!=results.front().run.plate || c.experiment!=results.front().run.experiment)
      throw std::runtime_error("Mixed trials");
    if (!pending.erase({c.mode,c.nodes,c.dt})) throw std::runtime_error("Unexpected trial");
    passed&=!r.faults;
    if (c.mode=="open") qualified&=r.released() && r.load<0 && r.held<retention && !captured;
    else if (c.mode!="smooth" && c.mode!="lower" && c.mode!="higher") qualified&=captured;
    results.push_back(r);
  }
  if (results.empty() || !pending.empty()) throw std::runtime_error("Incomplete sweep");
  const auto& first=results.front();
  const auto& run=first.run;
  double worst=0;
  for (const auto& row:results) {
    const auto& c=row.run;
    if (c.mode=="open" || c.mode=="smooth") continue;
    // Compare the faster plate response with a matched supported stroke.
    const bool impact=c.mode=="supported";
    const auto base=c.mode=="half" || impact?"nominal":c.mode.substr(0,c.mode.find("_half"));
    const auto reference=std::find_if(results.begin(),results.end(),[&](const auto& trial) {
      return trial.run.mode==base && trial.run.nodes==96 && trial.run.dt==(impact?c.dt:50e-6);
    });
    if (reference==results.end()) throw std::runtime_error("Missing reference trial");
    worst=std::max(worst,change(*reference,row));
    if (c.dt==6.25e-6) for (const auto& prior:results)
      if (prior.run.mode==c.mode && prior.run.dt==12.5e-6)
        worst=std::max(worst,change(prior,row));
  }
  const auto outcome=first.faults?"invalid":first.captured()?"captured":"miss";
  std::ofstream out(dir/"summary.json");
  out.exceptions(std::ios::failbit|std::ios::badbit);
  out<<std::boolalpha<<std::setprecision(17)<<"{\"plate\":\""<<run.plate
     <<"\",\"tool\":\"hook\",\"experiment\":\""<<run.experiment
     <<"\",\"duration_s\":1.1,\"hold_start_s\":1.0,\"timestep_s\":0.00005,\"mujoco_version\":\""
     <<mj_versionString()<<"\",\"replay_identical\":true,\"passed\":"<<passed
     <<",\"qualified\":"<<(passed && qualified && worst<.1)<<",\"outcome\":\""
     <<outcome<<"\",\"max_change\":";
  if (std::isfinite(worst)) out<<worst;
  else out<<"null";
  out<<"}\n";
  out.close();
}

void test() {
  Trial c{"A","capture","edge",96,50e-6};
  const Script script{c,0};
  const auto q=script.picker(.45);
  if (std::abs(q[2]+.000070+.000145)>1e-12 || std::abs(q[0]+radius+.000050)>1e-12)
    throw std::runtime_error("Wrong insertion sign");
  auto trial=[&](int fault) {
    Transfer transfer{{c}};
    const Load grip{.002,.002,0,.001};
    for (int i=0;i<=22000;++i) {
      const bool left=i<=17200 || fault==1;
      const bool right=i>=(fault==2?16900:16200) && !(fault==3 && i==21111);
      transfer.sample(i*c.dt,left?grip:Load{},right?grip:Load{},0,0,.001,
                      fault==5 && i==18000?0:fault==4 && i>20000?.0008:.001,radius);
    }
    transfer.r.left_gap=transfer.r.right_gap=.00003;
    transfer.finish();
    return transfer.r.captured();
  };
  if (!trial(0) || trial(1) || trial(2) || trial(3) || trial(4) || trial(5))
    throw std::runtime_error("Invalid transfer gate");
}
}  // namespace

int main(int argc,char** argv) try {
  if (argc==2 && std::string_view(argv[1])=="--test") { test(); return 0; }
  if (argc==3 && std::string_view(argv[1])=="--review") { review(argv[2]); return 0; }
  if ((argc!=7 && argc!=8) || std::string_view(argv[4])!="hook")
    throw std::runtime_error("Usage: oring_capture scene output plate hook experiment case [frames]");
  char error[2048]{};
  std::unique_ptr<mjModel,decltype(&mj_deleteModel)> model(
      mj_loadXML(argv[1],nullptr,error,sizeof(error)),mj_deleteModel);
  auto* m=model.get();
  if (!m || *error) throw std::runtime_error(*error?error:"Station not loaded");
  const int floor=mj_name2id(m,mjOBJ_GEOM,"groove_floor");
  if (floor<0 || m->nflex!=1 || m->nu!=18 || m->flex_vertnum[0]!=m->flex_edgenum[0])
    throw std::runtime_error("Expected two driven clips");
  const Trial c{argv[3],argv[5],argv[6],m->flex_vertnum[0],m->opt.timestep};
  const double center=m->geom_pos[3*floor+2]+m->geom_size[3*floor+2]+section;
  if ((c.plate!="A" && c.plate!="B") || !cases(c.experiment).contains({c.mode,c.nodes,c.dt}) ||
      std::abs(center+section-(c.plate=="A"?.00883:.00833))>1e-9 ||
      std::abs(m->flex_radius[0]-section)>1e-10) throw std::runtime_error("Wrong trial or fixture");
  // Match the response across the machined groove. A loose ring can
  // strike the walls as well as the floor. Compare the control group
  // against an unmodified fixture at the same step.
  if (c.mode=="open" || c.mode=="smooth" || c.mode=="supported") {
    const int plate=mj_name2id(m,mjOBJ_BODY,"plate");
    if (c.dt>12.5e-6 || plate<=0 || m->geom_bodyid[floor]!=plate)
      throw std::runtime_error("Unexpected impact settings");
    for (int g=0;g<m->ngeom;++g) if (m->geom_bodyid[g]==plate) {
      m->geom_priority[g]=1;
      m->geom_solref[mjNREF*g]=35e-6;
    }
  }
  Clip left(m,false,false,"left_"),right(m,true,c.mode=="smooth","right_");
  std::unique_ptr<mjData,decltype(&mj_deleteData)> d(mj_makeData(m),mj_deleteData);
  if (!d) throw std::runtime_error("Missing state");
  const bool record=argc==8;
  const fs::path dir=argv[2],frames=record?argv[7]:"",csv=dir/"validation.csv";
  std::unique_ptr<oring::ContactViews> views;
  if (record) {
    if (c.mode!="nominal" || c.nodes!=96 || c.dt!=50e-6 || fs::exists(csv) || !fs::create_directory(frames))
      throw std::runtime_error("Invalid recording");
    views=std::make_unique<oring::ContactViews>(m);
  }
  const Script script{c,center};
  const auto sample=simulate(m,d.get(),left,right,script,record,views.get(),frames);
  if (record) {
    if (sample!=simulate(m,d.get(),left,right,script,true,nullptr,frames))
      throw std::runtime_error("Reset replay changed");
    if (!(std::ofstream(dir/"trajectory.csv")<<sample.second) || !(std::ofstream(csv)<<columns<<'\n'))
      throw std::runtime_error("Cannot write recording");
  }
  if (!fs::exists(csv) || !(std::ofstream(csv,std::ios::app)<<sample.first))
    throw std::runtime_error("Cannot write trial");
  return 0;
} catch (const std::exception& e) {
  std::cerr<<e.what()<<'\n';
  return 1;
}
