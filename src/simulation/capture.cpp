// A second YAM takes the lifted arc before the first clip withdraws.
#include "../physics/capture.h"
#include "../physics/calibration.h"
#include "../physics/peel.h"
#include "../physics/tray.h"
#include "../physics/deposit.h"
#include "../physics/clearance.h"
#include "../robotics/contact.h"
#include "../rendering/contact.h"
#include "collection.h"
#include <bit>
#include <iostream>
#include <memory>
#include <set>
#include <tuple>

namespace fs=std::filesystem;
namespace {
using namespace oring::capture;
namespace peel=oring::peel;
namespace tray=oring::tray;
namespace deposit=oring::deposit;

struct Clip {
  Blades blades;
  Pads pads;
  std::array<int,2> joint,drive;
  std::string prefix;
  bool right,opposed;
  Clip(mjModel* m,bool receiver,bool smooth,const std::string& side,oring::patch::Response pad={},
       bool mirrored=false)
      : blades(m,Setting{},side),pads(m,true,smooth,true,side,pad),prefix(side),right(receiver),
        opposed(mirrored) {
    for (int i:{0,1}) {
      const auto name=prefix+(i?"inner_slide":"outer_slide");
      const int j=joint[i]=mj_name2id(m,mjOBJ_JOINT,name.c_str());
      const int a=drive[i]=mj_name2id(m,mjOBJ_ACTUATOR,(name+"_open").c_str());
      if (j<0 || a<0 || m->actuator_trnid[2*a]!=j || !m->jnt_limited[j] ||
          !m->actuator_forcelimited[a] || m->actuator_forcerange[2*a]!=0 ||
          m->actuator_forcerange[2*a+1]!=.020 || m->jnt_stiffness[j]!=51)
        throw std::runtime_error("Invalid jaw drive");
      if (right && !opposed) m->jnt_stiffness[j]=receiver_spring;
    }
  }

  void check_pose(const mjModel* m,const mjData* d,double offset) const {
    const auto* q=d->site_xpos+3*mj_name2id(m,mjOBJ_SITE,(prefix+"tool_tip").c_str());
    const double a=opposed?std::numbers::pi:right?angle:0;
    for (int sign:{-1,1}) {
      const auto name=prefix+(sign<0?"terminal":"heel");
      const auto* p=d->geom_xpos+3*mj_name2id(m,mjOBJ_GEOM,name.c_str());
      const double error=std::hypot(p[0]-q[0]-sign*offset*std::cos(a),
                                    p[1]-q[1]+sign*offset*std::sin(a),p[2]-q[2]);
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
  const int i=s.run.peel()?0:7*n/16;
  const auto* p=d->flexvert_xpos+3*i;
  const auto* prev=d->flexvert_xpos+3*((i+n-1)%n);
  auto point=[&](int j){return s.run.half()?(p[j]+prev[j])*.5:p[j];};
  return {arc,point(2)-s.center,std::hypot(point(0),point(1))};
}

struct Sample {
  std::string row,trace,release;
  bool operator==(const Sample&) const = default;
};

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

oring::ContactDrive scripted_drive(mjModel* m,mjData* d,const Script& s) {
  return oring::ContactDrive(m,d,s.center+section,79,false,[&s](double t){return s.picker(t);},
                             .30,[&s](double t){return s.receiver(t);},55,
                             s.run.deposit()?finish:s.run.tray()?stop:0);
}

// Sample the original teacher clock without integrating dynamics or rendering.
// Arm IK reads the accumulated MuJoCo time. The jaw script uses integer ticks.
void write_targets(mjModel* m,mjData* d,const Script& s,const fs::path& path) {
  using namespace oring::collection;
  static_assert(sizeof(State)==14*4 && std::endian::native==std::endian::little);
  if (fs::exists(path) || fs::exists(path.string()+".state"))
    throw std::runtime_error("Expected new target files");
  mj_resetData(m,d);
  deposit::configure(m,s.run);
  const auto arm=scripted_drive(m,d,s);
  const auto state=oring::policy::Joints(m,true).read(d);
  std::array<State,count> tape;
  const int release=boundary(opening,s.run);
  const double fine=deposit::landing_step(s.run);
  int tick=0;
  double elapsed=0;
  for (int frame=0;frame<count;++frame) {
    const int k=boundary(frame,s.run);
    for (;tick<k;++tick) elapsed+=tick<release?s.run.dt:fine;
    const double t=k<release?k*s.run.dt:open_at+(k-release)*fine;
    if (std::abs(elapsed-t)>1e-9) throw std::runtime_error("Teacher clock drift");
    tape[frame]=target(arm.targets(elapsed),s,t);
    for (float v:tape[frame]) if (!std::isfinite(v)) throw std::runtime_error("Invalid target");
  }
  auto write=[](const fs::path& dst,const State* rows,int n) {
    std::ofstream out(dst,std::ios::binary);
    out.exceptions(std::ios::badbit|std::ios::failbit);
    out.write(reinterpret_cast<const char*>(rows),n*sizeof(State));
    out.close();
  };
  write(path.string()+".state",&state,1);
  write(path,tape.data(),count);
}

Sample simulate(mjModel* m,mjData* d,Clip& left,Clip& right,const Script& s,
                bool record,oring::ContactViews* views,const fs::path& frames,
                oring::collection::Episode* episode=nullptr) {
  m->opt.timestep=s.run.dt;
  mj_resetData(m,d);
  const bool carrying=s.run.tray();
  const bool placing=s.run.deposit();
  const int base=placing?deposit::configure(m,s.run):-1;
  auto arm=scripted_drive(m,d,s);
  const double offset=oring::variation::jaw_offset(s.run.mode);
  left.check_pose(m,d,offset);
  right.check_pose(m,d,offset);
  if ((std::abs(d->flexvert_xpos[3*(s.run.nodes/2)+1])>1e-9)!=s.run.half())
    throw std::runtime_error("Unexpected mesh rotation");
  Clearance a(m),b(m,"right_");
  Deflection dl,dr;
  Transfer transfer{{s.run}};
  peel::Hold hold;
  peel::Loss loss;
  tray::Carry carry;
  deposit::Check drop;
  const auto opening=carrying?tray::Opening::from(m,d):tray::Opening{};
  const int floor=mj_name2id(m,mjOBJ_GEOM,"groove_floor");
  const bool peeling=s.run.peel();
  auto& r=transfer.r;
  std::ostringstream trace,release;
  trace<<std::setprecision(17);
  if (placing) trace<<deposit::trace_header;
  else if (carrying) trace<<tray::trace_header;
  else if (peeling) trace<<peel::trace_header;
  else trace<<"time_s,left_outer_n,left_inner_n,right_outer_n,right_inner_n,"
        "left_tip_m,right_tip_m,arc_m,right_arc_m,right_up_n,overlap_m,slip_m\n";
  const double dt=s.run.dt;
  const auto ticks=[&](double t){return int(std::lround(t/dt));};
  const bool closeup=s.run.experiment=="slipout";
  const int stride=ticks(carrying?tray::interval:peeling?peel::interval:trace_step);
  const int boundary=ticks(oring::capture::stop);
  const double fine=deposit::landing_step(s.run);
  const int opening_step=ticks(open_at);
  const int steps=placing?opening_step+std::lround((finish-open_at)/fine):
                  ticks(carrying?oring::capture::stop:peeling?peel::finish:end);
  const int start=ticks(.85),stop=ticks(.94);
  int frame=0;
  if (peeling && s.run.release_trace()) release<<std::setprecision(10)<<peel::drop_header;
  else if (s.run.release_trace())
    release<<std::setprecision(10)<<"case,time_s,outer_m_s,inner_m_s,outer_m,inner_m,outer_n,inner_n\n";
  for (int k=0;k<=steps;++k) {
    // Advance the same state on a finer grid for opening and landing.
    const bool landing=placing && k>=opening_step;
    if (landing) m->opt.timestep=fine;
    const double t=landing?open_at+(k-opening_step)*fine:k*dt;
    if (std::abs(d->time-t)>1e-9) throw std::runtime_error("Unexpected reset");
    const bool observe=episode && episode->observe(k,t,d);
    const auto angles=arm.command(d);
    for (auto* clip:{&left,&right}) for (int motor:clip->drive)
      d->ctrl[motor]=s.opening(t,clip->right);
    if (observe) episode->action(d,angles,s,t);
    mj_step1(m,d);
    deposit::Motion motion;
    if (placing) motion.read(m,d);
    left.blades.sample(m,d,dl,false);
    right.blades.sample(m,d,dr,false);
    left.pads.prepare(d);
    right.pads.prepare(d);
    if (peeling) {
      loss.impedance=std::max({loss.impedance,left.pads.max_impedance(),right.pads.max_impedance()});
      if (carrying && loss.impedance>=.9999)
        throw std::runtime_error("Transfer pad impedance reached solver clamp");
    }
    // Contact positions and forces belong to the start of this step.
    // Read both slider velocities before step2 advances the state.
    const double outer=d->qvel[m->jnt_dofadr[right.joint[0]]];
    const double inner=d->qvel[m->jnt_dofadr[right.joint[1]]];
    mj_step2(m,d);
    arm.check(d);
    for (const auto& w:d->warning) if (w.number) throw std::runtime_error("Solver warning");
    a.sample(m,d,t);
    b.sample(m,d,t);
    const auto l=left.pads.measure(m,d,&right.pads,base),v=right.pads.measure(m,d,&left.pads,base);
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
    if (!peeling || k<=start) transfer.sample(t,l,v,z,rz,arc,local,radial);
    if (peeling) {
      // The picker follows one material point, not the highest point in its sector.
      const auto* p=d->flexvert_xpos+3*(s.run.nodes/2);
      const double left_arc=(s.run.half()?(p[2]+p[-1])*.5:p[2])-s.center;
      const auto progress=k<=ticks(peel::finish)?peel::measure(d->flexvert_xpos,s.run.nodes):peel::Arc{};
      if (k<=ticks(peel::finish)) hold.sample(t,progress,l,v,left_arc-z,local-rz);
      if (carrying) {
        carry.contact(m,t,l.other?l.other_geom:v.other_geom);
        const auto pos=opening.measure(d->flexvert_xpos,s.run.nodes);
        if (k<=boundary) carry.sample(s.run,t,pos,l,v,left_arc-z,local-rz);
        if (placing) {
          if (k==boundary) {
            auto before=r;
            before.bend=std::max(dl.maximum(),dr.maximum());
            before.left_gap=std::min(a.tip,a.shaft)-Beam::allowance(dl.maximum());
            before.right_gap=std::min(b.tip,b.shaft)-Beam::allowance(dr.maximum());
            before.pair=a.pair;
            Transfer prior{before};
            prior.finish();
            carry.finalize(prior.r,hold,arm.peak_speed());
            drop.arrived=carry.arrived(prior.r);
            if (!drop.arrived) r.faults|=2048;
          }
          if (k>boundary && (s.run.closed() || t<=s.run.opening_time()) &&
              std::min({l.tip,l.heel,v.tip,v.heel})<=loaded) r.faults|=256;
          const bool sample=landing?(k-opening_step)%std::lround(.001/fine)==0:k%stride==0;
          const double lz=std::min(d->geom_xpos[3*a.tip_geom+2],d->geom_xpos[3*left.pads.inner()+2])-.000070;
          const double rz=std::min(d->geom_xpos[3*b.tip_geom+2],d->geom_xpos[3*right.pads.inner()+2])-.000070;
          deposit::Reaction force;
          force.read(m,d,base);
          const deposit::Inspection scan(d->flexvert_xpos,sample || observe || t>=inspect-1e-9?s.run.nodes:0,a.plate.floor);
          if (observe) episode->measure(d,t,l,v,force.up,scan.hits);
          drop.sample(t,l,v,pos,motion,force,opening.top,lz,rz,scan);
          if (record && sample)
            trace<<t<<','<<l.tip<<','<<l.heel<<','<<v.tip<<','<<v.heel<<','<<pos.bottom<<','
                 <<motion.top<<','<<force.up<<','<<motion.speed<<','<<lz<<','<<rz<<','
                 <<pos.inside<<','<<scan.hits<<','<<l.overlap<<'\n';
          const int ms=std::lround(1000*t);
          const bool film=ms<=4100?ms%20==0:ms<=4400?ms%10==0:ms<=4460 || (ms-4460)%8==0;
          if (views && sample && film)
            views->save_deposit(m,d,frames/(std::to_string(frame++)+".ppm"),s.run.plate,
                                t,l.normal(),v.normal(),pos.rim,pos.inside,
                                !r.faults && !r.strikes && r.overlap<5e-6 && r.strain<.05 &&
                                r.tracking<.00015 && carry.loss<0,scan.clear,
                                drop.release>=0 && !drop.regrip,motion.speed);
          continue;
        }
        if (record && k%stride==0)
          trace<<t<<','<<l.tip<<','<<l.heel<<','<<v.tip<<','<<v.heel<<','
               <<pos.x<<','<<pos.y<<','<<pos.bottom<<','<<pos.rim<<','<<pos.inside<<','
               <<l.vertical<<','<<v.vertical<<','<<carry.drift<<','<<l.overlap<<'\n';
        if (views && k%ticks(.02)==0)
          views->save_tray(m,d,frames/(std::to_string(k/ticks(.02))+".ppm"),s.run.plate,
                           t,l.normal(),v.normal(),pos.rim,pos.inside,
                           !r.faults && !r.strikes && r.overlap<5e-6 && r.strain<.05 &&
                           r.tracking<.00015 && carry.loss<0);
        continue;
      }
      loss.sample(t,l,v,left_arc-z,local-rz,peel::floor_depth(d,floor),progress.gap,
                  s.run.release_trace()?&release:nullptr);
      if (record && k%stride==0)
        trace<<t<<','<<l.tip<<','<<l.heel<<','<<v.tip<<','<<v.heel<<','<<z<<','<<rz
             <<','<<left_arc<<','<<local<<','<<l.vertical<<','<<v.vertical<<','<<l.overlap
             <<','<<progress.fraction<<','<<progress.gap<<','<<hold.ls<<','<<hold.rs<<'\n';
      if (views && k%ticks(.01)==0)
        views->save_peel(m,d,frames/(std::to_string(k/ticks(.01))+".ppm"),s.run.plate,
                         t,l.normal(),v.normal(),progress.fraction,progress.gap,
                         !r.faults && !r.strikes && r.overlap<5e-6 && r.strain<.05 &&
                         r.tracking<.00015);
      continue;
    }
    if (s.run.release_trace() && k>=start && k<=stop) {
      if (!std::isfinite(outer+inner)) throw std::runtime_error("Bad slide velocity");
      release<<s.run.mode<<','<<t<<','<<outer<<','<<inner<<','<<v.tip_overlap<<','<<v.heel_overlap
             <<','<<v.tip<<','<<v.heel<<'\n';
    }
    if (record && k%stride==0)
      trace<<t<<','<<l.tip<<','<<l.heel<<','<<v.tip<<','<<v.heel<<','<<z<<','<<rz
                     <<','<<arc<<','<<local<<','<<v.vertical<<','<<l.overlap<<','<<r.slip<<'\n';
    if (views && closeup && k>=start && k<=stop && (k-start)%ticks(.001)==0)
      views->save_release(m,d,frames/(std::to_string((k-start)/ticks(.001))+".ppm"),s.run.plate,
                          t,v.tip,v.heel,std::max(v.tip_overlap,v.heel_overlap),local);
    if (views && !closeup && k%ticks(.01)==0)
      views->save_capture(m,d,frames/(std::to_string(k/ticks(.01))+".ppm"),s.run.plate,
                          t,l.normal(),v.normal(),local,r.slip);
  }
  r.left_gap=std::min(a.tip,a.shaft)-Beam::allowance(dl.maximum());
  r.right_gap=std::min(b.tip,b.shaft)-Beam::allowance(dr.maximum());
  r.pair=a.pair;
  r.bend=std::max(dl.maximum(),dr.maximum());
  transfer.finish();
  if (placing) return {drop.row(r,carry),trace.str(),{}};
  if (carrying) return {carry.row(r,hold,arm.peak_speed()),trace.str(),{}};
  return {peeling?hold.row(r,loss):r.row(),trace.str(),release.str()};
}

using Key=std::tuple<std::string,int,double>;
std::set<Key> cases(const std::string& experiment) {
  if (experiment.starts_with("deposit")) return deposit::cases(experiment);
  if (experiment.starts_with("tray")) return tray::cases(experiment);
  if (experiment.starts_with("peel")) return peel::cases(experiment);
  std::set<Key> keys;
  if (experiment=="slipout") {
    for (auto name:{"smooth","legacy","stiff","fast","slow","quick","slow_new","firm",
                    "supported","open","nominal"}) keys.emplace(name,96,12.5e-6);
    return keys;
  }
  for (auto name:{"nominal","limit","edge"}) keys.emplace(name,96,report_step);
  if (experiment=="capture" || experiment=="handoff")
    for (auto name:{"open","smooth","supported","nominal"})
      keys.emplace(name,96,experiment=="capture"?12.5e-6:6.25e-6);
  if (experiment=="capture") {
    for (auto name:{"lower","higher","inward"}) keys.emplace(name,96,report_step);
  } else if (experiment=="handoff") {
    for (auto name:{"nominal","limit","edge"}) keys.emplace(name,192,report_step);
    for (auto name:{"half","limit_half","edge_half"}) keys.emplace(name,96,report_step);
  } else if (experiment=="timing") {
    for (auto name:{"nominal","limit","edge"})
      for (double dt:{50e-6,12.5e-6,6.25e-6}) keys.emplace(name,96,dt);
  } else if (experiment=="finest") {
    for (auto name:{"nominal","limit","edge"})
      for (double dt:{6.25e-6,3.125e-6}) keys.emplace(name,96,dt);
  } else throw std::runtime_error("Unknown experiment");
  return keys;
}

void review(const fs::path& dir) {
  std::ifstream in(dir/"validation.csv");
  std::string line;
  if (!std::getline(in,line)) throw std::runtime_error("Missing capture header");
  if (line==deposit::header) return deposit::review(in,dir);
  if (line==tray::header) return tray::review(in,dir);
  if (line==peel::header) return peel::review(in,dir);
  if (line!=columns) throw std::runtime_error("Bad capture header");
  std::set<Key> pending;
  std::vector<Result> results;
  bool passed=true,qualified=true;
  while (std::getline(in,line)) {
    std::replace(line.begin(),line.end(),',',' ');
    std::istringstream stream(line);
    Result r{};
    auto& c=r.run;
    std::string tool,extra;
    int shallow,radial,target,stiffness,tau,opening,valid,captured;
    if (!(stream>>c.plate>>tool>>c.experiment>>c.mode>>c.nodes>>c.dt>>shallow>>radial>>target
          >>stiffness>>tau>>opening>>r.picker_hold>>r.picker_slip>>r.start>>r.radius_at_start
          >>r.release>>r.load>>r.shared
          >>r.outer>>r.inner>>r.up>>r.residual>>r.held>>r.slip>>r.left_gap>>r.right_gap>>r.overlap
          >>r.tracking>>r.strain>>r.bend>>r.minimum>>r.peak_ms>>r.surface
          >>r.strikes>>r.pair>>r.faults>>valid>>captured) ||
        stream>>extra || tool!="hook" || (c.plate!="A" && c.plate!="B") || shallow!=c.shallow() ||
        radial!=c.radial() || target!=c.target() || stiffness!=c.pad_stiffness() ||
        tau!=c.pad_tau_us() || opening!=c.release_ms() || valid!=!r.faults || captured!=r.captured())
      throw std::runtime_error("Inconsistent result");
    if (results.empty()) {
      if (!c.film()) throw std::runtime_error("Wrong replay");
      pending=cases(c.experiment);
    } else if (c.plate!=results.front().run.plate || c.experiment!=results.front().run.experiment)
      throw std::runtime_error("Mixed trials");
    if (!pending.erase({c.mode,c.nodes,c.dt})) throw std::runtime_error("Unexpected trial");
    // Preserve all faults for the old response and the diagnostic probes.
    // Only the production response can qualify for the transfer.
    if (!c.probe()) {
      passed&=!r.faults;
      if (c.mode=="open" || c.smooth())
        qualified&=r.released() && r.load<0 && r.held<retention && !captured;
      else if (c.mode!="lower" && c.mode!="higher") qualified&=captured;
    }
    results.push_back(r);
  }
  if (results.empty() || !pending.empty()) throw std::runtime_error("Incomplete sweep");
  const auto& first=results.front();
  const auto& run=first.run;
  auto find=[&](const std::string& mode,double dt)->const Result& {
    for (const auto& row:results)
      if (row.run.mode==mode && row.run.nodes==96 && row.run.dt==dt) return row;
    throw std::runtime_error("Missing reference trial");
  };
  double worst=0,baseline=0;
  for (const auto& row:results) {
    const auto& c=row.run;
    if (c.mode=="open" || c.smooth() || c.mode=="lower" || c.mode=="higher" || c.mode=="inward")
      continue;
    if (c.dt==50e-6) {
      baseline=std::max(baseline,change(row,find(c.mode,6.25e-6)));
      continue;
    }
    // Compare the faster plate response with a matched supported stroke.
    const bool impact=c.mode=="supported";
    const auto base=c.mode=="half" || impact?"nominal":c.mode.substr(0,c.mode.find("_half"));
    const double step=impact || c.experiment=="slipout"?c.dt:report_step;
    worst=std::max(worst,change(find(base,step),row));
    if (c.experiment=="timing" && c.dt==6.25e-6)
      worst=std::max(worst,change(find(c.mode,12.5e-6),row));
    if (c.experiment=="finest" && c.dt==3.125e-6)
      worst=std::max(worst,change(find(c.mode,6.25e-6),row));
  }
  const auto outcome=first.faults?"invalid":first.captured()?"captured":"miss";
  std::ofstream out(dir/"summary.json");
  out.exceptions(std::ios::failbit|std::ios::badbit);
  out<<std::boolalpha<<std::setprecision(17)<<"{\"plate\":\""<<run.plate
     <<"\",\"tool\":\"hook\",\"experiment\":\""<<run.experiment
     <<"\",\"duration_s\":1.1,\"hold_start_s\":1.0,\"timestep_s\":"<<run.dt
     <<",\"trace_step_s\":"<<trace_step<<",\"mujoco_version\":\""
     <<mj_versionString()<<"\",\"replay_identical\":true,\"passed\":"<<passed
     <<",\"qualified\":"<<(passed && qualified && worst<.1)<<",\"outcome\":\""
     <<outcome<<"\",\"max_change\":";
  if (std::isfinite(worst)) out<<worst;
  else out<<"null";
  out<<",\"baseline_change\":";
  if (run.experiment=="timing" && std::isfinite(baseline)) out<<baseline;
  else out<<"null";
  out<<"}\n";
  out.close();
}

void test() {
  oring::patch::test_response();
  if (cases("slipout").size()!=11 || cases("capture").size()!=10 ||
      cases("handoff").size()!=13 || cases("timing").size()!=12 || cases("finest").size()!=9)
    throw std::runtime_error("Missing refinement");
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
  if (argc==2 && std::string_view(argv[1])=="--test-deposit") {
    deposit::test();
    oring::collection::test();
    return 0;
  }
  if (argc==2 && std::string_view(argv[1])=="--test-tray") { tray::test(); return 0; }
  if (argc==2 && std::string_view(argv[1])=="--test-peel") { peel::test(); return 0; }
  if (argc==2 && std::string_view(argv[1])=="--test") { test(); return 0; }
  if (argc==3 && std::string_view(argv[1])=="--review") { review(argv[2]); return 0; }
  const bool targets=argc>=2 && std::string_view(argv[1])=="--targets";
  if (targets && argc!=6)
    throw std::runtime_error("Usage: oring_capture --targets scene plate mode output.bin");
  const bool collect=argc>=8 && std::string_view(argv[7])=="--collect";
  if (!targets && ((collect?(argc!=9 && argc!=10):(argc!=7 && argc!=8)) || std::string_view(argv[4])!="hook"))
    throw std::runtime_error("Usage: oring_capture scene output plate hook experiment case [--collect seed] [frames]");
  auto model=oring::variation::load(argv[targets?2:1],collect?argv[6]:"");
  auto* m=model.get();
  const int floor=mj_name2id(m,mjOBJ_GEOM,"groove_floor");
  if (floor<0 || m->nflex!=1 || m->nu!=18 || m->flex_vertnum[0]!=m->flex_edgenum[0])
    throw std::runtime_error("Expected two driven clips");
  const Trial c{argv[3],targets?"deposit":argv[5],argv[targets?4:6],m->flex_vertnum[0],m->opt.timestep};
  const double center=m->geom_pos[3*floor+2]+m->geom_size[3*floor+2]+section;
  const bool standard=c.nodes==96 && c.dt==report_step;
  const bool valid=targets ? standard && outward(c.mode) :
      (collect && standard && c.experiment=="deposit" && pilot(c.mode)) ||
      cases(c.experiment).contains({c.mode,c.nodes,c.dt});
  if ((c.plate!="A" && c.plate!="B") || !valid ||
      std::abs(center+section-(c.plate=="A"?.00883:.00833))>1e-9 ||
      std::abs(m->flex_radius[0]-section)>1e-10) throw std::runtime_error("Wrong trial or fixture");
  // Match the response across the machined groove. A loose ring can
  // strike the walls as well as the floor. Compare the control group
  // against an unmodified fixture at the same step.
  if (c.impact()) {
    const int plate=mj_name2id(m,mjOBJ_BODY,"plate");
    if (c.dt>12.5e-6 || plate<=0 || m->geom_bodyid[floor]!=plate)
      throw std::runtime_error("Unexpected impact settings");
    for (int g=0;g<m->ngeom;++g) if (m->geom_bodyid[g]==plate) {
      m->geom_priority[g]=1;
      m->geom_solref[mjNREF*g]=35e-6;
    }
  }
  if (c.peel()) {
    if (m->opt.cone!=mjCONE_ELLIPTIC) throw std::runtime_error("Expected elliptic friction");
    m->opt.impratio=c.impedance_ratio();
    // Isolate the landing surface. Keep both groove walls, the ring and
    // the pads identical in each matched timestep comparison.
    if (c.floor_tau_us()!=300) {
      const double tau=c.floor_tau_us()*1e-6;
      if (tau<2*c.dt) throw std::runtime_error("Underresolved floor response");
      m->geom_priority[floor]=1;
      m->geom_solref[mjNREF*floor]=tau;
    }
  }
  Clip left(m,false,false,"left_",c.peel()?c.response():oring::patch::Response{}),
       right(m,true,c.smooth(),"right_",c.response(),c.peel());
  std::unique_ptr<mjData,decltype(&mj_deleteData)> d(mj_makeData(m),mj_deleteData);
  if (!d) throw std::runtime_error("Missing state");
  if (targets) {
    write_targets(m,d.get(),{c,center},argv[5]);
    return 0;
  }
  const bool record=argc==8;
  const fs::path dir=argv[2],frames=record?argv[7]:"",csv=dir/"validation.csv";
  if (collect) {
    oring::collection::scene(m,c,dir,argv[8]);
    oring::collection::Episode episode(m,c,dir,argc==10?argv[9]:"");
    const auto sample=simulate(m,d.get(),left,right,{c,center},false,nullptr,{},&episode);
    episode.check();
    std::ofstream result(csv);
    result.exceptions(std::ios::failbit|std::ios::badbit);
    result<<deposit::header<<'\n'<<sample.row;
    result.close();
    return 0;
  }
  std::unique_ptr<oring::ContactViews> views;
  if (record) {
    if (!c.film() || fs::exists(csv) || !fs::create_directory(frames))
      throw std::runtime_error("Invalid recording");
    views=std::make_unique<oring::ContactViews>(m);
  }
  const Script script{c,center};
  const auto sample=simulate(m,d.get(),left,right,script,record,views.get(),frames);
  if (record) {
    if (sample!=simulate(m,d.get(),left,right,script,true,nullptr,frames))
      throw std::runtime_error("Reset replay changed");
    if (!(std::ofstream(dir/"trajectory.csv")<<sample.trace) ||
        !(std::ofstream(csv)<<(c.deposit()?deposit::header:c.tray()?tray::header:c.peel()?peel::header:columns)<<'\n'))
      throw std::runtime_error("Cannot write recording");
  }
  if (c.release_trace() && !(std::ofstream(dir/"release.csv")<<sample.release))
    throw std::runtime_error("Cannot write release trace");
  if (!fs::exists(csv) || !(std::ofstream(csv,std::ios::app)<<sample.row))
    throw std::runtime_error("Cannot write trial");
  return 0;
} catch (const std::exception& e) {
  std::cerr<<e.what()<<'\n';
  return 1;
}
