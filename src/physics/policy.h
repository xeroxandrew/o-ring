#pragma once
#include "clearance.h"
#include "deposit.h"
#include "../robotics/contact.h"
#include <array>
#include <deque>
#include <iomanip>
#include <ostream>
#include <sstream>

namespace oring::policy {

inline std::string contact_pair(const mjModel* m,int a,int b) {
  auto surface=[&](int g)->std::string {
    if (g<0) return "ring";
    if (const auto* name=mj_id2name(m,mjOBJ_GEOM,g)) return name;
    const auto* body=mj_id2name(m,mjOBJ_BODY,m->geom_bodyid[g]);
    return std::string(body?body:"body")+"_geom_"+std::to_string(g);
  };
  return surface(a)+" / "+surface(b);
}

// All quantities here are evaluator-only. The policy receives RGB and joints.
struct Evidence {
  bool picker=false, both=false, separate=false, empty=false;
  double rise=0, lip=0, inside=0, rim=0, below=0;
  double left=0, right=0, top=0, speed=0, vz=0, support=0;
};

// The script's timestamps cannot score a controller that chooses its own
// timing. Restart the retention clock on a missed sample or excessive slip.
class Sequence {
  double holding=-1, shared=-1;
  double reference=0, left_release=0, right_release=0, sum=0;
  bool landed=false;
  std::deque<double> support;

 protected:
  static constexpr double dt=6.25e-6;
  int hold_samples;  // settling occurs after the initial refined interval

 public:
  explicit Sequence(int factor=1):hold_samples(16000*factor+1) {}
  std::string stop;
  bool engaged=false, lifted=false, retained=false, captured=false, cleared=false;
  bool arrived=false, released=false, deposited=false;

  void observe(const Evidence& e,double t) {
    if (!stop.empty()) return;
    deposited=false;
    engaged|=e.picker;
    const bool up=e.picker && e.rise>=extraction::retention;
    lifted|=up;
    const double relative=e.rise-e.left;
    if (!up || reference-relative>.0001) holding=-1;
    if (up && holding<0) { holding=t; reference=relative; }
    if (!e.both) shared=-1;
    else if (shared<0) shared=t;
    const bool held=holding>=0 && t-holding>=.100-1e-12;
    retained|=held;
    captured|=held && shared>=0 && t-shared>=.010-1e-12;
    if (captured && !arrived && (!e.both || !up)) { stop="grip_loss"; return; }
    cleared|=captured && e.lip>=.0005 && e.empty;
    if (cleared && !arrived && e.lip<.0005) { stop="grip_loss"; return; }
    arrived|=cleared && e.inside>=.002 && e.rim>=.002;
    if (arrived && e.inside<.002) { stop="tray_margin"; return; }
    if (e.support>extraction::loaded && !landed) {
      if (!released || e.vz>=0) { stop="premature_landing"; return; }
      landed=true;
    }
    if (!released && arrived && e.separate) {
      released=true;
      left_release=e.left;
      right_release=e.right;
    }
    if (released && !e.separate) { stop="recontact"; return; }
    if (!landed) return;

    // Accumulate the last continuous 100 ms, never disjoint quiet intervals.
    if (!e.empty || e.below<.002 || e.speed>.005 ||
        std::min(e.left-left_release,e.right-right_release)<.010 ||
        std::min(e.left,e.right)-e.top<.010) {
      support.clear();
      sum=0;
      return;
    }
    support.push_back(e.support);
    sum+=e.support;
    if (int(support.size())>hold_samples) { sum-=support.front(); support.pop_front(); }
    deposited=int(support.size())==hold_samples &&
              std::abs(sum/hold_samples-deposit::weight)<=.05*deposit::weight;
  }
};

// The swept tip and shaft minima and peak blade bend need not coincide.
// Record when their combined bound first reaches its final value.
struct Margin {
  double tip=0,shaft=0,allowance=0,value=0,time=-1;

  double observe(double tip_min,double shaft_min,double peak_bend,double t) {
    tip=tip_min;
    shaft=shaft_min;
    allowance=extraction::Beam::allowance(peak_bend);
    const double next=std::min(tip,shaft)-allowance;
    if (time<0 || next<value) time=t;
    value=next;
    return value;
  }

  void write(std::ostream& out,const char* side) const {
    if (time<0 || !std::isfinite(tip+shaft+allowance+value+time))
      throw std::runtime_error("Missing plate clearance measurement");
    out<<side<<','<<tip<<','<<shaft<<','<<allowance<<','<<value<<','<<time<<'\n';
  }
};

// Score the entire lift on the material held when seating ended. The
// general sequence scorer can start a new hold after a regrip.
struct LiftScore {
  int node=-1, samples=0, hold_samples=0, tail=0, last=0;
  int cross_step=-1, left_loss_step=-1, right_loss_step=-1;
  double peak=0, held=0, crossing=0, hold_start=0, slip=0, hold_slip=0;

  void sample(int step,int first,int hold,int material,const mjtNum* vertices,double center,
              double pad_z,const std::array<double,4>& pads) {
    if(step<first) return;
    if(step!=first+samples || hold<=first) throw std::runtime_error("Discontinuous lift samples");
    if(!samples) node=material;
    // Poses and loads refer to the same solve. A lost and reacquired
    // picker must never change the node, even for the slip diagnostic.
    const double rise=node<0?0:vertices[3*node+2]-center;
    const double relative=node<0?0:rise-pad_z;
    if(!std::isfinite(relative)) throw std::runtime_error("Invalid lift measurement");
    const bool picker=pads[0]>extraction::loaded && pads[1]>extraction::loaded;
    const bool receiver=pads[2]>extraction::loaded && pads[3]>extraction::loaded;
    last=step+1;
    if(!picker && left_loss_step<0) left_loss_step=last;
    if(!receiver && right_loss_step<0) right_loss_step=last;
    // A free rebound after losing the picker is not a loaded lift.
    if(picker && node>=0) peak=samples?std::max(peak,rise):rise;
    ++samples;
    const bool up=picker && rise>=extraction::retention;
    if(up && cross_step<0) {
      cross_step=last;
      crossing=relative;
    }
    if(cross_step>=0) slip=std::max(slip,crossing-relative);
    if(step<hold) return;
    if(!hold_samples) hold_start=relative;
    held=hold_samples?std::min(held,rise):rise;
    ++hold_samples;
    hold_slip=std::max(hold_slip,hold_start-relative);
    tail=up && receiver?tail+1:0;
  }

  int loss_step() const {
    return left_loss_step<0?right_loss_step:right_loss_step<0?left_loss_step:
           std::min(left_loss_step,right_loss_step);
  }
  bool loaded() const { return samples && loss_step()<0; }
  // A hold is measured between its first and last qualifying poses.
  double duration(double dt) const { return std::max(0,tail-1)*dt; }
  bool passed(int steps,bool complete,double dt) const {
    return complete && last==steps && loaded() && node>=0 && cross_step>=0 &&
           held>=extraction::retention && duration(dt)>=.100-1e-12 &&
           slip<=.0001 && hold_slip<=.0001;
  }
  std::string row(int steps,bool complete,double dt) const {
    std::ostringstream out;
    out<<"node,samples,hold_samples,cross_step,loss_step,left_loss_step,right_loss_step,"
         "peak_m,held_m,slip_m,hold_slip_m,hold_s,loaded,passed\n"
       <<std::setprecision(17)<<node<<','<<samples<<','<<hold_samples<<','<<cross_step<<','
       <<loss_step()<<','<<left_loss_step<<','<<right_loss_step<<','<<peak<<','<<held<<','
       <<slip<<','<<hold_slip<<','<<duration(dt)<<','<<loaded()<<','<<passed(steps,complete,dt)<<'\n';
    return out.str();
  }
};

class Extraction : public Sequence {
  struct Side {
    extraction::Blades blade;
    extraction::Deflection deflection;
    extraction::Pads pads;
    extraction::Clearance clearance;
    Margin margin;
    int fingers[2], slides[2], joints[6];

    Side(mjModel* m,const std::string& prefix,patch::Response response)
        : blade(m,{},prefix),pads(m,true,false,true,prefix,response),clearance(m,prefix) {
      auto joint=[&](std::string suffix) {
        const int id=mj_name2id(m,mjOBJ_JOINT,(prefix+suffix).c_str());
        if (id<0) throw std::runtime_error("Missing policy joint");
        return id;
      };
      fingers[0]=m->jnt_qposadr[joint("left_finger")];
      fingers[1]=m->jnt_qposadr[joint("right_finger")];
      slides[0]=joint("outer_slide");
      slides[1]=joint("inner_slide");
      for (int i=0;i<6;++i) joints[i]=joint("joint"+std::to_string(i+1));
      if (clearance.tip_geom<0) throw std::runtime_error("Expected spherical clip tips");
    }

    double height(const mjData* d) const {
      return std::min(d->geom_xpos[3*clearance.tip_geom+2],d->geom_xpos[3*pads.inner()+2])-.000070;
    }

    double measure(const extraction::Clearance& sweep,double t) {
      return margin.observe(sweep.tip,sweep.shaft,deflection.maximum(),t);
    }

    std::string guard(const mjModel* m,const mjData* d,int& stopped_slide) const {
      if (deflection.maximum()>=.035*extraction::Beam::arm) return "invalid_bend";
      for (int j:slides) {
        const double q=d->qpos[m->jnt_qposadr[j]];
        if (!(q>m->jnt_range[2*j] && q<m->jnt_range[2*j+1])) {
          stopped_slide=j;
          return "slide_limit";
        }
      }
      if (std::abs(d->qpos[fingers[0]]-d->qpos[fingers[1]])>.0015) return "finger_mismatch";
      for (int j:joints) {
        const double q=d->qpos[m->jnt_qposadr[j]], v=d->qvel[m->jnt_dofadr[j]];
        if (!(q>=m->jnt_range[2*j] && q<=m->jnt_range[2*j+1] && std::abs(v)<2))
          return "joint_limit";
      }
      return {};
    }
  };

  mjModel* m;
  const int nodes;
  capture::Trial trial;
  Side left,right;
  tray::Opening opening;
  deposit::Motion motion;
  int base,material=-1;
  double center;
  LiftScore lift;

  deposit::Inspection inspect(const mjData* d) const {
    const auto& groove=left.clearance.plate;
    return {d->flexvert_xpos,nodes,groove.floor,groove.center_x};
  }

 public:
  int hits=0;
  int stopped_slide=-1;
  std::array<double,4> pad_loads{};
  double peak_n=0, overlap=0, gap=1;

  Extraction(mjModel* model,mjData* d,const std::string& plate,int factor,int n=96,bool shifted=false,
             const std::string& placement="nominal",bool matched=false)
      : Sequence(factor),m(model),nodes(n),
        trial{plate,"deposit",shifted && placement=="nominal"?"half":placement,nodes,capture::report_step},
        left(m,"left_",trial.response()),right(m,"right_",trial.response()) {
    center=left.clearance.plate.floor+capture::section;
    if ((plate!="A" && plate!="B") || (nodes!=96 && nodes!=144 && nodes!=192) ||
        m->nflex!=1 || m->flex_vertnum[0]!=nodes ||
        m->flex_edgenum[0]!=nodes || m->nu!=18 || m->opt.cone!=mjCONE_ELLIPTIC ||
        std::abs(m->flex_radius[0]-capture::section)>1e-10 ||
        std::abs(center+capture::section-(plate=="A"?.00883:.00833))>1e-9)
      throw std::runtime_error("Unexpected policy fixture");
    // ContactDrive estimates the initial servo input by finite differences.
    // Paired replays share the baseline reset before subdividing its steps.
    m->opt.timestep=matched?dt:dt/factor;
    m->opt.impratio=trial.impedance_ratio();
    base=deposit::configure(m,trial);
    mj_resetData(m,d);
    // Use the same initial pose as the scripted trial. No trajectory or
    // opening commands from the script survive into the rollout.
    const capture::Script initial{trial,center};
    ContactDrive reset(m,d,center+capture::section,79,false,
                       [&](double t){return initial.picker(t);},.30,
                       [&](double t){return initial.receiver(t);},55);
    opening=tray::Opening::from(m,d);
    const double dx=left.clearance.plate.center_x;
    const double phase=std::atan2(d->flexvert_xpos[1],d->flexvert_xpos[0]-dx);
    if (std::abs(phase-(shifted?std::numbers::pi/nodes:0))>1e-8)
      throw std::runtime_error("Unexpected ring mesh phase");
    if (dx!=0) {
      // The approach stays in world coordinates. Check the physical sites
      // after ContactDrive has reset the joints, independently of its IK.
      const double z=center+.00116;
      const mjtNum picker[]{-capture::radius-trial.radial()*1e-6,0,z+trial.shallow()*1e-6};
      const mjtNum receiver[]{capture::radius,0,z};
      if (!(mju_dist3(picker,d->site_xpos+3*left.clearance.site)<1e-7 &&
            mju_dist3(receiver,d->site_xpos+3*right.clearance.site)<1e-7))
        throw std::runtime_error("Arms followed the shifted plate");
      for (int i=0;i<nodes;++i) {
        const double angle=2*std::numbers::pi*i/nodes;
        const mjtNum target[]{dx+capture::radius*std::cos(angle),capture::radius*std::sin(angle),center};
        if (!(mju_dist3(target,d->flexvert_xpos+3*i)<1e-12))
          throw std::runtime_error("Ring not seated on shifted plate");
      }
    }
    hits=inspect(d).hits;
    if (hits!=128) throw std::runtime_error("Incomplete initial groove occupancy");
    if (matched) m->opt.timestep=dt/factor;
  }

  void initial_margins(const mjData* d) {
    // Keep a measurement even if the solver fails on its first step.
    // A copy leaves the guard's swept history untouched.
    for (auto* side:{&left,&right}) {
      auto initial_sweep=side->clearance;
      initial_sweep.sample(m,d,0.);
      side->measure(initial_sweep,0.);
    }
    gap=std::min(left.margin.value,right.margin.value);
  }

  std::array<double,2> margins() const { return {left.margin.value,right.margin.value}; }

  const Margin& left_margin() const { return left.margin; }
  const extraction::Deflection& left_bend() const { return left.deflection; }

  void sample_lift(const mjData* d,int step,int first,int hold) {
    lift.sample(step,first,hold,material,d->flexvert_xpos,center,left.height(d),pad_loads);
  }
  std::string lift_row(int steps,bool complete,double dt) const {
    return lift.row(steps,complete,dt);
  }

  void write_margins(std::ostream& out) const {
    out<<"side,tip_m,shaft_m,allowance_m,margin_m,time_s\n"<<std::setprecision(17);
    left.margin.write(out,"left");
    right.margin.write(out,"right");
  }

  // After step2 these derived poses still describe the solve that produced
  // the pad loads. Reading them leaves the next servo's friction state intact.
  void write_path(std::ostream& out,const mjData* d) const {
    auto xyz=[&](const mjtNum* p) {
      for(int i=0;i<3;++i) out<<','<<p[i];
    };
    int load=0;
    for(const auto* side:{&left,&right}) {
      const auto& sweep=side->clearance;
      const auto& bound=side->margin;
      if(bound.time<0) throw std::runtime_error("Missing tool path margin");
      // The tool site is fixed to the mount. The two pads can move
      // independently through the slides and blade hinges.
      xyz(d->site_xpos+3*sweep.site);
      mjtNum rotation[4];
      mju_mat2Quat(rotation,d->site_xmat+9*sweep.site);
      for(double v:rotation) out<<','<<v;
      xyz(d->geom_xpos+3*sweep.tip_geom);
      xyz(d->geom_xpos+3*side->pads.inner());
      out<<','<<bound.tip<<','<<bound.shaft<<','<<bound.allowance<<','<<bound.value
         <<','<<pad_loads[load]<<','<<pad_loads[load+1];
      load+=2;
    }
  }

  void prepare(mjData* d) {
    motion={};
    motion.read(m,d);
    for (auto* side:{&left,&right}) {
      side->blade.sample(m,d,side->deflection,false);
      side->pads.prepare(d);
      if (side->pads.max_impedance()>=.9999) stop="invalid_impedance";
    }
  }

  void sample(mjData* d,double t) {
    deposited=false;
    pad_loads={};
    if (!stop.empty()) return;
    for (const auto& w:d->warning) if (w.number) { stop="invalid_solver"; return; }
    left.clearance.sample(m,d,t);
    right.clearance.sample(m,d,t);
    const auto l=left.pads.measure(m,d,&right.pads,base), r=right.pads.measure(m,d,&left.pads,base);
    pad_loads={l.tip,l.heel,r.tip,r.heel};
    const double force=std::max({l.tip,l.heel,r.tip,r.heel});
    peak_n=std::max(peak_n,force);
    overlap=std::max(overlap,l.overlap);
    gap=std::min(left.measure(left.clearance,t),right.measure(right.clearance,t));
    if (l.strike) { stop="rigid_contact"; return; }
    if (gap<=0) { stop="plate_clearance"; return; }
    if (l.other || r.other) { stop="unexpected_contact"; return; }
    if (overlap>=5e-6) { stop="invalid_overlap"; return; }
    for (int i=0;i<nodes;++i) {
      if (!(std::abs(d->flexedge_length[i]/m->flexedge_length0[i]-1)<.05)) {
        stop="invalid_strain"; return;
      }
    }
    for (auto* side:{&left,&right}) {
      stop=side->guard(m,d,stopped_slide);
      if (!stop.empty()) return;
    }
    const auto* v=d->flexvert_xpos;
    Evidence e;
    e.picker=std::min(l.tip,l.heel)>extraction::loaded;
    e.both=e.picker && std::min(r.tip,r.heel)>extraction::loaded;
    e.separate=force<=extraction::loaded &&
               std::max({l.tip_overlap,l.heel_overlap,r.tip_overlap,r.heel_overlap})<=0;
    // Follow one material point through the hold, even if a different
    // segment becomes closer to the picker later.
    if (!e.picker) material=-1;
    else if (material<0) {
      const auto* tip=d->site_xpos+3*left.clearance.site;
      double best=std::numeric_limits<double>::infinity();
      for (int i=0;i<nodes;++i) {
        const double distance=mju_dist3(v+3*i,tip);
        if (distance<best) { best=distance; material=i; }
      }
    }
    e.rise=material<0?0:v[3*material+2]-center;
    const auto p=opening.measure(v,nodes);
    e.lip=p.bottom-.008;
    e.inside=p.inside;
    e.rim=p.rim;
    e.below=opening.top-motion.top;
    e.left=left.height(d);
    e.right=right.height(d);
    // Whole-ring clearance is impossible while any segment is under
    // the lip. Once clear, test the groove on every step through landing.
    if (e.lip>=.0005 || cleared) {
      const auto scan=inspect(d);
      e.empty=scan.clear && !scan.hits;
    }
    e.top=motion.top;
    e.speed=motion.speed;
    e.vz=motion.vz;
    deposit::Reaction reaction;
    reaction.read(m,d,base);
    e.support=reaction.up;
    observe(e,t);
  }

  void finish(const mjData* d) {
    hits=inspect(d).hits;
  }

  // Read the active constraint before forward kinematics refreshes contacts.
  std::string stop_pair(const mjData* d) const {
    if (stop!="invalid_overlap" && stop!="rigid_contact") return "none";
    for (int i=0;i<d->ncon;++i) {
      const auto& c=d->contact[i];
      if (c.efc_address<0) continue;
      if (stop=="invalid_overlap" ? -c.dist==overlap : c.geom[0]>=0 && c.geom[1]>=0)
        return contact_pair(m,c.geom[0],c.geom[1]);
    }
    throw std::runtime_error("Missing guard contact");
  }
};

inline void test_holds(int factor) {
  Sequence s(factor);
  Evidence e;
  e.picker=e.both=true;
  e.rise=.001;
  const double step=6.25e-6/factor;
  int i=0;
  // A fine first command must not shorten either hold.
  for (int j=0;j<5333*16*factor;++j) s.observe(e,j*step/16);
  for (i=5333*factor;i<16000*factor;++i) s.observe(e,i*step);
  if (s.retained || s.captured) throw std::runtime_error("Early retention");
  s.observe(e,i++*step);
  if (!s.captured || s.cleared) throw std::runtime_error("Missing capture");
  e.lip=e.inside=e.rim=.003;
  e.empty=true;
  s.observe(e,i++*step);
  if (!s.arrived || s.deposited) throw std::runtime_error("Arrival is not deposit");
  e.picker=e.both=false;
  e.separate=true;
  s.observe(e,i++*step);
  Sequence regrip=s;
  auto touch=e;
  touch.separate=false;
  regrip.observe(touch,i*step);
  if (regrip.stop!="recontact") throw std::runtime_error("Missed recontact");
  e.support=deposit::weight;
  e.below=.003;
  e.vz=-.1;
  s.observe(e,i++*step);
  e.vz=0;
  e.left=e.right=.012;
  for (int j=0;j<16000*factor;++j) s.observe(e,i++*step);
  if (s.deposited) throw std::runtime_error("Early deposit");
  s.observe(e,i++*step);
  if (!s.deposited) throw std::runtime_error("Missing deposit");
  e.empty=false;
  s.observe(e,i++*step);
  if (s.deposited) throw std::runtime_error("False clear");
}

inline void test_lift_retention() {
  constexpr double dt=.001;
  const auto run=[](int loss=-1,int low=-1,int slide=-1,int dip=-1) {
    LiftScore score;
    for(int i=0;i<=110;++i) {
      std::array<double,4> pads{1.,1.,1.,1.};
      if(i==loss) pads[1]=extraction::loaded;
      if(i==low) pads[2]=extraction::loaded;
      const double rise=i<7?0:i==loss?.003:i==dip?.00049:.001;
      const mjtNum vertices[]{0,0,.002,0,0,rise};
      // After a loss the ordinary picker tracker follows another node.
      const int material=loss<0 || i<loss?1:i==loss?-1:0;
      score.sample(i,5,10,material,vertices,0,rise+(i==slide?.00011:0),pads);
    }
    return score;
  };
  const auto good=run();
  if(!good.passed(111,true,dt) || good.passed(111,false,dt) || good.passed(112,true,dt) ||
     good.passed(111,true,dt*.99) || good.cross_step!=8 || good.hold_samples!=101 ||
     good.samples!=106 || good.loss_step()!=-1 || good.node!=1 || good.held!=.001)
    throw std::runtime_error("Incorrect lift duration or guard handling");
  const auto regrip=run(9,8),late=run(-1,110);
  if(regrip.passed(111,true,dt) || regrip.node!=1 || regrip.peak!=.001 ||
     regrip.left_loss_step!=10 || regrip.right_loss_step!=9 || regrip.loss_step()!=9 ||
     late.passed(111,true,dt) || late.duration(dt)!=0 || late.left_loss_step!=-1)
    throw std::runtime_error("Lost a grip interruption");
  const auto early=run(-1,-1,8),hold=run(-1,-1,20);
  if(early.passed(111,true,dt) || early.slip<=.0001 || early.hold_slip!=0 ||
     hold.passed(111,true,dt) || hold.hold_slip<=.0001)
    throw std::runtime_error("Lost peak slip during lift or hold");
  const auto dipped=run(-1,-1,-1,20);
  if(dipped.passed(111,true,dt) || dipped.held>=extraction::retention || dipped.tail!=90 ||
     dipped.slip!=0 || !dipped.loaded())
    throw std::runtime_error("Accepted a height interruption under load");
  const auto absent=run(5);
  if(absent.node!=-1 || absent.cross_step!=-1 || absent.hold_slip || absent.peak || absent.held)
    throw std::runtime_error("Reported motion without an initial material point");
}

inline void test_score() {
  for (int factor:{1,2,4}) test_holds(factor);
  Margin margin;
  margin.observe(8e-6,9e-6,0.,0.);
  margin.observe(8e-6,7e-6,0.,.1);
  margin.observe(8e-6,7e-6,13.5e-6,.2);
  margin.observe(7.5e-6,7e-6,13.5e-6,.3);
  if (margin.time!=.2 || margin.tip!=7.5e-6 || std::abs(margin.value-5e-6)>1e-15)
    throw std::runtime_error("Incorrect first minimum clearance time");
}
}  // namespace oring::policy
