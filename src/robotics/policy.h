#pragma once

#include <mujoco/mujoco.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>

namespace oring::policy {
using State = std::array<float,14>;
using Chunk = std::array<State,16>;

// Round each frame from episode start. A fixed integer period drifts at 30 Hz.
inline int tick(int frame,double dt) {
  if (frame<0 || !std::isfinite(dt) || dt<=0 || dt>1./30)
    throw std::runtime_error("Invalid policy clock");
  const double k=frame/(30*dt);
  if (k>std::numeric_limits<int>::max()) throw std::runtime_error("Policy clock overflow");
  return static_cast<int>(std::lround(k));
}

class Joints {
  static constexpr double rail=.0475, opening=.000380, spring=51, rate=1.5;
  struct Side {
    int joint[6],drive[6],aperture[2],motor[2],grip;
  };
  const mjModel* m;
  bool clip,ready=false;
  std::array<Side,2> sides{};
  // Keep the integrator in double precision even on 6.25 us steps.
  std::array<double,14> reference{};

  int find(mjtObj kind,const std::string& name) const {
    const int id=mj_name2id(m,kind,name.c_str());
    if (id<0) throw std::runtime_error("Missing YAM component "+name);
    return id;
  }

 public:
  bool limited=false, slewed=false;

  Joints(const mjModel* model,bool clips) : m(model),clip(clips) {
    if (!m || m->nu!=(clip?18:14)) throw std::runtime_error("Unexpected policy drives");
    for (int i=0;i<2;++i) {
      const std::string p=i?"right_":"left_";
      auto& s=sides[i];
      for (int j=0;j<6;++j) {
        const auto name=p+"joint"+std::to_string(j+1);
        const int k=s.joint[j]=find(mjOBJ_JOINT,name);
        const int a=s.drive[j]=find(mjOBJ_ACTUATOR,name);
        if (m->jnt_type[k]!=mjJNT_HINGE || m->actuator_trnid[2*a]!=k ||
            !m->jnt_limited[k] || !m->actuator_ctrllimited[a] || !m->actuator_forcelimited[a] ||
            !(m->actuator_gainprm[mjNGAIN*a]>0))
          throw std::runtime_error("Expected a bounded YAM joint servo");
      }
      s.grip=find(mjOBJ_ACTUATOR,p+"gripper");
      for (int j=0;j<2;++j) {
        const auto name=p+(clip?(j?"inner_slide":"outer_slide"):(j?"right_finger":"left_finger"));
        const int k=find(mjOBJ_JOINT,name);
        if (m->jnt_type[k]!=mjJNT_SLIDE) throw std::runtime_error("Expected a linear gripper");
        s.aperture[j]=m->jnt_qposadr[k];
        if (!clip) continue;
        const int a=s.motor[j]=find(mjOBJ_ACTUATOR,name+"_open");
        if (m->actuator_trnid[2*a]!=k || m->jnt_stiffness[k]!=spring ||
            !m->actuator_forcelimited[a] || m->actuator_forcerange[2*a]!=0 ||
            m->actuator_forcerange[2*a+1]!=.020)
          throw std::runtime_error("Unexpected clip drive");
      }
    }
  }

  State read(const mjData* d) const {
    State q{};
    for (int i=0;i<2;++i) {
      const auto& s=sides[i];
      for (int j=0;j<6;++j) q[7*i+j]=d->qpos[m->jnt_qposadr[s.joint[j]]];
      const double gap=(d->qpos[s.aperture[0]]+d->qpos[s.aperture[1]])/2;
      if (!std::isfinite(gap)) throw std::runtime_error("Invalid gripper state");
      q[7*i+6]=std::clamp(gap/(clip?opening:rail),0.,1.);
    }
    for (float x:q) if (!std::isfinite(x)) throw std::runtime_error("Invalid arm state");
    return q;
  }

  void reset(mjData* d) {
    const auto q=read(d);
    std::copy(q.begin(),q.end(),reference.begin());
    limited=slewed=false;
    ready=true;
  }

  State applied() const {
    State q{};
    std::copy(reference.begin(),reference.end(),q.begin());
    return q;
  }

  // Absolute joint targets in radians. Motor offsets compensate the unloaded
  // arm bias only. Contact forces never enter the target or the observation.
  void command(mjData* d,const State& target,double dt) {
    if (!ready || !(dt>0 && dt<=1./30)) throw std::runtime_error("Invalid policy step");
    for (float x:target) if (!std::isfinite(x)) throw std::runtime_error("Invalid policy action");
    limited=slewed=false;
    const double step=rate*dt;
    for (int i=0;i<2;++i) {
      const auto& s=sides[i];
      for (int j=0;j<6;++j) {
        const int k=s.joint[j],a=s.drive[j],v=m->jnt_dofadr[k],slot=7*i+j;
        const auto* r=m->jnt_range+2*k;
        const auto* c=m->actuator_ctrlrange+2*a;
        const double bias=(d->qfrc_bias[v]-d->qfrc_gravcomp[v])/m->actuator_gainprm[mjNGAIN*a];
        const double lo=std::max(r[0],c[0]-bias),hi=std::min(r[1],c[1]-bias);
        if (!std::isfinite(bias) || lo>hi) throw std::runtime_error("Invalid servo range");
        const double goal=std::clamp<double>(target[slot],lo,hi);
        limited|=goal!=target[slot];
        const double delta=goal-reference[slot];
        slewed|=std::abs(delta)>step;
        reference[slot]+=std::clamp(delta,-step,step);
        const double change=reference[slot]+bias-d->ctrl[a];
        d->ctrl[a]=std::clamp(d->ctrl[a]+std::clamp(change,-step,step),c[0],c[1]);
      }
      const int slot=7*i+6;
      const double g=reference[slot]=std::clamp<double>(target[slot],0.,1.);
      limited|=g!=target[slot];
      // In the opposed fixture the standard fingers hold the mount. Both
      // slides of its clip open independently against passive return springs.
      d->ctrl[s.grip]=rail*(clip?.45:g);
      if (clip) for (int a:s.motor) d->ctrl[a]=spring*opening*g;
    }
  }
};

inline void test_policy() {
  if (tick(1,25e-6)!=1333 || tick(2,25e-6)!=2667 || tick(30,25e-6)!=40000 ||
      tick(141,6.25e-6)!=752000) throw std::runtime_error("Policy frame drift");

  // Deliberately put the right side first and interleave finger actuators.
  for (bool clip:{false,true}) {
    std::ostringstream joints,drives;
    for (std::string p:{"right_","left_"}) {
      auto axis=[&](std::string name,bool slide) {
        joints<<"<body><joint name='"<<p<<name<<"' type='"<<(slide?"slide":"hinge")
              <<"' limited='true' range='-1 1' stiffness='51'/><geom size='.01'/></body>";
      };
      axis("left_finger",true);
      axis("right_finger",true);
      drives<<"<position name='"<<p<<"gripper' joint='"<<p<<"left_finger'/>";
      if (clip) for (std::string name:{"inner_slide","outer_slide"}) {
        axis(name,true);
        drives<<"<motor name='"<<p<<name<<"_open' joint='"<<p<<name
              <<"' forcelimited='true' forcerange='0 .020'/>";
      }
      for (int j=6;j>0;--j) {
        axis("joint"+std::to_string(j),false);
        drives<<"<position name='"<<p<<"joint"<<j<<"' joint='"<<p<<"joint"<<j
              <<"' ctrllimited='true' ctrlrange='-1 1' forcelimited='true' forcerange='-1 1'/>";
      }
    }
    auto xml="<mujoco><compiler angle='radian'/><worldbody>"+joints.str()+
             "</worldbody><actuator>"+drives.str()+"</actuator></mujoco>";
    char error[1024]{};
    std::unique_ptr<mjSpec,decltype(&mj_deleteSpec)> spec(
        mj_parseXMLString(xml.c_str(),nullptr,error,sizeof(error)),mj_deleteSpec);
    if (!spec) throw std::runtime_error(error);
    std::unique_ptr<mjModel,decltype(&mj_deleteModel)> model(mj_compile(spec.get(),nullptr),mj_deleteModel);
    auto* m=model.get();
    Joints control(m,clip);
    std::unique_ptr<mjData,decltype(&mj_deleteData)> state(mj_makeData(m),mj_deleteData);
    auto* d=state.get();
    if (!d) throw std::runtime_error("No test state");
    auto set=[&](const char* name,double q) {
      d->qpos[m->jnt_qposadr[mj_name2id(m,mjOBJ_JOINT,name)]]=q;
    };
    set("left_joint2",.25);
    set("right_joint5",-.5);
    set(clip?"right_outer_slide":"right_left_finger",clip?.00038:.0475);
    control.reset(d);
    auto action=control.read(d);
    if (action[1]!=.25f || action[11]!=-.5f || action[6]!=0 || action[13]!=.5f)
      throw std::runtime_error("Wrong joint order");
    action[0]=.1f;
    action[6]=1;
    control.command(d,action,.001);
    auto motor=[&](const char* name) { return d->ctrl[mj_name2id(m,mjOBJ_ACTUATOR,name)]; };
    if (control.limited || !control.slewed || std::abs(motor("left_joint1")-.0015)>1e-10 ||
        std::abs(motor("left_gripper")-.0475*(clip?.45:1))>1e-10 ||
        (clip && (std::abs(motor("left_inner_slide_open")-.01938)>1e-10 ||
                  std::abs(motor("right_outer_slide_open")-.00969)>1e-10)))
      throw std::runtime_error("Wrong policy command");
    action[13]=-1;
    control.command(d,action,.001);
    if (!control.limited || control.applied()[13]!=0) throw std::runtime_error("Missed gripper limit");
    action[0]=std::numeric_limits<float>::quiet_NaN();
    try { control.command(d,action,.001); }
    catch (const std::runtime_error&) { continue; }
    throw std::runtime_error("Nonfinite action accepted");
  }
}
}  // namespace oring::policy
