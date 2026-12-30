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
#include <vector>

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

// Local Hermite segment through start and end, with two neighbouring
// targets from the action chunk. Zero the slope at holds and reversals.
// Differentiate in double precision before scaling to physical time.
struct Reference {
  double position,velocity,acceleration;
};

inline double full_open(double seconds) {
  // Evaluate from the nearer endpoint. Near full stroke, cancellation
  // in the expanded quintic can produce an aperture just above one.
  const double x=std::clamp(seconds/.0004,0.,1.);
  const double u=std::min(x,1.-x);
  const double y=u*u*u*(10+u*(-15+6*u));
  return x<=.5?y:1.-y;
}

inline Reference interpolate(double prev,double start,double end,double next,double u,double duration) {
  auto tangent=[](double a,double b) {
    if (a*b<=0) return 0.;
    return std::copysign(std::min({.5*std::abs(a+b),2*std::abs(a),2*std::abs(b)}),a);
  };
  const double delta=end-start;
  const double a=tangent(start-prev,delta),b=tangent(delta,next-end);
  const double c=3*delta-2*a-b,h=a+b-2*delta;
  return {start+u*(a+u*(c+u*h)), (a+u*(2*c+3*u*h))/duration, (2*c+6*u*h)/(duration*duration)};
}

// Use six consecutive targets as control points of a uniform quintic
// B-spline. Position, velocity and acceleration are continuous at joins.
// Subtract the central knot before differencing nearly equal angles.
struct Blend {
  double base,c0,c1,c2,c3,c4,c5;
  Blend(double a,double b,double c,double d,double e,double f):base(c) {
    a-=c; b-=c; d-=c; e-=c; f-=c;
    c0=a+26*b+26*d+e;
    c1=-5*a-50*b+50*d+5*e;
    c2=10*a+20*b+20*d+10*e;
    c3=-10*a+20*b-20*d+10*e;
    c4=5*a-20*b-20*d+5*e;
    c5=-a+5*b+10*d-5*e+f;
  }
  Reference at(double u,double duration) const {
    const double pos=c0+u*(c1+u*(c2+u*(c3+u*(c4+u*c5))));
    const double vel=c1+u*(2*c2+u*(3*c3+u*(4*c4+5*u*c5)));
    const double acc=2*c2+u*(6*c3+u*(12*c4+20*u*c5));
    return {base+pos/120,vel/(120*duration),acc/(120*duration*duration)};
  }
};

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
  std::vector<mjtNum> velocity,acceleration,effort;

  int find(mjtObj kind,const std::string& name) const {
    const int id=mj_name2id(m,kind,name.c_str());
    if (id<0) throw std::runtime_error("Missing YAM component "+name);
    return id;
  }

 public:
  bool limited=false, slewed=false;

  Joints(const mjModel* model,bool clips) : m(model),clip(clips) {
    if (!m || m->nu!=(clip?18:14)) throw std::runtime_error("Unexpected policy drives");
    velocity.resize(m->nv);
    acceleration.resize(m->nv);
    effort.resize(m->nv);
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

  // As in ContactDrive, read the last completed dynamics evaluation
  // before step1 replaces the friction constraint workspace.
  void track(mjData* d,const State& prev,const State& start,const State& end,const State& next,
             double u,double duration,bool compensate,bool soft,const std::vector<Blend>* blends=nullptr) {
    const double dt=m->opt.timestep;
    if (!ready || !(u>=0 && u<1 && dt>0 && dt<=duration && duration<.034))
      throw std::runtime_error("Invalid tracking clock");
    for (auto* q:{&prev,&start,&end,&next}) for (float x:*q)
      if (!std::isfinite(x)) throw std::runtime_error("Invalid tracking target");
    const auto sample=[&](int j) {
      return interpolate(prev[j],start[j],end[j],next[j],u,duration);
    };
    limited=slewed=false;
    const double step=rate*dt;
    for (int i=0;i<2;++i) {
      const auto& s=sides[i];
      for (int j=0;j<6;++j) {
        const int k=s.joint[j],v=m->jnt_dofadr[k],slot=7*i+j;
        const auto* range=m->jnt_range+2*k;
        const auto p=blends?blends->at(slot).at(u,duration):sample(slot);
        const double goal=std::clamp(p.position,range[0],range[1]);
        const double delta=goal-reference[slot];
        const double change=std::clamp(delta,-step,step);
        reference[slot]+=change;
        limited|=goal!=p.position;
        slewed|=change!=delta;
        // A constrained reference cannot request unconstrained acceleration.
        if (change!=delta || goal!=p.position || std::abs(p.velocity)>rate) {
          velocity[v]=change/dt;
          acceleration[v]=0;
        } else {
          acceleration[v]=p.acceleration;
          velocity[v]=std::clamp(p.velocity-.5*dt*p.acceleration,-rate,rate);
        }
      }
      const int g=7*i+6;
      double aperture=sample(g).position;
      // A full-stroke opening edge commands the fast clip release.
      // Partial openings and all closure commands follow the spline.
      if (clip && start[g]==0 && end[g]==1) aperture=full_open(u*duration);
      reference[g]=std::clamp(aperture,0.,1.);
      limited|=reference[g]!=aperture;
      d->ctrl[s.grip]=rail*(clip?.45:reference[g]);
      if (clip) for (int a:s.motor) d->ctrl[a]=spring*opening*reference[g];
    }

    if (compensate) {
      // Feed forward joint inertia and dry friction. Contact forces
      // remain external loads and cannot cancel their own reaction.
      mj_mulM(m,d,effort.data(),acceleration.data());
      for (int row=0;row<d->nefc;++row) {
        if (d->efc_type[row]!=mjCNSTR_FRICTION_DOF) continue;
        const int v=d->efc_id[row];
        const double loss=d->efc_frictionloss[row];
        const double demand=acceleration[v]+d->efc_KBIP[4*row+1]*velocity[v];
        effort[v]+=std::clamp(d->efc_D[row]*demand,-loss,loss);
      }
    }
    for (int i=0;i<2;++i) for (int j=0;j<6;++j) {
      const int k=sides[i].joint[j],a=sides[i].drive[j],v=m->jnt_dofadr[k];
      const double kp=m->actuator_gainprm[mjNGAIN*a];
      const double desired=reference[7*i+j];
      double ctrl=desired+(d->qfrc_bias[v]-d->qfrc_gravcomp[v])/kp;
      if (compensate) {
        const double kv=-m->actuator_biasprm[mjNBIAS*a+2];
        const double gain=soft && !i && j>0 && j<=3 ? 3. : 20.;
        const double error=desired-d->qpos[m->jnt_qposadr[k]];
        ctrl+=(effort[v]+kv*velocity[v])/kp +
              std::clamp(gain*error+2*kv*(velocity[v]-d->qvel[v])/kp,-.004,.004);
      }
      if (!std::isfinite(ctrl))
        throw std::runtime_error(std::string("Invalid tracking ")+
          (!std::isfinite(effort[v])?"effort":"command")+" at step time "+std::to_string(d->time));
      const auto* range=m->actuator_ctrlrange+2*a;
      const double bounded=std::clamp(ctrl,range[0],range[1]);
      limited|=bounded!=ctrl;
      d->ctrl[a]+=std::clamp(bounded-d->ctrl[a],-step,step);
    }
  }
};

inline void test_policy() {
  const auto uniform=Blend(-2,-1,0,1,2,3).at(.25,.125);
  const auto a=Blend(0,1,1,1,2,5).at(1.,1.);
  const auto b=Blend(1,1,1,2,5,9).at(0.,1.);
  if (uniform.position!=.25 || uniform.velocity!=8 || uniform.acceleration!=0 ||
      a.position!=b.position || a.velocity!=b.velocity || a.acceleration!=b.acceleration ||
      Blend(.1,.1,.1,.1,.1,.1).at(.77,.01).position!=.1)
    throw std::runtime_error("Discontinuous joint blend");
  if (full_open(0.)!=0 || full_open(.0002)!=.5 || full_open(.0004)!=1 ||
      full_open(std::nextafter(.0004,0.))!=1 || full_open(.033)!=1)
    throw std::runtime_error("Invalid full stroke");
  if (tick(1,25e-6)!=1333 || tick(2,25e-6)!=2667 || tick(30,25e-6)!=40000 ||
      tick(141,6.25e-6)!=752000) throw std::runtime_error("Policy frame drift");

  const auto linear=interpolate(-.125,0,.125,.25,.25,.125);
  const auto hold=interpolate(-.125,0,0,.25,.5,1./30);
  if (linear.position!=.03125 || linear.velocity!=1 || linear.acceleration!=0 ||
      hold.position!=0 || hold.velocity!=0 || hold.acceleration!=0 ||
      interpolate(0.,.1,0.,-.1,0.,1./30).velocity!=0)
    throw std::runtime_error("Invalid tracking derivative");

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
    mj_resetData(m,d);
    mj_forward(m,d);
    control.reset(d);
    State start{},end{};
    end[0]=.25f;
    end[6]=1;
    const double duration=1./30,step=1.5*m->opt.timestep;
    control.track(d,start,start,end,end,.5,duration,false,false);
    if (!control.slewed || control.limited || std::abs(motor("left_joint1")-step)>1e-12 ||
        std::abs(control.applied()[0]-step)>1e-8 || control.applied()[6]!=(clip?1.f:.5f))
      throw std::runtime_error("Tracking slew or aperture");
    control.track(d,start,start,end,end,.75,duration,true,true);
    if (std::abs(motor("left_joint1")-step)>step+1e-12 ||
        (clip && std::abs(motor("left_inner_slide_open")-.01938)>1e-10))
      throw std::runtime_error("Compensated command exceeds bounds");
    mj_step(m,d);
    action[0]=std::numeric_limits<float>::quiet_NaN();
    try { control.command(d,action,.001); }
    catch (const std::runtime_error&) { continue; }
    throw std::runtime_error("Nonfinite action accepted");
  }
}
}  // namespace oring::policy
