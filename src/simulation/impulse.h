#pragma once
#include "../physics/policy.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <iomanip>
#include <limits>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace oring::policy {

// The contact force belongs to the interval starting at t. Integrate each
// solver row once, including multiple contacts on the same material edge.
class ImpulseTrace {
  using Pads=std::array<double,4>;
  using Loads=std::array<std::map<int,double>,4>;
  static constexpr double tick_s=6.25e-6;
  static constexpr double epsilon=1e-12;

  static void finite(double value) {
    if(!std::isfinite(value)) throw std::runtime_error("Nonfinite impulse measurement");
  }

  template<class List>
  static void array(std::ostream& out,const List& values) {
    out<<'[';
    bool comma=false;
    for(auto v:values) {
      if(comma) out<<',';
      out<<v;
      comma=true;
    }
    out<<']';
  }

  struct Solve {
    int step=0;
    double t=0,dt=0;
    Pads normal{},z{};
    double floor=0,floor_z=0,tool_depth=0,floor_depth=0;
    std::array<int,4> rows{};
    std::array<std::vector<int>,4> edges;

    void pad(Loads& loads,int p,int id,double force,double up,double depth) {
      normal[p]+=force;
      z[p]+=up;
      tool_depth=std::max(tool_depth,depth);
      ++rows[p];
      loads[p][id]+=force;
    }

    // Compare ordered sets, independent of contact enumeration. Apply the
    // load threshold only to membership, never to the integrated reaction.
    void identify(const Loads& loads,const Pads& expected) {
      for(int p=0;p<4;++p) {
        finite(expected[p]);
        if(std::abs(normal[p]-expected[p])>1e-10)
          throw std::runtime_error("Pad rows disagree with the extraction guard");
        for(auto [id,force]:loads[p])
          if(force>extraction::loaded) edges[p].push_back(id);
      }
    }

    void write(std::ostream& out) const {
      if(!step) { out<<"null"; return; }
      out<<R"({"step":)"<<step<<R"(,"t_s":)"<<t<<R"(,"dt_s":)"<<dt<<R"(,"pad_n":)";
      array(out,normal);
      out<<R"(,"pad_z_n":)";
      array(out,z);
      out<<R"(,"rows":)";
      array(out,rows);
      out<<R"(,"edges":[)";
      for(int p=0;p<4;++p) {
        if(p) out<<',';
        array(out,edges[p]);
      }
      out<<R"(],"tool_m":)"<<tool_depth<<R"(,"floor_m":)"<<floor_depth
         <<R"(,"floor_n":)"<<floor<<R"(,"floor_z_n":)"<<floor_z<<'}';
    }
  };

  // A three-solve neighborhood is sufficient even for spikes that fit
  // entirely between two 25 us samples. Do not invent a post-guard state.
  struct Event {
    Solve before,current,after;
    int pad=0;
    double maximum=0;
    void consider(double score,int p,const Solve& prev,const Solve& s) {
      if(score<=maximum) return;
      maximum=score;
      pad=p;
      before=prev;
      current=s;
      after={};
    }
    void write(std::ostream& out) const {
      if(!current.step) { out<<"null"; return; }
      out<<R"({"pad":)"<<pad<<R"(,"delta_n":)"<<current.normal[pad]-before.normal[pad]
         <<R"(,"switched":)"<<(before.edges[pad]!=current.edges[pad])<<R"(,"before":)";
      before.write(out);
      out<<R"(,"current":)";
      current.write(out);
      out<<R"(,"after":)";
      after.write(out);
      out<<'}';
    }
  };

  struct Events {
    Event peak,change,steady,tool,floor,depth;
    int switches=0;
    void observe(const Solve& prev,const Solve& s,bool include) {
      for(auto* e:{&peak,&change,&steady,&tool,&floor,&depth})
        if(e->current.step && e->current.step==prev.step) e->after=s;
      if(!include) return;
      switches+=prev.edges!=s.edges;
      int strongest=0;
      for(int p=0;p<4;++p) {
        if(s.normal[p]>s.normal[strongest]) strongest=p;
        auto& jump=prev.edges[p]!=s.edges[p]?change:steady;
        if(prev.step) jump.consider(std::abs(s.normal[p]-prev.normal[p]),p,prev,s);
      }
      peak.consider(s.normal[strongest],strongest,prev,s);
      tool.consider(s.tool_depth,strongest,prev,s);
      floor.consider(s.floor,strongest,prev,s);
      depth.consider(s.floor_depth,strongest,prev,s);
    }
    void write(std::ostream& out,const char* prefix) const {
      auto event=[&](const char* name,const Event& e) {
        out<<'"'<<prefix<<name<<"\":";
        e.write(out);
      };
      event("peak",peak);
      out<<','; event("jump_switch",change);
      out<<','; event("jump_same",steady);
      out<<','; event("tool_depth",tool);
      out<<','; event("floor_peak",floor);
      out<<','; event("floor_depth",depth);
    }
  };

  struct Integral {
    Pads normal{},z{};
    double floor=0,floor_z=0;
    int steps=0;
    void add(const Solve& s) {
      ++steps;
      for(int p=0;p<4;++p) {
        normal[p]+=s.normal[p]*s.dt;
        z[p]+=s.z[p]*s.dt;
        finite(normal[p]);
        finite(z[p]);
      }
      floor+=s.floor*s.dt;
      floor_z+=s.floor_z*s.dt;
      finite(floor);
      finite(floor_z);
    }
    void write(std::ostream& out,const char* prefix) const {
      out<<",\""<<prefix<<"pad_ns\":";
      array(out,normal);
      out<<",\""<<prefix<<"pad_z_ns\":";
      array(out,z);
      out<<",\""<<prefix<<"floor_ns\":"<<floor<<",\""<<prefix<<"floor_z_ns\":"<<floor_z;
    }
  };

  const mjModel* model=nullptr;
  std::array<int,4> pads{};
  int floor=-1;
  double start,cutoff,end=0;
  Solve previous;
  Integral reset,window,rest;
  Pads switched{};
  Events events,full;

  void record(const Solve& s) {
    finite(s.t);
    finite(s.dt);
    finite(s.floor);
    finite(s.floor_z);
    finite(s.tool_depth);
    finite(s.floor_depth);
    for(int p=0;p<4;++p) {
      finite(s.normal[p]);
      finite(s.z[p]);
    }
    if(s.step!=previous.step+1 || !(s.dt>0) ||
       std::abs(s.t-(previous.t+previous.dt))>epsilon)
      throw std::runtime_error("Discontinuous impulse clock");
    // All window boundaries are integer ticks of the unrefined clock.
    // Reject a straddling solve instead of rounding to a neighboring step.
    const double next=s.t+s.dt;
    finite(next);
    for(double edge:{start-.001,start,cutoff})
      if(s.t<edge-epsilon && next>edge+epsilon)
        throw std::runtime_error("Impulse boundary between solves");
    const bool inside=!complete && s.t>=start-epsilon;
    if(!complete) {
      reset.add(s);
      if(inside) {
        window.add(s);
        for(int p=0;p<4;++p) {
          if(s.edges[p]!=previous.edges[p]) switched[p]+=s.normal[p]*s.dt;
          finite(switched[p]);
        }
      } else if(s.t>=start-.001-epsilon) rest.add(s);
      complete=next>=cutoff-epsilon;
      end=complete?cutoff:next;
    }
    events.observe(previous,s,inside);
    full.observe(previous,s,true);
    previous=s;
  }

  friend void test_impulse();
  ImpulseTrace(int start_tick,int end_tick):start(start_tick*tick_s),cutoff(end_tick*tick_s) {
    if(start_tick<0 || start_tick>=end_tick) throw std::runtime_error("Invalid impulse window");
  }

 public:
  bool complete=false;

  ImpulseTrace(const mjModel* m,int start_tick,int end_tick):ImpulseTrace(start_tick,end_tick) {
    model=m;
    floor=mj_name2id(m,mjOBJ_GEOM,"groove_floor");
    int p=0;
    for(const auto* name:{"left_terminal","left_heel","right_terminal","right_heel"}) {
      const int geom=mj_name2id(m,mjOBJ_GEOM,name);
      if(geom<0) throw std::runtime_error("Missing impulse pad");
      pads[p++]=geom;
    }
    if(floor<0 || m->nflex!=1 || m->flex_dim[0]!=1)
      throw std::runtime_error("Expected a ring and groove floor");
  }

  void sample(const mjData* d,const Extraction& seal,int step,double t) {
    Solve s;
    s.step=step;
    s.t=t;
    s.dt=model->opt.timestep;
    Loads loads;
    for(int i=0;i<d->ncon;++i) {
      const auto& c=d->contact[i];
      if(c.efc_address<0) continue;
      const int side=c.flex[0]==0?0:c.flex[1]==0?1:-1;
      if(side<0) continue;
      const int g=c.geom[1-side];
      const auto it=std::find(pads.begin(),pads.end(),g);
      if(g!=floor && it==pads.end()) continue;
      mjtNum f[6]{},world[3]{};
      mj_contactForce(model,d,i,f);
      mju_mulMatTVec3(world,c.frame,f);
      finite(c.dist);
      finite(f[0]);
      finite(world[2]);
      if(f[0]<-1e-10) throw std::runtime_error("Negative normal load");
      // Positive frame force acts on the second object. Resolve the full
      // force (including friction) onto world +z on the ring.
      const double up=side?world[2]:-world[2];
      if(g==floor) {
        s.floor+=f[0];
        s.floor_z+=up;
        s.floor_depth=std::max(s.floor_depth,-c.dist);
      } else {
        // The direct 1-D flex uses edge i from vertex i to (i+1)%nodes.
        // A vertex-only contact has no unique edge. Encode v as -(v+1).
        if(c.elem[side]<0 && c.vert[side]<0) throw std::runtime_error("Missing ring element");
        const int id=c.elem[side]>=0?c.elem[side]:-1-c.vert[side];
        s.pad(loads,int(it-pads.begin()),id,f[0],up,-c.dist);
      }
    }
    // These two stops return before the guard measures the pad rows.
    // A clearance or overlap stop still carries a full force measurement.
    const bool measured=seal.stop!="invalid_impedance" && seal.stop!="invalid_solver";
    s.identify(loads,measured?seal.pad_loads:s.normal);
    record(s);
  }

  std::string finish() const {
    if(!previous.step) throw std::runtime_error("Missing impulse solves");
    const double duration=std::max(0.,end-start);
    const double prior=std::max(0.,std::min(start,end)-std::max(0.,start-.001));
    std::ostringstream out;
    out<<std::boolalpha<<std::setprecision(17)
       <<R"({"complete":)"<<complete<<R"(,"start_s":)"<<start<<R"(,"cutoff_s":)"<<cutoff
       <<R"(,"end_s":)"<<end<<R"(,"duration_s":)"<<duration<<R"(,"steps":)"<<reset.steps
       <<R"(,"window_steps":)"<<window.steps<<R"(,"rest_s":)"<<prior
       <<R"(,"rest_floor_n":)"<<(prior?rest.floor/prior:0)
       <<R"(,"rest_floor_z_n":)"<<(prior?rest.floor_z/prior:0)
       <<R"(,"switches":)"<<events.switches<<R"(,"full_switches":)"<<full.switches
       <<R"(,"full_steps":)"<<previous.step<<R"(,"full_end_s":)"<<previous.t+previous.dt
       <<R"(,"peak_pad_n":)"<<events.peak.maximum<<R"(,"peak_tool_m":)"<<events.tool.maximum
       <<R"(,"peak_floor_n":)"<<events.floor.maximum<<R"(,"peak_floor_m":)"<<events.depth.maximum
       <<R"(,"switch_pad_ns":)";
    array(out,switched);
    window.write(out,"");
    reset.write(out,"reset_");
    out<<R"(,"events":{)";
    events.write(out,"");
    out<<',';
    full.write(out,"full_");
    out<<'}';
    if(model) {
      out<<R"(,"floor_tau_s":)"<<model->geom_solref[mjNREF*floor]
         <<R"(,"floor_priority":)"<<model->geom_priority[floor]<<R"(,"floor_solimp":[)";
      for(int i=0;i<mjNIMP;++i) {
        if(i) out<<',';
        out<<model->geom_solimp[mjNIMP*floor+i];
      }
      out<<']';
    }
    out<<"}\n";
    return out.str();
  }
};

inline void test_impulse() {
  constexpr double dt=6.25e-6;
  ImpulseTrace trace(1,3);
  auto solve=[&](int i,double t,double h,double n,int id) {
    ImpulseTrace::Solve s;
    s.step=i;
    s.t=t;
    s.dt=h;
    s.floor=s.floor_z=.01;
    ImpulseTrace::Loads loads;
    if(n) {
      s.pad(loads,1,id,n*.25,-n*.25,1e-6);
      s.pad(loads,1,id,n*.75,-n*.75,2e-6);
      s.pad(loads,1,id+1,0,0,0);
    }
    s.identify(loads,{0,n,0,0});
    trace.record(s);
  };
  solve(1,0,dt,0,0);
  solve(2,dt,dt/2,.5,4);
  if(trace.complete || trace.reset.steps!=2 || trace.window.steps!=1 ||
     trace.finish().find("\"complete\":false")==std::string::npos)
    throw std::runtime_error("Truncated impulse mislabeled");
  solve(3,1.5*dt,dt/2,1,4);
  solve(4,2*dt,dt,2,7);
  solve(5,3*dt,dt,5,7);
  const auto& e=trace.events;
  if(!trace.complete || trace.reset.steps!=4 || trace.window.steps!=3 ||
     e.switches!=2 || e.steady.current.step!=3 || e.change.current.step!=4 ||
     e.change.before.edges[1]!=std::vector<int>{4} || e.change.current.edges[1]!=std::vector<int>{7} ||
     e.change.current.rows[1]!=3 || e.change.after.step!=5 || trace.full.peak.current.step!=5 ||
     e.peak.maximum!=2 || e.tool.maximum!=2e-6 || std::abs(trace.switched[1]-2.25*dt)>1e-16 ||
     std::abs(trace.window.normal[1]-2.75*dt)>1e-16 || std::abs(trace.window.z[1]+2.75*dt)>1e-16 ||
     std::abs(trace.window.floor-.02*dt)>1e-16 || std::abs(trace.reset.floor_z-.03*dt)>1e-16)
    throw std::runtime_error("Impulse mismatch at cutoff or edge switch");
  try { solve(6,4*dt,dt,std::numeric_limits<double>::infinity(),7); }
  catch(const std::runtime_error&) { return; }
  throw std::runtime_error("Accepted nonfinite impulse");
}

}  // namespace oring::policy
