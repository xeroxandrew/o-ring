#pragma once
#include "../physics/policy.h"
#include <algorithm>
#include <iomanip>
#include <map>
#include <sstream>

namespace oring::policy {

// Keep the force at the deepest contact separate from the total over all
// active rows. Several adjacent ring edges can load the same pad.
struct ContactPeak {
  int a=-1,b=-1;
  double depth=0,normal=0,total=0;
  bool active() const { return a>=0 || b>=0; }
  void add(int first,int second,double penetration,double force) {
    total+=force;
    if(!active() || penetration>depth) {
      a=first;
      b=second;
      depth=penetration;
      normal=force;
    }
  }
  std::string pair(const mjModel* m) const {
    return active()?contact_pair(m,a,b):"none";
  }
};

struct ContactSample {
  int step=0;
  double t=0;
  ContactPeak all,tool,floor;
  std::array<double,4> pads{};
  std::array<double,2> margins{};
  double pad() const { return *std::max_element(pads.begin(),pads.end()); }
};

// Detect events on every solve. Retain their full rows even when an event
// falls between two ticks of the 25 us comparison grid.
struct ContactHistory {
  ContactSample first_tool,first_floor,depth,pad,tool,floor,tool_depth,floor_depth,last;
  std::map<int,ContactSample> rows;

  void remember(const ContactSample& s,bool regular) {
    if(s.tool.active() && !first_tool.step) first_tool=s;
    if(s.floor.active() && !first_floor.step) first_floor=s;
    if(s.all.depth>depth.all.depth) depth=s;
    if(s.pad()>pad.pad()) pad=s;
    if(s.tool.total>tool.tool.total) tool=s;
    if(s.floor.total>floor.floor.total) floor=s;
    if(s.tool.depth>tool_depth.tool.depth) tool_depth=s;
    if(s.floor.depth>floor_depth.floor.depth) floor_depth=s;
    last=s;
    if(regular) rows.emplace(s.step,s);
  }

  std::pair<std::string,std::string> finish(const mjModel* m) {
    std::ostringstream trace,events;
    events<<"event,step\n";
    auto event=[&](const char* name,const ContactSample& s) {
      events<<name<<','<<s.step<<'\n';
      if(s.step) rows.emplace(s.step,s);
    };
    event("first_tool",first_tool);
    event("first_floor",first_floor);
    event("peak_depth",depth);
    event("peak_pad",pad);
    event("peak_tool",tool);
    event("peak_floor",floor);
    event("peak_tool_depth",tool_depth);
    event("peak_floor_depth",floor_depth);
    event("last",last);
    trace<<std::setprecision(17)
         <<"step,t_s,depth_m,pair,normal_n,tool_m,tool_pair,tool_n,floor_m,floor_n,"
           "left_tip_n,left_heel_n,right_tip_n,right_heel_n,left_margin_m,right_margin_m\n";
    for(const auto& [step,s]:rows) {
      trace<<step<<','<<s.t<<','<<s.all.depth<<','<<s.all.pair(m)<<','<<s.all.normal
           <<','<<s.tool.depth<<','<<s.tool.pair(m)<<','<<s.tool.total
           <<','<<s.floor.depth<<','<<s.floor.total;
      for(double x:s.pads) trace<<','<<x;
      for(double x:s.margins) trace<<','<<x;
      trace<<'\n';
    }
    return {trace.str(),events.str()};
  }
};

class ContactGrid {
  const mjModel* m;
  int plate,base,floor;
  ContactHistory history;
 public:
  explicit ContactGrid(const mjModel* model):m(model),
      plate(mj_name2id(m,mjOBJ_BODY,"plate")),base(mj_name2id(m,mjOBJ_GEOM,"tray_base")),
      floor(mj_name2id(m,mjOBJ_GEOM,"groove_floor")) {
    if(plate<0 || base<0 || floor<0 || m->geom_bodyid[floor]!=plate)
      throw std::runtime_error("Missing contact surfaces");
  }

  // After step2 the distance and normal force both belong to the solve
  // beginning at t. Do not refresh kinematics before reading them.
  void sample(const mjData* d,const Extraction& seal,int step,double t,bool regular) {
    ContactSample s;
    s.step=step;
    s.t=t;
    s.pads=seal.pad_loads;
    s.margins=seal.margins();
    for(int i=0;i<d->ncon;++i) {
      const auto& c=d->contact[i];
      if(c.efc_address<0) continue;
      mjtNum f[6]{};
      mj_contactForce(m,d,i,f);
      if(!std::isfinite(c.dist) || !std::isfinite(f[0]))
        throw std::runtime_error("Nonfinite contact measurement");
      const int a=c.geom[0],b=c.geom[1];
      const double penetration=std::max(0.,-c.dist);
      s.all.add(a,b,penetration,f[0]);
      const int g=c.flex[0]==0?b:c.flex[1]==0?a:-1;
      if(g==floor) s.floor.add(a,b,penetration,f[0]);
      else if(g>=0 && m->geom_bodyid[g]!=plate && g!=base)
        s.tool.add(a,b,penetration,f[0]);
    }
    history.remember(s,regular);
  }

  std::pair<std::string,std::string> finish() { return history.finish(m); }
};

inline void test_contact_grid() {
  ContactHistory h;
  ContactSample sample;
  sample.step=1;
  h.remember(sample,true);
  sample.step=2;
  sample.tool.add(3,-1,2e-6,.5);
  sample.tool.add(4,-1,3e-6,.25);
  sample.all=sample.tool;
  sample.pads={.5,.25,0,0};
  h.remember(sample,false);
  sample.step=3;
  sample.floor.add(1,-1,4e-6,.1);
  sample.all=sample.floor;
  sample.pads={0,0,.75,0};
  h.remember(sample,false);
  if(h.first_tool.step!=2 || h.first_floor.step!=3 || h.depth.step!=3 ||
     h.tool.step!=2 || h.tool_depth.step!=2 || h.pad.step!=3 || h.floor.step!=3 ||
     h.tool.tool.a!=4 || h.tool.tool.normal!=.25 || h.tool.tool.total!=.75 ||
     h.rows.size()!=1 || h.last.step!=3)
    throw std::runtime_error("Lost contact event between grid samples");
}

}  // namespace oring::policy
