#pragma once
#include <mujoco/mujoco.h>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <stdexcept>

namespace oring::policy {

// Only the initial action is available for both failed schedules. Compare
// measured contacts on a common clock and keep the first threshold crossing.
struct Impact {
  int geom, factor;
  double on=-1, speed=0, impulse=0, peak=0, max_depth=0, mismatch=0;
  int most=0;
  std::ostringstream trace;

  Impact(const mjModel* m,int f):geom(mj_name2id(m,mjOBJ_GEOM,"left_terminal")),factor(f) {
    if(geom<0 || f<1) throw std::runtime_error("Missing impact geometry");
    trace<<std::setprecision(12);
  }

  // cvel, contact distances and efc_vel still refer to the start of this
  // step. The contact force is available only after the constraint solve.
  void sample(const mjModel* m,const mjData* d,int step,bool last) {
    const double dt=m->opt.timestep,t=step*dt;
    double force=0,depth=0,vn=0;
    int count=0;
    for(int i=0;i<d->ncon;++i) {
      const auto& c=d->contact[i];
      if(c.efc_address<0 || !((c.geom[0]==geom && c.flex[1]==0) ||
                             (c.geom[1]==geom && c.flex[0]==0))) continue;
      mjtNum f[6]{};
      mj_contactForce(m,d,i,f);
      ++count;
      force+=f[0];
      mismatch=std::max(mismatch,std::abs(c.solimp[0]-d->efc_KBIP[4*c.efc_address+2]));
      if(-c.dist>depth) {depth=-c.dist; vn=d->efc_vel[c.efc_address];}
    }
    impulse+=force*dt;
    peak=std::max(peak,force);
    max_depth=std::max(max_depth,depth);
    most=std::max(most,count);
    const bool first=on<0 && count;
    // 6.25 us around observed onset, 100 us elsewhere.
    const bool dense=t>=.012-1e-12 && t<=.018+1e-12;
    if(!first && !last && step%(factor*(dense?1:16))) return;
    mjtNum vel[6];
    mj_objectVelocity(m,d,mjOBJ_GEOM,geom,vel,0);
    if(first) {on=t; speed=mju_norm3(vel+3);}
    trace<<t<<','<<mju_norm3(vel+3)<<','<<vn<<','<<depth<<','<<force<<','<<count<<'\n';
  }

  std::string summary() const {
    std::ostringstream out;
    out<<std::setprecision(15)<<on<<','<<speed<<','<<max_depth<<','<<peak<<','
       <<impulse<<','<<most<<','<<mismatch<<'\n'<<trace.str();
    return out.str();
  }
};
}  // namespace oring::policy
