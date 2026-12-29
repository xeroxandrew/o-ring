#pragma once
#include <mujoco/mujoco.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <string>
#include <vector>

namespace oring::extraction {
namespace clearance {
using Point=std::array<double,3>;

// Signed distance to a solid below the top and behind the wall.
inline double edge(double wall,double height) {
  return wall>0 && height>0 ? std::hypot(wall,height) : std::max(wall,height);
}

// Project a capsule axis onto the wall normal and vertical. The minimum
// lies at an endpoint, the rounded corner's normal, or the inside bisector.
inline double segment(double x,double z,double u,double v) {
  double gap=std::min(edge(x,z),edge(u,v));
  const double dx=u-x,dz=v-z;
  auto check=[&](double s) {
    if (s>0 && s<1) gap=std::min(gap,edge(x+s*dx,z+s*dz));
  };
  if (dx!=0 || dz!=0) check(-(x*dx+z*dz)/(dx*dx+dz*dz));
  if (dx!=dz) check((z-x)/(dx-dz));
  return gap;
}

struct Groove {
  double floor,top,inner;
  // The outer solid is the union of the 128 outward half-spaces
  // truncated at the plate top. Match the corner split in fixture.cpp.
  struct Face { double x,y,offset; };
  static inline const auto rim=[] {
    std::array<Face,128> faces{};
    const double corner=std::atan2(.023,.030);
    const double wall=2*.01625/(1+std::cos(corner/26));
    int n=0;
    for (int i=0;i<32;++i) {
      const double step=i<13 ? corner/13 : (std::numbers::pi/2-corner)/19;
      const double a=i<13 ? (i+.5)*step : corner+(i-12.5)*step;
      for (int x:{-1,1}) for (int y:{-1,1})
        faces[n++]={x*std::cos(a),y*std::sin(a),wall*std::cos(step/2)};
    }
    return faces;
  }();

  double distance(Point a,Point b) const {
    double gap=std::min(a[2],b[2])-floor;
    const double z=a[2]-top,v=b[2]-top;
    for (const auto& f:rim) {
      const double x=f.offset-f.x*a[0]-f.y*a[1],u=f.offset-f.x*b[0]-f.y*b[1];
      if (std::min(x,u)<gap) gap=std::min(gap,segment(x,z,u,v));
    }
    // The island distance along a straight axis is convex. Bound it
    // first using independent minima of radius and height.
    const double dx=b[0]-a[0],dy=b[1]-a[1],dz=v-z;
    const double rr=dx*dx+dy*dy;
    const double s=rr>0 ? std::clamp(-(a[0]*dx+a[1]*dy)/rr,0.,1.) : 0.;
    auto wall=[&](double t){return std::hypot(a[0]+t*dx,a[1]+t*dy)-inner;};
    const double bound=edge(wall(s),std::min(z,v));
    if (bound>=gap) return gap;
    if (rr==0 || dz==0 || (s==0 && dz>0) || (s==1 && dz<0)) return bound;
    auto at=[&](double t){return edge(wall(t),z+t*dz);};
    double lo=0,hi=1;
    for (int i=0;i<38;++i) {
      const double h=(hi-lo)/3;
      if (at(lo+h)<at(hi-h)) hi-=h;
      else lo+=h;
    }
    return std::min(gap,at(lo)-(hi-lo)*std::sqrt(rr+dz*dz));
  }
};

struct Sweep {
  int geom;
  double radius,length;
  Point prev_a{},prev_b{};
  double previous=std::numeric_limits<double>::infinity();
  double update(const Groove& plate,Point a,Point b) {
    const double gap=plate.distance(a,b)-radius;
    if (!std::isfinite(gap)) throw std::runtime_error("Invalid tool clearance");
    // Every point of the linearly swept axis lies within half the
    // largest endpoint displacement of one of the two sampled axes.
    auto move=[](Point p,Point q){return std::hypot(p[0]-q[0],p[1]-q[1],p[2]-q[2]);};
    const double travel=std::max(move(a,prev_a),move(b,prev_b));
    const double bound=std::min({gap,previous,(gap+previous-travel)/2});
    prev_a=a; prev_b=b; previous=gap;
    return bound;
  }
};
}  // namespace clearance

struct Clearance {
  double tip=std::numeric_limits<double>::infinity(),shaft=tip,time=-1,force=0;
  std::string pair="none";
  clearance::Groove plate;
  std::vector<clearance::Sweep> parts;
  int site;

  explicit Clearance(const mjModel* m) {
    const int body=mj_name2id(m,mjOBJ_BODY,"left_tool");
    const int terminal=mj_name2id(m,mjOBJ_GEOM,"left_terminal");
    const int island=mj_name2id(m,mjOBJ_GEOM,"island");
    const int floor=mj_name2id(m,mjOBJ_GEOM,"groove_floor");
    site=mj_name2id(m,mjOBJ_SITE,"left_tool_tip");
    if (body<0 || terminal<0 || island<0 || floor<0 || site<0)
      throw std::runtime_error("Missing tool or plate geometry");
    plate={m->geom_pos[3*floor+2]+m->geom_size[3*floor+2],
           m->geom_pos[3*island+2]+m->geom_size[3*island+1],m->geom_size[3*island]};
    // The probe cap is also part of the full terminal capsule. The
    // hook terminal is a distinct sphere. Include its heel in the shaft.
    parts.push_back({-1,m->geom_size[3*terminal],0});
    for (int i=0;i<m->ngeom;++i) {
      if (m->geom_bodyid[i]!=body) continue;
      const int type=m->geom_type[i];
      if (i==terminal && type==mjGEOM_SPHERE) continue;
      // Enclose the remote cylindrical holder in a capsule.
      if (type!=mjGEOM_CAPSULE && type!=mjGEOM_SPHERE && type!=mjGEOM_CYLINDER)
        throw std::runtime_error("Unsupported tool geometry");
      parts.push_back({i,m->geom_size[3*i],type==mjGEOM_SPHERE ? 0. : m->geom_size[3*i+1]});
    }
  }

  void sample(const mjModel* m,const mjData* d,double t) {
    for (auto& part:parts) {
      const int i=part.geom;
      const auto* p=i<0 ? d->site_xpos+3*site : d->geom_xpos+3*i;
      clearance::Point a,b;
      for (int j=0;j<3;++j) {
        const double offset=i<0 ? 0 : part.length*d->geom_xmat[9*i+3*j+2];
        a[j]=p[j]-offset; b[j]=p[j]+offset;
      }
      auto& minimum=i<0 ? tip : shaft;
      minimum=std::min(minimum,part.update(plate,a,b));
    }
    if (time>=0) return;
    for (int i=0;i<d->ncon;++i) {
      const auto& c=d->contact[i];
      if (c.efc_address<0 || c.geom[0]<0 || c.geom[1]<0) continue;
      auto name=[&](int g)->std::string {
        if (auto n=mj_id2name(m,mjOBJ_GEOM,g)) return n;
        auto body=mj_id2name(m,mjOBJ_BODY,m->geom_bodyid[g]);
        return std::string(body ? body : "body")+"_geom_"+std::to_string(g);
      };
      pair=name(c.geom[0])+"+"+name(c.geom[1]);
      for (auto& ch:pair) if (ch==',' || ch<=' ' || ch=='"') ch='_';
      mjtNum f[6]{};
      mj_contactForce(m,d,i,f);
      force=std::hypot(f[0],f[1],f[2]);
      time=t;
      return;
    }
  }
};

inline void test_clearance() {
  using namespace clearance;
  auto check=[](double value,double expected) {
    if (!(std::abs(value-expected)<1e-9)) throw std::runtime_error("Bad tool clearance");
  };
  check(segment(.002,0,0,.002),std::sqrt(2.)*.001);
  check(segment(-.002,0,0,-.002),-.001);
  const Groove plate{.0048,.008,.01225};
  const Point p{.014,0,.005};
  check(plate.distance(p,p),.0002);
  check(plate.distance({.01235,-.001,.006},{.01235,.001,.006}),.0001);
  const auto f=plate.rim.front();
  const Point rim{f.x*(f.offset+.00002),f.y*(f.offset+.00002),.007};
  check(plate.distance(rim,rim),-.00002);
  Sweep cap{-1,.00016,0};
  check(cap.update(plate,p,p),.00004);
  const Point q{.0141,0,.005};
  check(cap.update(plate,q,q),-.00001);
}
}  // namespace oring::extraction
