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
  double half_x=.030,half_y=.023,center_x=0;
  // Each wall plane encloses a prism on the plate only. Use a
  // separating axis when the complete tool part is past its edge.
  double outside(double x,double y,double dx,double dy) const {
    return std::max(std::abs(x)-dx-half_x,std::abs(y)-dy-half_y);
  }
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

// For linear interpolation the fastest vertex bounds the displacement
// of every convex combination of vertices. At each instant the gap is
// at least the larger of the bounds propagated from the two endpoints.
inline double swept(double& previous,double gap,double travel) {
  if (!std::isfinite(gap) || !std::isfinite(travel))
    throw std::runtime_error("Invalid tool clearance");
  const double bound=std::min({gap,previous,(gap+previous-travel)/2});
  previous=gap;
  return bound;
}

inline double move(Point p,Point q) {
  return std::hypot(p[0]-q[0],p[1]-q[1],p[2]-q[2]);
}

struct Sweep {
  int geom;
  double radius,length;
  Point prev_a{},prev_b{};
  double previous=std::numeric_limits<double>::infinity();
  double update(const Groove& plate,Point a,Point b) {
    // The rim, island and plate extents use plate-local coordinates.
    a[0]-=plate.center_x;
    b[0]-=plate.center_x;
    const double away=plate.outside((a[0]+b[0])/2,(a[1]+b[1])/2,
                                    std::abs(a[0]-b[0])/2,std::abs(a[1]-b[1])/2);
    const double gap=(away>radius+.001?away:std::max(away,plate.distance(a,b)))-radius;
    const double travel=std::max(move(a,prev_a),move(b,prev_b));
    prev_a=a; prev_b=b;
    return swept(previous,gap,travel);
  }
};

struct Box {
  int geom;
  std::array<Point,8> corners{};
  double previous=std::numeric_limits<double>::infinity();
  double update(const Groove& plate,const mjtNum* world,const mjtNum* rot,const mjtNum* half) {
    const Point p{world[0]-plate.center_x,world[1],world[2]};
    Point extent{};
    double travel=0;
    for (int i=0;i<8;++i) {
      Point q{p[0],p[1],p[2]};
      for (int j=0;j<3;++j) {
        for (int k=0;k<3;++k) q[j]+=rot[3*j+k]*((i&(1<<k)) ? half[k] : -half[k]);
        extent[j]=std::max(extent[j],std::abs(q[j]-p[j]));
      }
      travel=std::max(travel,move(corners[i],q));
      corners[i]=q;
    }
    const double away=plate.outside(p[0],p[1],extent[0],extent[1]);
    if (away>.001) return swept(previous,away,travel);
    const double bottom=p[2]-extent[2];
    double gap=bottom-plate.floor;
    // The upright bounding box cheaply excludes distant planes. For a
    // tilted blade the exact projected silhouette is made of box edges.
    auto test=[&](double nx,double ny,double offset) {
      const double lower=offset-nx*p[0]-ny*p[1]-std::abs(nx)*extent[0]-std::abs(ny)*extent[1];
      if (edge(lower,bottom-plate.top)>=gap) return;
      auto wall=[&](Point a){return offset-nx*a[0]-ny*a[1];};
      for (int i=0;i<8;++i) for (int bit:{1,2,4}) {
        if (i&bit) continue;
        const auto& a=corners[i];
        const auto& b=corners[i|bit];
        gap=std::min(gap,segment(wall(a),a[2]-plate.top,wall(b),b[2]-plate.top));
      }
    };
    for (const auto& f:plate.rim) test(f.x,f.y,f.offset);
    // The tangent plane facing the nearest point of the upright box
    // encloses the island. The height still comes from the tilted edges.
    const double x=p[0]-std::clamp(p[0],-extent[0],extent[0]);
    const double y=p[1]-std::clamp(p[1],-extent[1],extent[1]);
    const double r=std::hypot(x,y);
    if (r>0) test(-x/r,-y/r,-plate.inner);
    else gap=std::min(gap,edge(-plate.inner,bottom-plate.top));
    return swept(previous,std::max(away,gap),travel);
  }
};
}  // namespace clearance

struct Clearance {
  double tip=std::numeric_limits<double>::infinity(),shaft=tip,time=-1,force=0;
  std::string pair="none";
  clearance::Groove plate;
  std::vector<clearance::Sweep> parts;
  std::vector<clearance::Box> boxes;
  int site,tip_geom;

  explicit Clearance(const mjModel* m,const std::string& prefix="left_") {
    const int body=mj_name2id(m,mjOBJ_BODY,(prefix+"tool").c_str());
    const int terminal=mj_name2id(m,mjOBJ_GEOM,(prefix+"terminal").c_str());
    const int island=mj_name2id(m,mjOBJ_GEOM,"island");
    const int floor=mj_name2id(m,mjOBJ_GEOM,"groove_floor");
    site=mj_name2id(m,mjOBJ_SITE,(prefix+"tool_tip").c_str());
    if (body<0 || terminal<0 || island<0 || floor<0 || site<0)
      throw std::runtime_error("Missing tool or plate geometry");
    plate={m->geom_pos[3*floor+2]+m->geom_size[3*floor+2],
           m->geom_pos[3*island+2]+m->geom_size[3*island+1],m->geom_size[3*island],
           m->geom_size[3*floor],m->geom_size[3*floor+1],m->body_pos[3*m->geom_bodyid[floor]]};
    // The probe site marks its distal cap. A clip's site stays fixed at
    // the jaw midpoint, so measure the moving terminal sphere directly.
    tip_geom=m->geom_type[terminal]==mjGEOM_SPHERE ? terminal : -1;
    parts.push_back({tip_geom,m->geom_size[3*terminal],0});
    for (int i=0;i<m->ngeom;++i) {
      int parent=m->geom_bodyid[i];
      while (parent>0 && parent!=body) parent=m->body_parentid[parent];
      if (parent!=body || i==tip_geom) continue;
      const int type=m->geom_type[i];
      if (type==mjGEOM_BOX) {
        boxes.push_back({i});
        continue;
      }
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
      auto& minimum=i==tip_geom ? tip : shaft;
      minimum=std::min(minimum,part.update(plate,a,b));
    }
    for (auto& box:boxes) {
      const int i=box.geom;
      shaft=std::min(shaft,box.update(plate,d->geom_xpos+3*i,d->geom_xmat+9*i,m->geom_size+3*i));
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
  const mjtNum blade[]{.000038,.00036,.00115},identity[]{1,0,0,0,1,0,0,0,1};
  const mjtNum center[]{plate.inner+.000088,0,.0068};
  const mjtNum aligned[]{f.x,-f.y,0,f.y,f.x,0,0,0,1};
  Box upright{0};
  check(upright.update(plate,center,identity,blade),.00005);
  for(double dx:{-25e-6,25e-6}) {
    auto shifted=plate;
    shifted.center_x=dx;
    // A fixed tool at +X gets closer to the island as it moves right.
    check(Box{0}.update(shifted,center,identity,blade),.00005-dx);
    const Point tip{-center[0],0,center[2]};
    check(Sweep{-1,blade[0],0}.update(shifted,tip,tip),.00005+dx);
    const mjtNum translated[]{f.x*(f.offset-.000088)+dx,f.y*(f.offset-.000088),.0068};
    check(Box{0}.update(shifted,translated,aligned,blade),.00005);
  }
  const double c=std::cos(.01),s=std::sin(.01);
  const mjtNum tilted[]{c,0,s,0,1,0,-s,0,c};
  const double gap=.000088-c*blade[0]-s*blade[2];
  const double travel=2*std::sin(.005)*std::hypot(blade[0],blade[2]);
  check(Box{0}.update(plate,center,tilted,blade),gap);
  check(upright.update(plate,center,tilted,blade),(.00005+gap-travel)/2);
  const mjtNum outer[]{f.x*(f.offset-.000088),f.y*(f.offset-.000088),.0068};
  check(Box{0}.update(plate,outer,aligned,blade),.00005);
  const mjtNum low[]{.014,0,plate.floor+blade[2]-.00001};
  check(Box{0}.update(plate,low,identity,blade),-.00001);
  const Point tray{.014,.15,.006};
  check(Sweep{-1,.00007,0}.update(plate,tray,tray),.15-.023-.00007);
  check(Box{0}.update(plate,tray.data(),identity,blade),.15-.023-.00036);
  const Point crossing{.014,.022,.006};
  if (Sweep{-1,.00007,0}.update(plate,crossing,tray)>=0)
    throw std::runtime_error("Missed plate edge");
}
}  // namespace oring::extraction
