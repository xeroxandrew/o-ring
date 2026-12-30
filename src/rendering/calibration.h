#pragma once
#include <mujoco/mujoco.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <ostream>
#include <stdexcept>
#include <string>

namespace oring::policy {
inline constexpr char calibration_header[] =
    "frame,camera,target,margin_px,fraction,depth_m,left_grasp_u,left_grasp_v,"
    "right_grasp_u,right_grasp_v,left_tip_u,left_tip_v,right_tip_u,right_tip_v,"
    "left_pad_dx_px,right_pad_dx_px,left_span_m,right_span_m,d405_gap_m,"
    "right_x,right_y,right_z,down_x,down_y,down_z,forward_x,forward_y,forward_z\n";

namespace calibration {
// Pixel coordinates run from the top left edge of the unlabelled panel.
// Projection includes depth clipping. Occlusion requires a separate test.
struct Lens {
  static constexpr double width=640,height=360;
  double fx,fy,cx,cy,near_m,far_m;

  struct Pixel {
    double u,v;
    bool valid;
  };

  Pixel project(double x,double y,double z) const {
    if (!(z>=near_m && z<=far_m)) return {0,0,false};
    return {cx+fx*x/z,cy+fy*y/z,true};
  }

  // Extremal slopes of rays tangent to a ball. The ring's edges are
  // capsules, so the viewport bounds of their endpoint balls suffice.
  double margin(double x,double y,double z,double radius) const {
    if (!(z-radius>=near_m && z+radius<=far_m)) return -std::numeric_limits<double>::infinity();
    const double den=z*z-radius*radius;
    auto axis=[&](double q,double f,double c,double extent) {
      const double center=c+f*q*z/den;
      const double half=f*radius*std::sqrt(den+q*q)/den;
      return std::min(center,extent-center)-half;
    };
    return std::min(axis(x,fx,cx,width),axis(y,fy,cy,height));
  }
};

// Use the same fixed camera and monocular frustum as mjr_render. A
// camera with sensor intrinsics can have an off-centre principal point.
inline Lens lens(const mjvGLCamera& gl) {
  const double h=gl.frustum_top-gl.frustum_bottom;
  // MuJoCo's classic renderer stores a half-width for calibrated lenses.
  // Zero selects the viewport aspect ratio instead (the overhead view).
  const double w=gl.frustum_width>0?2*gl.frustum_width:h*Lens::width/Lens::height;
  if(gl.orthographic || !(w>0 && h>0 && gl.frustum_near>0 && gl.frustum_far>gl.frustum_near))
    throw std::runtime_error("Invalid perspective calibration");
  return {Lens::width*gl.frustum_near/w,Lens::height*gl.frustum_near/h,
          Lens::width*(.5-gl.frustum_center/w),Lens::height*gl.frustum_top/h,
          gl.frustum_near,gl.frustum_far};
}
}  // namespace calibration

inline void write_calibration(std::ostream& out,const mjModel* m,mjData* d,bool ring,int frame) {
  auto id=[&](int type,const std::string& name) {
    int k=mj_name2id(m,type,name.c_str());
    if(k<0) throw std::runtime_error("Missing calibration object "+name);
    return k;
  };
  if(ring && (m->nflex!=1 || m->flex_vertnum[0]<3)) throw std::runtime_error("Missing calibration ring");
  const int block=ring?-1:id(mjOBJ_GEOM,"red_block");
  const double gap=mj_geomDistance(m,d,id(mjOBJ_GEOM,"left_d405"),id(mjOBJ_GEOM,"right_d405"),2.,nullptr);
  if(!(gap<2. && std::isfinite(gap))) throw std::runtime_error("Invalid camera clearance");
  for(const char* camera:{"overhead","left_wrist_cam","right_wrist_cam"}) {
    const int k=id(mjOBJ_CAMERA,camera);
    mjvCamera cam{};
    mjv_defaultCamera(&cam);
    cam.type=mjCAMERA_FIXED;
    cam.fixedcamid=k;
    const auto gl=mjv_camera2GLCamera(m,d,&cam);
    const auto lens=calibration::lens(gl);
    const auto* r=d->cam_xmat+9*k;
    for(int j=0;j<3;++j)
      if(!(std::abs(gl.forward[j]+r[3*j+2])<1e-5 && std::abs(gl.up[j]-r[3*j+1])<1e-5))
        throw std::runtime_error("Projection disagrees with camera axes");
    auto optical=[&](const mjtNum* p) {
      mjtNum diff[3],q[3];
      mju_sub3(diff,p,d->cam_xpos+3*k);
      mju_mulMatTVec3(q,r,diff);
      return std::array<double,3>{q[0],-q[1],-q[2]};
    };
    double edge=std::numeric_limits<double>::infinity(),depth=edge;
    int inside=0;
    const int count=ring?m->flex_vertnum[0]:8;
    const double radius=ring?m->flex_radius[0]:0;
    for(int i=0;i<count;++i) {
      mjtNum p[3];
      if(ring) mju_copy3(p,d->flexvert_xpos+3*(m->flex_vertadr[0]+i));
      else {
        mjtNum local[3];
        for(int j=0;j<3;++j) local[j]=((i>>j)&1?1:-1)*m->geom_size[3*block+j];
        mju_mulMatVec3(p,d->geom_xmat+9*block,local);
        mju_addTo3(p,d->geom_xpos+3*block);
      }
      const auto [x,y,z]=optical(p);
      const double margin=lens.margin(x,y,z,radius);
      inside+=margin>=0;
      edge=std::min(edge,margin);
      depth=std::min(depth,z-radius);
    }
    out<<frame<<','<<camera<<','<<(ring?"ring":"cube")<<',';
    if(std::isfinite(edge)) out<<edge;
    out<<','<<double(inside)/count<<','<<depth;
    auto project=[&](const mjtNum* p) {
      auto [x,y,z]=optical(p);
      return lens.project(x,y,z);
    };
    auto pixel=[&](calibration::Lens::Pixel p) {
      if(p.valid) out<<','<<p.u<<','<<p.v;
      else out<<",,";
    };
    const std::string arms[]={"left_","right_"};
    for(const auto& arm:arms) pixel(project(d->site_xpos+3*id(mjOBJ_SITE,arm+"grasp_site")));
    double span[2];
    bool valid[2];
    double dx[2];
    for(int i:{0,1}) {
      const auto* a=d->geom_xpos+3*id(mjOBJ_GEOM,arms[i]+(ring?"terminal":"left_pad"));
      const auto* b=d->geom_xpos+3*id(mjOBJ_GEOM,arms[i]+(ring?"heel":"right_pad"));
      const auto first=project(a),second=project(b);
      pixel(first);
      span[i]=mju_dist3(a,b);
      valid[i]=first.valid && second.valid;
      dx[i]=second.u-first.u;
    }
    for(int i:{0,1}) { out<<','; if(valid[i]) out<<dx[i]; }
    out<<','<<span[0]<<','<<span[1]<<','<<gap;
    for(int j:{0,1,2}) for(int i:{0,1,2}) out<<','<<(j?-1:1)*r[3*i+j];
    out<<'\n';
  }
}

inline void test_calibration() {
  mjvGLCamera gl{};
  gl.frustum_near=gl.frustum_width=1;
  gl.frustum_top=.5;
  gl.frustum_bottom=-.5;
  gl.frustum_far=4;
  if(calibration::lens(gl).fx!=320) throw std::runtime_error("Incorrect horizontal focal length");
  gl.frustum_width=0;
  if(std::abs(calibration::lens(gl).fx-360)>1e-6) throw std::runtime_error("Incorrect viewport aspect");
  constexpr calibration::Lens lens{320,320,321,179,.01,4};
  const auto p=lens.project(.25,-.5,2);
  if(!p.valid || p.u!=361 || p.v!=99 || lens.project(0,0,0).valid ||
     lens.project(0,0,5).valid || lens.margin(.99,0,1,0)<=0 ||
     lens.margin(.99,0,1,.01)>=0 || lens.margin(0,0,1,0)!=179)
    throw std::runtime_error("Invalid image framing check");
}
}  // namespace oring::policy
