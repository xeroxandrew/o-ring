#pragma once
#include "variation.h"
#include <mujoco/mujoco.h>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>

namespace oring::variation {
using Model=std::unique_ptr<mjModel,decltype(&mj_deleteModel)>;

inline double jaw_offset(std::string_view mode) {
  const auto* p=find(mode);
  return .001560+(p?p->jaw_delta_um*1e-6:0.);
}

// The base bodies are fixed. Move them in the spec so the compiler rebuilds
// the static collision tree. Both local -X axes point away from the station.
inline void calibrate(mjSpec* scene,const Spec& p) {
  auto body=[&](const std::string& name) {
    auto* b=mjs_findBody(scene,name.c_str());
    if (!b) throw std::runtime_error("Missing body "+name);
    return b;
  };
  for (std::string side:{"left_","right_"}) {
    body(side+"arm")->pos[0]-=p.base_delta_um*1e-6;
    body(side+"outer_jaw")->pos[1]-=p.jaw_delta_um*1e-6;
    body(side+"inner_jaw")->pos[1]+=p.jaw_delta_um*1e-6;
  }
}

// Check compiled positions in their parent coordinates, after the attachment
// frames and the rotations of the two clip assemblies have been applied.
inline void verify(const mjModel* m,const Spec& p) {
  auto id=[&](mjtObj kind,const std::string& name) {
    const int i=mj_name2id(m,kind,name.c_str());
    if (i<0) throw std::runtime_error("Missing calibration reference "+name);
    return i;
  };
  for (std::string side:{"left_","right_"}) {
    const int base=id(mjOBJ_BODY,side+"arm"),tip=id(mjOBJ_SITE,side+"tool_tip");
    const double x=(side=="left_"?-1:1)*(.340+p.base_delta_um*1e-6);
    if (m->body_parentid[base]!=0 || !(std::abs(m->body_pos[3*base]-x)<1e-12))
      throw std::runtime_error("Incorrect base calibration");
    for (std::string leaf:{"outer_","inner_"}) {
      const int jaw=id(mjOBJ_BODY,side+leaf+"jaw"),slide=id(mjOBJ_JOINT,side+leaf+"slide");
      if (m->body_parentid[jaw]!=m->site_bodyid[tip] || m->jnt_bodyid[slide]!=jaw ||
          m->jnt_type[slide]!=mjJNT_SLIDE)
        throw std::runtime_error("Unexpected jaw mount");
      mjtNum axis[3];
      mju_rotVecQuat(axis,m->jnt_axis+3*slide,m->body_quat+4*jaw);
      for (int k=0;k<3;++k) {
        const double offset=m->body_pos[3*jaw+k]-m->site_pos[3*tip+k];
        if (!(std::abs(offset-jaw_offset(p.mode)*axis[k])<1e-12))
          throw std::runtime_error("Incorrect jaw calibration");
      }
    }
  }
}

inline Model load(const char* file,std::string_view mode) {
  char error[2048]{};
  const auto* p=find(mode);
  if (!p) {
    Model m(mj_loadXML(file,nullptr,error,sizeof(error)),mj_deleteModel);
    if (!m || *error) throw std::runtime_error(*error?error:"Missing scene");
    return m;
  }
  std::unique_ptr<mjSpec,decltype(&mj_deleteSpec)> scene(
      mj_parseXML(file,nullptr,error,sizeof(error)),mj_deleteSpec);
  if (!scene || *error) throw std::runtime_error(*error?error:"Cannot parse stress case");
  calibrate(scene.get(),*p);
  Model m(mj_compile(scene.get(),nullptr),mj_deleteModel);
  if (!m) throw std::runtime_error(mjs_getError(scene.get()));
  if (mjs_numWarnings(scene.get())) throw std::runtime_error(mjs_getWarning(scene.get(),0));
  verify(m.get(),*p);
  return m;
}
}  // namespace oring::variation
