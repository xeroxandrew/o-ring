#pragma once
#include "variation.h"
#include <mujoco/mujoco.h>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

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

inline Model compile(mjSpec* scene) {
  Model m(mj_compile(scene,nullptr),mj_deleteModel);
  if (!m) throw std::runtime_error(mjs_getError(scene));
  if (mjs_numWarnings(scene)) throw std::runtime_error(mjs_getWarning(scene,0));
  return m;
}

// Translate the whole seated fixture before compilation. Moving only the
// plate in mjModel would leave its static collision tree at the old location.
inline Model offset_plate(mjSpec* scene,int um) {
  if (um!=-25 && um!=25) throw std::runtime_error("Unexpected plate displacement");
  const double dx=um*1e-6;
  const auto base=compile(scene);
  const int plate=mj_name2id(base.get(),mjOBJ_BODY,"plate");
  if (plate<=0 || base->body_dofnum[plate] || base->body_pos[3*plate]!=0 ||
      base->nflex!=1 || base->flex_dim[0]!=1)
    throw std::runtime_error("Expected a centered plate and one ring");
  std::vector<bool> moved(base->nbody);
  auto translate=[&](int id) {
    if (id<=0 || base->body_parentid[id] || moved[id])
      throw std::runtime_error("Expected independent world bodies");
    const char* name=mj_id2name(base.get(),mjOBJ_BODY,id);
    auto* body=name?mjs_findBody(scene,name):nullptr;
    if (!body) throw std::runtime_error("Missing fixture body");
    body->pos[0]+=dx;
    moved[id]=true;
  };
  translate(plate);
  // Resolve the generated bodies from the flex, without assuming their
  // names or changing slide coordinates, spring references or velocities.
  for (int i=0;i<base->flex_vertnum[0];++i) {
    const int id=base->flex_vertbodyid[i];
    if (base->body_dofnum[id]!=3) throw std::runtime_error("Expected unpinned ring vertices");
    translate(id);
  }
  auto model=compile(scene);
  if (base->nbody!=model->nbody || base->ngeom!=model->ngeom || base->ncam!=model->ncam ||
      base->nq!=model->nq || model->nflex!=1 || base->flex_vertnum[0]!=model->flex_vertnum[0] ||
      base->flex_edgenum[0]!=model->flex_edgenum[0])
    throw std::runtime_error("Changed fixture topology");
  auto pose=[](const mjModel* m) {
    std::unique_ptr<mjData,decltype(&mj_deleteData)> d(mj_makeData(m),mj_deleteData);
    if (!d) throw std::runtime_error("Missing fixture state");
    mj_fwdPosition(m,d.get());
    return d;
  };
  const auto a=pose(base.get()),b=pose(model.get());
  auto check=[](double actual,double expected) {
    if (!(std::abs(actual-expected)<1e-12)) throw std::runtime_error("Incorrect plate transform");
  };
  auto world=[&](const mjtNum* p,const mjtNum* q,bool shift) {
    for (int j=0;j<3;++j) check(q[j],p[j]+(shift && j==0?dx:0));
  };
  for (int i=0;i<base->nq;++i) check(b->qpos[i],a->qpos[i]);
  for (int i=0;i<base->nbody;++i) world(a->xpos+3*i,b->xpos+3*i,moved[i]);
  for (int i=0;i<base->ngeom;++i)
    world(a->geom_xpos+3*i,b->geom_xpos+3*i,base->geom_bodyid[i]==plate);
  for (int i=0;i<base->ncam;++i) {
    world(a->cam_xpos+3*i,b->cam_xpos+3*i,false);
    for (int j=0;j<9;++j) check(b->cam_xmat[9*i+j],a->cam_xmat[9*i+j]);
  }
  for (int i=0;i<base->flex_vertnum[0];++i)
    world(a->flexvert_xpos+3*i,b->flexvert_xpos+3*i,true);
  for (int i=0;i<base->flex_edgenum[0];++i)
    check(model->flexedge_length0[i],base->flexedge_length0[i]);
  return model;
}

inline Model load(const char* file,std::string_view mode,int plate_um=0) {
  char error[2048]{};
  const auto* p=find(mode);
  if (plate_um && !mode.empty()) throw std::runtime_error("Cannot combine fixture calibrations");
  if (!p && !plate_um) {
    Model m(mj_loadXML(file,nullptr,error,sizeof(error)),mj_deleteModel);
    if (!m || *error) throw std::runtime_error(*error?error:"Missing scene");
    return m;
  }
  std::unique_ptr<mjSpec,decltype(&mj_deleteSpec)> scene(
      mj_parseXML(file,nullptr,error,sizeof(error)),mj_deleteSpec);
  if (!scene || *error) throw std::runtime_error(*error?error:"Cannot parse fixture");
  if (plate_um) return offset_plate(scene.get(),plate_um);
  calibrate(scene.get(),*p);
  auto m=compile(scene.get());
  verify(m.get(),*p);
  return m;
}

inline void test_plate_offset() {
  constexpr auto xml=R"(<mujoco><worldbody>
    <body name="plate"><geom name="groove_floor" type="box" pos="0 0 .00265" size=".03 .023 .00265"/></body>
    <body name="arm" pos="-.34 0 0"><camera name="wrist" pos=".01 0 .1"/></body>
    <camera name="overhead" pos="0 0 1"/>
    <flexcomp name="ring" type="direct" dim="1" radius=".001765" mass=".001"
              point=".01426 0 .007065 0 .01426 .007065 -.01426 0 .007065 0 -.01426 .007065"
              element="0 1 1 2 2 3 3 0"><contact selfcollide="none"/><edge equality="true"/></flexcomp>
  </worldbody></mujoco>)";
  for (int um:{-25,25}) {
    char error[1024]{};
    std::unique_ptr<mjSpec,decltype(&mj_deleteSpec)> scene(
        mj_parseXMLString(xml,nullptr,error,sizeof(error)),mj_deleteSpec);
    if (!scene || *error) throw std::runtime_error(*error?error:"Missing offset test fixture");
    const auto m=offset_plate(scene.get(),um);
    const int id=mj_name2id(m.get(),mjOBJ_BODY,"plate");
    if (id<=0 || m->body_pos[3*id]!=um*1e-6)
      throw std::runtime_error("Incorrect plate direction");
  }
}
}  // namespace oring::variation
