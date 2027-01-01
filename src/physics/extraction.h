#pragma once
#include "blade.h"
#include <array>
#include <cmath>
#include <string>
#include <vector>

namespace oring::extraction {
constexpr double loaded = 1e-7;  // N
constexpr double retention = .0005;  // m
struct Load {
  double tip = 0, heel = 0, radial = 0, vertical = 0, overlap = 0;
  bool strike = false, other = false;
  double tip_overlap = 0, heel_overlap = 0;
  int other_geom = -1;
  double normal() const { return tip + heel; }
};

// A solver contact is a candidate between a ring segment and one rigid
// surface. Only candidates on the same pad share a spring and damper.
class Pads {
  int body, plate, tip, heel, center;
  bool smooth;
  patch::Response response;
  const mjModel* model;
  std::array<int,2> hinge{-1,-1};
  std::vector<int> joints;
  std::array<std::vector<mjContact*>,2> patch;
  std::vector<mjtNum> rows, reaction, projected;
  static int ring(const mjContact& c) {
    return c.flex[1]==0 ? 1 : c.flex[0]==0 ? 0 : -1;
  }
 public:
  int inner() const { return heel; }
  Pads(mjModel* m, bool hook, bool frictionless, bool clip,const std::string& prefix="left_",
       patch::Response pad_response={})
      : body(mj_name2id(m,mjOBJ_BODY,(prefix+"tool").c_str())),
        plate(mj_name2id(m,mjOBJ_BODY,"plate")),
        tip(mj_name2id(m,mjOBJ_GEOM,(prefix+"terminal").c_str())),
        heel(mj_name2id(m,mjOBJ_GEOM,(prefix+"heel").c_str())),
        center(mj_name2id(m,mjOBJ_SITE,(prefix+"tool_tip").c_str())),
        smooth(frictionless), response(pad_response), model(m), reaction(m->nv), projected(m->nv) {
    if (body<=0 || plate<=0 || tip<0 || hook!=(heel>=0))
      throw std::runtime_error("Expected separate working surfaces");
    if (!clip && m->geom_bodyid[tip]!=body) throw std::runtime_error("Invalid fixed tip");
    if (!clip && hook && (m->geom_bodyid[heel]!=body || m->geom_type[heel]!=mjGEOM_SPHERE ||
        m->geom_type[tip]!=mjGEOM_SPHERE ||
        std::abs(mju_dist3(m->geom_pos+3*tip,m->geom_pos+3*heel)-.002)>1e-10))
      throw std::runtime_error("Invalid fixed hook");
    for (int i=0;i<6;++i) {
      const auto name=prefix+"joint"+std::to_string(i+1);
      const int j=mj_name2id(m,mjOBJ_JOINT,name.c_str());
      if (j<0) throw std::runtime_error("Missing arm joint");
      joints.push_back(m->jnt_dofadr[j]);
    }
    patch::configure(m,body,smooth,response);
    if (clip) {
      if (!hook || m->geom_bodyid[tip]==m->geom_bodyid[heel])
        throw std::runtime_error("Missing opposing finger");
      for (int geom:{tip,heel}) {
        int jaw=m->geom_bodyid[geom];
        if (m->body_parentid[jaw]!=body) {
          const int h=m->body_jntadr[jaw];
          if (m->body_jntnum[jaw]!=1 || m->jnt_type[h]!=mjJNT_HINGE || m->jnt_stiffness[h]<=0)
            throw std::runtime_error("Invalid blade joint");
          hinge[geom==heel]=h;
          joints.push_back(m->jnt_dofadr[h]);
          patch::configure(m,jaw,smooth,response);
          jaw=m->body_parentid[jaw];
        }
        const int j=m->body_jntadr[jaw];
        if (m->geom_type[geom]!=mjGEOM_SPHERE || m->body_parentid[jaw]!=body ||
            m->body_jntnum[jaw]!=1 || m->jnt_type[j]!=mjJNT_SLIDE || m->jnt_stiffness[j]<=0)
          throw std::runtime_error("Invalid passive jaw");
        patch::configure(m,jaw,smooth,response);
        joints.push_back(m->jnt_dofadr[j]);
      }
    }
  }

  void prepare(mjData* d) {
    for (auto& p : patch) p.clear();
    for (int i=0; i<d->ncon; ++i) {
      auto& c=d->contact[i];
      const int side=ring(c);
      if (side<0 || c.efc_address<0 || c.dist>=0) continue;
      const int geom=c.geom[1-side];
      if (geom==tip) patch[0].push_back(&c);
      if (heel>=0 && geom==heel) patch[1].push_back(&c);
    }
    for (int i=0;i<2;++i) {
      if (hinge[i]>=0) for (auto* c:patch[i]) blade_impedance(model,d,*c,hinge[i],response);
      patch::split_compliance(patch[i],response);
    }
  }

  double max_impedance() const {
    double peak=0;
    for (const auto& pad:patch) for (const auto* c:pad) peak=std::max(peak,c->solimp[0]);
    return peak;
  }

  Load measure(const mjModel* m, mjData* d,const Pads* other=nullptr,int tray_base=-1) {
    Load load;
    double inward_x=1,inward_y=0;  // The single picker works at the -X meridian.
    if (other) {
      if (model!=m || other->model!=m || other->body==body || center<0 || heel<0 || other->heel<0)
        throw std::runtime_error("Expected two independent pad pairs");
      const auto* p=d->site_xpos+3*center;
      const double x=p[0]-d->xpos[3*plate],y=p[1]-d->xpos[3*plate+1];
      const double radius=std::hypot(x,y);
      if (!(radius>0)) throw std::runtime_error("Undefined clip meridian");
      inward_x=-x/radius;
      inward_y=-y/radius;
    }
    bool check=false;
    for (int i=0; i<d->ncon; ++i) {
      const auto& c=d->contact[i];
      if (c.efc_address<0) continue;
      if (!std::isfinite(c.dist)) throw std::runtime_error("Invalid contact depth");
      load.overlap=std::max(load.overlap,-c.dist);
      const int side=ring(c);
      if (side<0) { load.strike=true; continue; }
      const int geom=c.geom[1-side];
      if (geom<0) throw std::runtime_error("Unexpected self-contact");
      if (m->geom_bodyid[geom]==plate || geom==tray_base) continue;
      // Each clip projects only its own pad rows. Overlap and rigid strikes
      // remain global, as does contact on either clip outside its two pads.
      if (other && (geom==other->tip || geom==other->heel)) continue;
      if (geom!=tip && geom!=heel) {
        if (!load.other) load.other_geom=geom;
        load.other=true;
        continue;
      }

      mjtNum f[6]{}, world[3]{};
      mj_contactForce(m,d,i,f);
      if (c.dim!=(smooth ? 1 : 3) || f[0]<-1e-10 || !std::isfinite(f[0]+f[1]+f[2]) ||
          std::hypot(f[1],f[2])>(smooth ? 0 : .70*f[0])+1e-8 ||
          (!smooth && std::abs(c.friction[0]-.70)>1e-8))
        throw std::runtime_error("Invalid pad reaction");
      (geom==tip ? load.tip : load.heel) += f[0];
      // Adjacent edges share the pad force at the deepest contact.
      double& depth=geom==tip ? load.tip_overlap : load.heel_overlap;
      depth=std::max(depth,-c.dist);

      // Frame axes are rows. Positive force acts on the second object.
      mju_mulMatTVec3(world,c.frame,f);
      if (side==0) mju_scl3(world,world,-1);
      load.radial+=inward_x*world[0]+inward_y*world[1];
      load.vertical+=world[2];
      if (!check) {
        rows.assign(d->nefc,0);
        std::fill(reaction.begin(),reaction.end(),0);
        check=true;
      }
      for (int j=0; j<c.dim; ++j) rows[c.efc_address+j]=d->efc_force[c.efc_address+j];
      mju_scl3(world,world,-1);
      mj_applyFT(m,d,world,nullptr,c.pos,m->geom_bodyid[geom],reaction.data());
    }
    if (check) {
      // Project the pad rows onto the arm, slide and bending joints.
      mj_mulJacTVec(m,d,projected.data(),rows.data());
      for (const int v:joints) {
        if (!std::isfinite(reaction[v]+projected[v]) || std::abs(reaction[v]-projected[v])>1e-9)
          throw std::runtime_error("Pad forces disagree with the arm reaction");
      }
    }
    return load;
  }
};
}  // namespace oring::extraction
