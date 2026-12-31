#pragma once
#include "patch.h"
#include <array>
#include <cmath>
#include <numbers>
#include <string>
#include <string_view>

namespace oring::extraction {
// Integrate the quintic velocity ramps analytically. Constant speed
// through first touch avoids the original peak speed at mid insertion.
inline double insertion_fraction(double t,double finish) {
  constexpr double brake=.020;
  const double span=finish-.005,u=std::clamp(t-.005,0.,span);
  auto area=[](double x){return x*x*x*x*(2.5+x*(-3+x));};
  if (u<brake) return brake*area(u/brake)/(span-brake);
  if (u>span-brake) return 1-brake*area((span-u)/brake)/(span-brake);
  return (u-brake/2)/(span-brake);
}

struct Setting {
  double radial=0,tangent=0,depth=0,pitch=0,young=200,ratio=1;
  bool operator==(const Setting&) const = default;
};

// Wrist offsets in um and degrees, elastic modulus in GPa. Apply the
// same pose error throughout approach, engagement, lift and hold.
inline Setting setting(std::string_view mode) {
  if (mode=="rigid") return {.young=0};
  if (mode=="soft") return {.young=180};
  if (mode=="stiff") return {.young=220};
  if (mode=="inward") return {-50};
  if (mode=="outward") return {50};
  if (mode=="left") return {0,-50};
  if (mode=="right") return {0,50};
  if (mode=="steep") return {.pitch=.5};
  if (mode=="flat") return {.pitch=-.5};
  const double sign=mode.starts_with("out_")?1:mode.starts_with("in_")?-1:0;
  const auto suffix=mode.substr(sign<0?3:sign>0?4:0);
  if (suffix=="low") return {25*sign,0,25};
  if (suffix=="high") return {25*sign,0,-25};
  if (suffix=="deep") return {50*sign,0,50};
  if (suffix=="raised") return {50*sign,0,-50};
  if (suffix=="up35") return {50*sign,0,-35};
  if (suffix=="up37p5") return {50*sign,0,-37.5};
  if (suffix=="up40") return {50*sign,0,-40};
  if (suffix=="up42p5") return {50*sign,0,-42.5};
  if (suffix=="up45") return {50*sign,0,-45};
  if (suffix=="up47p5") return {50*sign,0,-47.5};
  // Compare damping at a near-limit seat and the worst observed offset.
  if (suffix.starts_with("z") && sign>=0) {
    Setting p{.radial=50*sign,.depth=sign?-50.:-40.};
    if (suffix=="z03") p.ratio=.03;
    else if (suffix=="z25") p.ratio=.25;
    else if (suffix=="z50") p.ratio=.5;
    else if (suffix=="z150") p.ratio=1.5;
    else if (suffix!="z100") throw std::runtime_error("Unknown damping ratio");
    return p;
  }
  if (mode=="nominal" || mode=="half" || mode=="smooth" || mode=="clear") return {};
  throw std::runtime_error("Unknown placement");
}

inline size_t blade_count(std::string_view experiment) {
  return experiment=="bend"?12:experiment=="margin"?18:21;
}

inline bool blade_case(std::string_view experiment,size_t i,std::string_view mode,
                       int nodes,double dt) {
  static constexpr std::string_view core[]={
    "nominal","nominal","nominal","half","clear","smooth","rigid","soft","stiff","nominal","nominal",
    "inward","outward","left","right","low","high","in_low","out_low","in_high","out_high"};
  static constexpr std::string_view margin[]={
    "nominal","nominal","nominal","half","clear","smooth","steep","flat","deep","raised",
    "in_deep","out_deep","in_raised","out_raised","inward","outward","outward","outward"};
  const bool edge=experiment=="margin";
  if (i>=blade_count(experiment)) return false;
  if (experiment=="bend" && i==11) return mode=="smooth" && nodes==96 && dt==12.5e-6;
  return mode==(edge?margin[i]:core[i]) &&
         nodes==((i==1 || (edge && i==16))?192:96) &&
         dt==((i==2 || (edge && i==17))?25e-6:(!edge && i==9)?12.5e-6:
             (!edge && i==10)?6.25e-6:50e-6);
}

// A single bending coordinate matches both the tip displacement FL³/(3EI)
// and slope FL²/(2EI) of an end-loaded rectangular cantilever.
struct Beam {
  static constexpr double length=.00230,width=.00072,thick=.000076,arm=2*length/3;
  static constexpr double inertia=width*thick*thick*thick/12;
  static constexpr double modal_mass=7800*(width*thick*length*33/140+
      4*std::numbers::pi*70e-6*70e-6*70e-6/3);
  // Fraction of critical damping of the unloaded first bending mode.
  double young,damping_ratio=1.;
  double spring() const { return 3*young*1e9*inertia/(length*length*length); }
  double torque() const { return spring()*arm*arm; }
  double damping() const { return 2*damping_ratio*std::sqrt(spring()*modal_mass)*arm*arm; }
  double stress(double tip) const { return 1.5*young*1e9*thick*tip/(length*length); }
  // Largest difference between the beam's cubic shape and the two
  // straight segments occurs at the hinge, one third from the clamp.
  static double allowance(double tip) { return tip*4/27; }
};

struct Deflection {
  std::array<double,2> peak{},mean{},current{};
  double stress=0,gap=0;
  int retained=0;

  double maximum() const { return std::max(peak[0],peak[1]); }
};

struct Blades {
  Beam beam;
  std::array<int,2> hinges{-1,-1};

  Blades(mjModel* m,const Setting& p,const std::string& prefix="left_"):beam{p.young,p.ratio} {
    for (int i=0;i<2;++i) {
      const auto name=prefix+(i?"inner_bend":"outer_bend");
      const int j=hinges[i]=mj_name2id(m,mjOBJ_JOINT,name.c_str());
      if (!p.young && j<0) continue;
      if (j<0 || !p.young || m->jnt_type[j]!=mjJNT_HINGE || m->jnt_limited[j] ||
          std::abs(m->jnt_axis[3*j]-1)>1e-10 || m->opt.integrator!=mjINT_DISCRETE)
        throw std::runtime_error("Wrong blade model");
      m->jnt_stiffness[j]=beam.torque();
      m->dof_damping[m->jnt_dofadr[j]]=beam.damping();
    }
  }

  double sample(const mjModel* m,const mjData* d,Deflection& b,bool preload) const {
    double maximum=0;
    for (int i=0;i<2;++i) {
      const int j=hinges[i];
      if (j<0) continue;
      // Read the relative leaf rotation, excluding the slide opening.
      const double angle=std::abs(d->qpos[m->jnt_qposadr[j]]);
      if (!std::isfinite(angle)) throw std::runtime_error("Nonfinite blade motion");
      const double tip=Beam::arm*angle;
      b.current[i]=tip;
      maximum=std::max(maximum,tip);
      b.peak[i]=std::max(b.peak[i],tip);
      if (preload) b.mean[i]+=tip;
    }
    b.stress=std::max(b.stress,beam.stress(maximum));
    return maximum;
  }
};

// The distal body is much lighter than its carriage. Preserve the same
// elastic pad stiffness as the rigid run. MuJoCo's discrete integrator
// scales its contact diagonal by the effective / bare inverse inertia
// ratio. Include the hinge spring and damper in that ratio before sharing
// the pad between adjacent ring edges.
inline void blade_impedance(const mjModel* m,const mjData* d,mjContact& c,int hinge,
                            patch::Response response={}) {
  const int row=c.efc_address,v=m->jnt_dofadr[hinge];
  const bool sparse=mj_isSparse(m);
  const int start=sparse?d->efc_J_rowadr[row]:row*m->nv;
  const int count=sparse?d->efc_J_rownnz[row]:m->nv;
  double bare=0,effective=0;
  const double dt=m->opt.timestep;
  for (int k=0;k<count;++k) {
    const int col=sparse?d->efc_J_colind[start+k]:k;
    const double jac=d->efc_J[start+k];
    if (!jac) continue;
    const double mass=d->M[m->M_rowadr[col]+m->M_rownnz[col]-1];
    const double added=col==v ? dt*(m->dof_damping[v]+dt*m->jnt_stiffness[hinge]) : 0.;
    bare+=jac*jac/mass;
    effective+=jac*jac/(mass+added);
  }
  const double inverse=d->efc_diagA[row]*(effective/bare);
  c.solimp[0]=c.solimp[1]=patch::tip_impedance(1/inverse,response);
}

inline void test_blade() {
  const Beam beam{200};
  const double force=.014;
  const double angle=force*Beam::arm/beam.torque();
  const double displacement=angle*Beam::arm;
  if (std::abs(displacement*1e6-10.78)>.02 || std::abs(angle-.00703)>.00002 ||
      std::abs(beam.stress(displacement)*1e-6-46.46)>.1 ||
      std::abs(Beam::allowance(displacement)*1e6-1.6)>.02 ||
      setting("in_low")!=Setting{-25,0,25} || setting("out_raised")!=Setting{50,0,-50} ||
      setting("high")!=Setting{0,0,-25} || setting("in_up42p5")!=Setting{-50,0,-42.5} ||
      setting("out_z25")!=Setting{.radial=50,.depth=-50,.ratio=.25} ||
      setting("z03")!=Setting{.depth=-40,.ratio=.03} ||
      std::abs(Beam{200,.25}.damping()/beam.damping()-.25)>1e-12)
    throw std::runtime_error("Invalid beam or offset convention");
}
}  // namespace oring::extraction
