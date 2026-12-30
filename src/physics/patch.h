#pragma once
#include <mujoco/mujoco.h>
#include <algorithm>
#include <cmath>
#include <span>
#include <stdexcept>

namespace oring::patch {
// Limit the nominal elastic overlap to 2 um under 8 mN. In the
// elliptic cone the damping term also acts on slip velocity.
constexpr double stiffness = .008 / 2e-6;
constexpr double time_constant = .0003, damping_ratio = 1;
constexpr double tau = time_constant*damping_ratio;

// One response per tool. At unit damping ratio the elastic coefficient
// is k and the viscous coefficient is 2 k T.
struct Response {
  double stiffness=patch::stiffness;          // N/m
  double time_constant=patch::time_constant;  // s

  void check() const {
    if (!(stiffness>0 && time_constant>0 && std::isfinite(stiffness) && std::isfinite(time_constant)))
      throw std::runtime_error("Invalid pad response");
  }
};

inline double tip_impedance(double mass,Response response={}) {
  response.check();
  const double scale=response.time_constant*damping_ratio;
  const double impedance = 1 - mass/(response.stiffness*scale*scale);
  if (!(impedance > 0 && impedance < 1)) throw std::runtime_error("Invalid patch mass");
  return impedance;
}

inline void split_compliance(std::span<mjContact*> contacts,Response response={}) {
  if (contacts.empty()) return;
  response.check();
  double deepest = 0, sum = 0;
  for (auto* c : contacts) {
    deepest = std::min(deepest,c->dist);
    sum += c->dist;
  }
  const double ratio = sum/deepest;
  for (auto* c : contacts) {
    const double impedance = 1 - (1-c->solimp[0])*ratio;
    if (!(impedance > 0 && impedance < 1)) throw std::runtime_error("Invalid shared stiffness");
    c->solimp[0] = c->solimp[1] = impedance;
    // Damping acts on velocity even as the shallower penetration
    // vanishes. Give each contact its share of the patch damping by
    // depth. Keep tau = time constant * damping ratio unchanged.
    const double fraction = std::max(1e-6,c->dist/deepest);
    c->solref[0] = response.time_constant/fraction;
    c->solref[1] = damping_ratio*fraction;
  }
}

inline void configure(mjModel* m, int mount, bool smooth,Response response={}) {
  // A point tool sees a node mass proportional to edge length. For constant
  // stiffness, keep m_node / ((1-d) tau^2) fixed as the grid changes.
  // The supporting floor is distributed across the loop and stays unchanged.
  if (m->opt.cone != mjCONE_ELLIPTIC) throw std::runtime_error("Expected elliptic contact");
  // A time constant below two steps would be clamped by the solver.
  if (response.time_constant<2*m->opt.timestep) throw std::runtime_error("Pad response underresolved");
  const double impedance = tip_impedance(m->body_mass[m->flex_vertbodyid[0]],response);
  for (int i=0; i<m->ngeom; ++i) {
    if (m->geom_bodyid[i]!=mount) continue;
    m->geom_priority[i]=1;
    m->geom_condim[i]=smooth ? 1 : 3;
    m->geom_friction[3*i]=.70;
    m->geom_solref[mjNREF*i] = response.time_constant;
    m->geom_solref[mjNREF*i+1] = damping_ratio;
    mju_copy(m->geom_solimp+mjNIMP*i,m->flex_solimp,mjNIMP);
    m->geom_solimp[mjNIMP*i] = m->geom_solimp[mjNIMP*i+1] = impedance;
  }
}

inline void test_response() {
  // Two edges at unequal depths share a single pad. Doubling k and
  // halving T should double the force at rest and preserve the damper.
  struct Case { Response response; double force,damper; };
  constexpr Case cases[]={
    {{},.008,2.4},{{8000,.00015},.016,2.4},{{12000,.0001},.024,2.4},
    {{4000,.00015},.008,1.2},{{8000,.0003},.016,4.8},
    {{16000,.0003},.032,9.6},{{16000,.000075},.032,2.4},
    {{4000,.0012},.008,9.6},{{40000,.0003},.08,24},{{40000,.00015},.08,12},
    {{40000,.0006},.08,48},{{80000,.0003},.16,48},{{80000,.00045},.16,72},
    {{120000,.0003},.24,72},{{120000,.0001},.24,24}
  };
  auto check=[](double x,double expected) {
    if (!(std::abs(x-expected)<1e-12*std::max(1.,std::abs(expected))))
      throw std::runtime_error("Incorrect pad response");
  };
  check(tip_impedance(.001/96),.9710648148148148);
  check(tip_impedance(.001/96,{8000,.00015}),.9421296296296297);
  for (const auto& trial:cases) for (int nodes:{96,192}) {
    const double mass=.001/nodes;
    mjContact a{},b{};
    a.dist=-2e-6;
    b.dist=-1e-6;
    a.solimp[0]=b.solimp[0]=tip_impedance(mass,trial.response);
    mjContact* contacts[]={&a,&b};
    split_compliance(contacts,trial.response);
    double force=0,damper=0;
    for (const auto* c:contacts) {
      check(c->solimp[0],c->solimp[1]);
      const double scale=c->solref[0]*c->solref[1];
      check(scale,trial.response.time_constant);
      const double effective=mass/(1-c->solimp[0]);
      force-=c->dist*effective/(scale*scale);
      damper+=2*effective/c->solref[0];
    }
    check(force,trial.force);
    check(damper,trial.damper);
  }
}
}  // namespace oring::patch
