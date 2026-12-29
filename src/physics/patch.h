#pragma once
#include <mujoco/mujoco.h>
#include <algorithm>
#include <span>
#include <stdexcept>

namespace oring::patch {
// Limit the nominal elastic overlap to 2 um under 8 mN. In the
// elliptic cone the damping term also acts on slip velocity.
constexpr double stiffness = .008 / 2e-6;
constexpr double time_constant = .0003, damping_ratio = 1;
constexpr double tau = time_constant*damping_ratio;

inline double tip_impedance(double mass) {
  const double impedance = 1 - mass/(stiffness*tau*tau);
  if (!(impedance > 0 && impedance < 1)) throw std::runtime_error("Invalid patch mass");
  return impedance;
}

inline void split_compliance(std::span<mjContact*> contacts) {
  if (contacts.size() < 2) return;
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
    c->solref[0] = time_constant/fraction;
    c->solref[1] = damping_ratio*fraction;
  }
}

inline void configure(mjModel* m, int mount, bool smooth) {
  // A point tool sees a node mass proportional to edge length. For constant
  // stiffness, keep m_node / ((1-d) tau^2) fixed as the grid changes.
  // The supporting floor is distributed across the loop and stays unchanged.
  if (m->opt.cone != mjCONE_ELLIPTIC) throw std::runtime_error("Expected elliptic contact");
  const double impedance = tip_impedance(m->body_mass[m->flex_vertbodyid[0]]);
  for (int i=0; i<m->ngeom; ++i) {
    if (m->geom_bodyid[i]!=mount) continue;
    m->geom_priority[i]=1;
    m->geom_condim[i]=smooth ? 1 : 3;
    m->geom_friction[3*i]=.70;
    m->geom_solref[mjNREF*i] = time_constant;
    m->geom_solref[mjNREF*i+1] = damping_ratio;
    mju_copy(m->geom_solimp+mjNIMP*i,m->flex_solimp,mjNIMP);
    m->geom_solimp[mjNIMP*i] = m->geom_solimp[mjNIMP*i+1] = impedance;
  }
}
}  // namespace oring::patch
