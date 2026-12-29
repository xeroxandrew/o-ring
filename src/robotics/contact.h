#pragma once
#include "arms.h"

namespace oring {

// Begin each trial just above the seal. Only the reset sets qpos. During
// measurement the two physical arms move exclusively through their servos.
class ContactDrive {
  using Vec = std::array<double, 3>;
  Arms arms;
  const mjModel* m;
  int edge;
  double pitch, level;
  bool clear;
  Vec offset{};  // Terminal surface relative to the left grasp site.
  static constexpr double radius = .01426, base = .34;

  static double ramp(double t, double a, double b) {
    const double x = std::clamp((t-a)/(b-a), 0., 1.);
    return x*x*x*(10 + x*(-15 + 6*x));
  }

  Vec target(double t) const {
    const double stroke = ramp(t, .02, .09) - ramp(t, .22, .29);
    const double gap = std::lerp(.00035, clear ? .00015 : -.00004, stroke);
    return {-radius, .00030*ramp(t, .14, .20), level + gap};
  }

  Arms::Pose pose(double t) const {
    const auto p = target(t);
    const double radial = std::hypot(p[0]+base, p[1]);
    const double arm_x = std::sqrt(radial*radial - offset[1]*offset[1]);
    auto angles = Arms::solve(base-arm_x+offset[0], p[2]-offset[2], pitch);
    angles[0] = std::atan2(p[1], p[0]+base) - std::atan2(offset[1], arm_x);
    return angles;
  }

  void reset(mjData* d, const Arms::Pose& left) {
    for (int i = 0; i < 2; ++i) {
      const auto& side = arms.sides[i];
      for (int j = 0; j < 6; ++j) {
        const int k = side.joint[j];
        const double q = i ? arms.goal[j] : left[j];
        if (!std::isfinite(q) || q < m->jnt_range[2*k] || q > m->jnt_range[2*k+1])
          throw std::runtime_error("Unreachable contact pose");
        d->qpos[m->jnt_qposadr[k]] = d->ctrl[side.drive[j]] = q;
      }
      d->qpos[side.finger[0]] = d->qpos[side.finger[1]] = d->ctrl[side.grip] = Arms::rail*.45;
    }
    mj_forward(m, d);
  }

 public:
  ContactDrive(const mjModel* model, mjData* d, double top, double degrees, bool miss)
      : arms(model, d), m(model), edge(arms.find(mjOBJ_GEOM, "left_terminal")),
        pitch(degrees*std::numbers::pi/180), level(top), clear(miss) {
    // Account for the hook bend using the actual forward kinematics. Use
    // the lowest cap surface, which can differ from the named end site.
    reset(d, Arms::solve(.06, .06, pitch));
    offset = point(d);
    mju_subFrom3(offset.data(), d->site_xpos + 3*arms.sides[0].site);
    reset(d, pose(0));
    if (error(d, 0) > 1e-7) throw std::runtime_error("Incorrect initial tool pose");
    command(d, true);
  }

  Vec point(const mjData* d) const {
    const auto* r = d->geom_xmat + 9*edge;
    const auto* x = d->geom_xpos + 3*edge;
    const auto* size = m->geom_size + 3*edge;
    const double h = r[8] < 0 ? size[1] : -size[1];
    return {x[0]+h*r[2], x[1]+h*r[5], x[2]+h*r[8]-size[0]};
  }

  double error(const mjData* d, double t) const {
    return mju_dist3(point(d).data(), target(t).data());
  }

  void command(mjData* d, bool initial=false) const {
    const auto q = pose(d->time), next = pose(d->time + m->opt.timestep);
    for (int i = 0; i < 2; ++i) {
      const auto& s = arms.sides[i];
      for (int j = 0; j < 6; ++j) {
        const int k = s.joint[j], a = s.drive[j], v = m->jnt_dofadr[k];
        const double kp = m->actuator_gainprm[a*mjNGAIN];
        const double kv = -m->actuator_biasprm[a*mjNBIAS+2];
        const double desired = i ? arms.goal[j] : q[j];
        const double rate = i ? 0 : (next[j]-q[j])/m->opt.timestep;
        const double e = desired - d->qpos[m->jnt_qposadr[k]];
        const double feedback = std::clamp(20*e + 2*kv*(rate-d->qvel[v])/kp, -.004, .004);
        const double feed = (d->qfrc_bias[v]-d->qfrc_gravcomp[v] + kv*rate)/kp;
        const auto* range = m->actuator_ctrlrange + 2*a;
        const double ctrl = std::clamp(desired + feedback + feed, range[0], range[1]);
        const double slew = 1.5*m->opt.timestep;
        d->ctrl[a] = initial ? ctrl : d->ctrl[a] + std::clamp(ctrl-d->ctrl[a], -slew, slew);
      }
    }
  }

  void check(const mjData* d) {
    arms.observe(d);
    if (!arms.in_range || arms.peak_speed >= 2 || arms.mismatch > .0015)
      throw std::runtime_error("Arm exceeded inspection limits");
  }
};

}  // namespace oring
