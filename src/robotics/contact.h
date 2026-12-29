#pragma once
#include "arms.h"
#include <functional>
#include <vector>

namespace oring {

// Begin each trial just above the seal. Only the reset sets qpos. During
// measurement the two physical arms move exclusively through their servos.
class ContactDrive {
  using Vec = std::array<double, 3>;
  Arms arms;
  const mjModel* m;
  int edge;
  double pitch, level, hold_extension;
  bool clear;
  Vec offset{};  // Terminal surface relative to the left grasp site.
  std::function<Vec(double)> path;
  std::vector<mjtNum> acceleration, velocity, effort, jacobian;
  static constexpr double radius = .01426, base = .34;

  static double ramp(double t, double a, double b) {
    const double x = std::clamp((t-a)/(b-a), 0., 1.);
    return x*x*x*(10 + x*(-15 + 6*x));
  }

  Vec target(double t) const {
    if (path) return path(t);
    const double stroke = ramp(t, .005, .065) - ramp(t, .22, .29);
    const double gap = std::lerp(.00035, clear ? .00015 : 0., stroke);
    return {-radius, .00030*ramp(t, .14, .20), level + gap};
  }

  Arms::Pose pose(double t) const {
    const auto p = target(t);
    const double radial = std::hypot(p[0]+base, p[1]);
    const double arm_x = std::sqrt(radial*radial - offset[1]*offset[1]);
    auto angles = Arms::solve(base-arm_x+offset[0], p[2]-offset[2], pitch);
    angles[0] = std::atan2(p[1], p[0]+base) - std::atan2(offset[1], arm_x);
    // Counter the base yaw with wrist roll so the pads lie on the same
    // tangent plane. Project both rotations onto the flank normal.
    if (path) {
      const double bearing=61*std::numbers::pi/180;
      angles[5]=angles[0]*std::sin(bearing)/(-std::cos(bearing+pitch));
    }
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
  ContactDrive(const mjModel* model, mjData* d, double top, double degrees, bool miss,
               std::function<Vec(double)> motion = {}, double extension=0)
      : arms(model, d), m(model), edge(arms.find(mjOBJ_GEOM, "left_terminal")),
        pitch(degrees*std::numbers::pi/180), level(top), hold_extension(extension), clear(miss), path(motion),
        acceleration(m->nv), velocity(m->nv), effort(m->nv), jacobian(3*m->nv) {
    // The last hook segment lies horizontally. Track the rounded end at
    // the named site even when the other end is fractionally lower.
    reset(d, Arms::solve(.06, .06, pitch));
    offset = point(d);
    mju_subFrom3(offset.data(), d->site_xpos + 3*arms.sides[0].site);
    reset(d, pose(0));
    if (error(d, 0) > 1e-7)
      throw std::runtime_error("Initial tip error in micrometers: " + std::to_string(error(d,0)*1e6));
    command(d, true);
  }

  Vec point(const mjData* d) const {
    const auto* x = d->site_xpos + 3*arms.tip;
    return {x[0], x[1], x[2]-m->geom_size[3*edge]};
  }

  double error(const mjData* d, double t) const {
    return mju_dist3(point(d).data(), target(t).data());
  }

  void command(mjData* d, bool initial=false) {
    const double dt = m->opt.timestep;
    const auto prev = pose(d->time-dt), q = pose(d->time), next = pose(d->time+dt);
    for (int j=0; j<6; ++j) {
      const int v = m->jnt_dofadr[arms.sides[0].joint[j]];
      velocity[v] = (q[j]-prev[j])/dt;
      acceleration[v] = (next[j]-2*q[j]+prev[j])/(dt*dt);
    }
    // Feed forward the inertia and bounded dry friction of the drives.
    // Exclude contact forces so the ring can resist the motion.
    mj_mulM(m,d,effort.data(),acceleration.data());
    // Arrive at the unloaded crown at rest. Ramp the requested downward
    // force through the arm's position servos using tau = J_tip^T F.
    // The measured contact load may differ due to friction and feedback.
    if (!path && !clear && d->time > .065 && d->time < .22) {
      const double load = .008*(ramp(d->time,.065,.095) - ramp(d->time,.20,.22));
      mj_jacSite(m,d,jacobian.data(),nullptr,arms.tip);
      for (int v=0; v<m->nv; ++v) effort[v] -= load*jacobian[2*m->nv+v];
    }
    for (int row=0; row<d->nefc; ++row) {
      if (d->efc_type[row]!=mjCNSTR_FRICTION_DOF) continue;
      const int v=d->efc_id[row];
      const double loss=d->efc_frictionloss[row];
      const double demand=acceleration[v]+d->efc_KBIP[4*row+1]*velocity[v];
      effort[v] += std::clamp(d->efc_D[row]*demand,-loss,loss);
    }
    for (int i = 0; i < 2; ++i) {
      const auto& s = arms.sides[i];
      for (int j = 0; j < 6; ++j) {
        const int k = s.joint[j], a = s.drive[j], v = m->jnt_dofadr[k];
        const double kp = m->actuator_gainprm[a*mjNGAIN];
        const double kv = -m->actuator_biasprm[a*mjNBIAS+2];
        const double desired = i ? arms.goal[j] : q[j];
        const double rate = velocity[v];
        const double e = desired - d->qpos[m->jnt_qposadr[k]];
        // Soften pitch-plane tracking for the loaded part of the stroke.
        const double loaded = ramp(d->time,.04,.07) - ramp(d->time-hold_extension,.24,.28);
        const double gain = !i && j>0 && j<=3 ? std::lerp(20.,3.,loaded) : 20.;
        const double feedback = std::clamp(gain*e + 2*kv*(rate-d->qvel[v])/kp, -.004, .004);
        const double feed = (effort[v]+d->qfrc_bias[v]-d->qfrc_gravcomp[v]+kv*rate)/kp;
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
      throw std::runtime_error("Arm exceeded inspection limits at ms "+std::to_string(d->time*1e3)+
          " speed "+std::to_string(arms.peak_speed)+" mismatch "+std::to_string(arms.mismatch)+
          " in range "+std::to_string(arms.in_range));
  }
};

}  // namespace oring
