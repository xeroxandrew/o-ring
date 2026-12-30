#pragma once

#include <mujoco/mujoco.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>
#include <ostream>
#include <stdexcept>
#include <string>

namespace oring {

// Symmetric inspection motion for the Menagerie YAM linear_4310. Coordinates
// are metres in the bench frame. The fixed wrist pitch aims each D405 inward.
class Arms {
  friend class ContactDrive;
  using Pose = std::array<double, 6>;
  using State = std::array<double, 14>;
  struct Side {
    int base, site, grip, finger[2], joint[6], drive[6];
  };

  static constexpr double rail = 0.0475;  // per finger, excluding negative squeeze
  static constexpr double start_x = 0.130, start_z = 0.200;
  static constexpr double goal_x = 0.078, goal_z = 0.105;
  static constexpr double start_open = 0.70, goal_open = 0.45;
  const mjModel* m;
  std::array<Side, 2> sides{};
  Pose start, goal;
  int tip;
  std::array<mjtNum, 3> goal_tip{};
  double hold_error = 0, tip_error = 0;
  int hold_samples = 0;
  double ik_error = 0, peak_speed = 0, peak_force = 0, mismatch = 0;
  int contact_steps = 0;
  bool in_range = true;

 public:
  // Planar elbow-up IK. After subtracting the fixed wrist-to-grasp vector,
  // the two effective links form a triangle. Link 3 has a 60 mm offset.
  static Pose solve(double x, double z, double pitch = std::numbers::pi / 4) {
    constexpr double upper = 0.264, reach = 0.074 + 0.0353 + 0.1347;
    const double fore = std::hypot(0.245, 0.060);
    const double r = 0.340 - 0.020 - x - reach * std::cos(pitch);
    const double h = z - 0.104 + reach * std::sin(pitch);
    const double d = std::hypot(r, h);
    if (d <= std::abs(upper - fore) || d >= upper + fore)
      throw std::runtime_error("YAM approach is unreachable");
    const double angle = std::acos((upper*upper + d*d - fore*fore) / (2*upper*d));
    const double shoulder = std::numbers::pi - std::atan2(h, r) - angle;
    const double elbow = shoulder + std::atan2(h - upper*std::sin(shoulder),
                                                r + upper*std::cos(shoulder))
                                  - std::atan2(0.060, 0.245);
    return {0, shoulder, elbow, shoulder - elbow - pitch, 0, 0};
  }

 private:
  int find(mjtObj kind, const std::string& name) const {
    const int id = mj_name2id(m, kind, name.c_str());
    if (id < 0) throw std::runtime_error("Missing YAM component " + name);
    return id;
  }

  bool arm_geom(int geom) const {
    if (geom < 0) return false;  // flex contact
    for (int b = m->geom_bodyid[geom]; b; b = m->body_parentid[b])
      if (b == sides[0].base || b == sides[1].base) return true;
    return false;
  }

  static double distance(const mjData* d, const Side& s, double x, double z) {
    const auto* p = d->site_xpos + 3 * s.site;
    return std::hypot(p[0] - x, p[1], p[2] - z);
  }

  double final_error(const mjData* d) const {
    return std::max(distance(d, sides[0], -goal_x, goal_z),
                    distance(d, sides[1],  goal_x, goal_z));
  }

  double travel(const mjData* d) const {
    return std::min(distance(d, sides[0], -start_x, start_z),
                    distance(d, sides[1],  start_x, start_z));
  }

 public:
  Arms(const mjModel* model, mjData* d, bool stock=false)
      : m(model), start(solve(start_x, start_z)), goal(solve(goal_x, goal_z)) {
    for (int i = 0; i < 2; ++i) {
      const std::string prefix = i ? "right_" : "left_";
      Side& s = sides[i];
      s.base = find(mjOBJ_BODY, prefix + "arm");
      s.site = find(mjOBJ_SITE, prefix + "grasp_site");
      s.grip = find(mjOBJ_ACTUATOR, prefix + "gripper");
      for (int j = 0; j < 2; ++j)
        s.finger[j] = m->jnt_qposadr[find(mjOBJ_JOINT, prefix + (j ? "right_finger" : "left_finger"))];
      for (int j = 0; j < 6; ++j) {
        const auto name = prefix + "joint" + std::to_string(j + 1);
        const int joint = s.joint[j] = find(mjOBJ_JOINT, name);
        const int drive = s.drive[j] = find(mjOBJ_ACTUATOR, name);
        const auto* range = m->jnt_range + 2 * joint;
        if (m->actuator_trnid[2*drive] != joint || !m->jnt_limited[joint] ||
            !m->actuator_ctrllimited[drive] || !m->actuator_forcelimited[drive] ||
            m->actuator_gainprm[mjNGAIN*drive] <= 0 ||
            std::min(start[j], goal[j]) < range[0] || std::max(start[j], goal[j]) > range[1])
          throw std::runtime_error("Invalid YAM joint or target range");
      }
    }

    tip = find(mjOBJ_SITE, stock ? "left_grasp_site" : "left_tool_tip");
    // Verify both IK endpoints against the loaded robot before starting time.
    // From the initial pose onward only actuator commands move the arms.
    for (bool end : {true, false}) {
      for (const auto& s : sides) {
        for (int j = 0; j < 6; ++j)
          d->qpos[m->jnt_qposadr[s.joint[j]]] = d->ctrl[s.drive[j]] = (end ? goal : start)[j];
        d->qpos[s.finger[0]] = d->qpos[s.finger[1]] = d->ctrl[s.grip] =
            rail * (end ? goal_open : start_open);
      }
      mj_forward(m, d);
      if (end) mju_copy3(goal_tip.data(), d->site_xpos + 3*tip);
      const double error = end ? final_error(d)
                               : std::max(distance(d, sides[0], -start_x, start_z),
                                          distance(d, sides[1],  start_x, start_z));
      if (!std::isfinite(error) || error > 1e-5)
        throw std::runtime_error("YAM IK and loaded grasp sites disagree");
      ik_error = std::max(ik_error, error);
    }
  }

  void command(mjData* d) const {
    const double t = std::clamp<double>(d->time, 0, 1);
    const double u = t*t*t * (10 + t*(-15 + 6*t));  // one second, zero endpoint rates
    const double du = 30*t*t*(1-t)*(1-t);
    for (const auto& s : sides) {
      for (int j = 0; j < 6; ++j) {
        const int a = s.drive[j], v = m->jnt_dofadr[s.joint[j]];
        const double kp = m->actuator_gainprm[a*mjNGAIN];
        const double kv = -m->actuator_biasprm[a*mjNBIAS + 2];
        const double rate = (goal[j] - start[j]) * du;
        // Offset the position servo for desired velocity and uncompensated load.
        const double bias = d->qfrc_bias[v] - d->qfrc_gravcomp[v];
        double desired = std::lerp(start[j], goal[j], u) + (bias + kv*rate) / kp;
        if (d->time >= 1.0) {
          // Close the remaining joint error during the unloaded hold. Ramp in
          // over 50 ms. Keep the extra servo offset within four milliradians.
          const double error = goal[j] - d->qpos[m->jnt_qposadr[s.joint[j]]];
          const double correction = 20*error - 2*kv*d->qvel[v]/kp;
          desired += std::min(1.0, (d->time - 1.0) / .05) * std::clamp(correction, -.004, .004);
        }
        const auto* range = m->actuator_ctrlrange + 2*a;
        const double slew = 1.5 * m->opt.timestep;
        d->ctrl[a] += std::clamp(std::clamp(desired, range[0], range[1]) - d->ctrl[a], -slew, slew);
      }
      d->ctrl[s.grip] = rail * std::lerp(start_open, goal_open, u);
    }
  }

  void observe(const mjData* d) {
    for (const auto& s : sides) {
      mismatch = std::max(mismatch, std::abs(d->qpos[s.finger[0]] - d->qpos[s.finger[1]]));
      for (int j : s.joint) {
        const double q = d->qpos[m->jnt_qposadr[j]], v = d->qvel[m->jnt_dofadr[j]];
        if (!std::isfinite(q) || !std::isfinite(v)) throw std::runtime_error("Nonfinite arm state");
        peak_speed = std::max(peak_speed, std::abs(v));
        in_range &= q >= m->jnt_range[2*j] && q <= m->jnt_range[2*j+1];
      }
    }
    bool hit = false;
    for (int i = 0; i < d->ncon; ++i) {
      const auto& c = d->contact[i];
      if (c.efc_address < 0 || !(arm_geom(c.geom[0]) || arm_geom(c.geom[1]))) continue;
      mjtNum force[6]{};
      mj_contactForce(m, d, i, force);
      peak_force = std::max(peak_force, std::hypot(force[0], force[1], force[2]));
      hit = true;
    }
    contact_steps += hit;
  }

  // Called with forward kinematics for the sampled time, including the very last state.
  void check_hold(const mjData* d, double time) {
    if (time < 1.4 - 1e-9) return;
    const double grasp = final_error(d);
    const double picker = mju_dist3(goal_tip.data(), d->site_xpos + 3*tip);
    if (!std::isfinite(grasp) || !std::isfinite(picker))
      throw std::runtime_error("Nonfinite hold measurement");
    hold_error = std::max(hold_error, grasp);
    tip_error = std::max(tip_error, picker);
    ++hold_samples;
  }

  State targets(const mjData* d) const {
    State a{};
    for (int i = 0; i < 2; ++i) {
      const auto& s = sides[i];
      for (int j = 0; j < 6; ++j) a[7*i+j] = d->ctrl[s.drive[j]];
      a[7*i+6] = d->ctrl[s.grip] / rail;
    }
    return a;
  }

  State state(const mjData* d) const {
    State q{};
    for (int i = 0; i < 2; ++i) {
      const auto& s = sides[i];
      for (int j = 0; j < 6; ++j) q[7*i+j] = d->qpos[m->jnt_qposadr[s.joint[j]]];
      q[7*i+6] = std::clamp((d->qpos[s.finger[0]] + d->qpos[s.finger[1]]) / (2*rail), 0.0, 1.0);
    }
    return q;
  }

  bool passed(const mjData* d) const {
    const auto q = state(d);
    return d->time >= 1.499 && in_range && !contact_steps && peak_speed < 2.0 &&
           travel(d) > 0.08 && mismatch < 0.0015 &&
           hold_samples == 1 + std::lround(0.1/m->opt.timestep) &&
           hold_error < 5e-5 && tip_error < 5e-5 &&
           std::abs(q[6] - goal_open) < 0.02 && std::abs(q[13] - goal_open) < 0.02;
  }

  void write_json(const mjData* d, std::ostream& out) const {
    const auto q = state(d);
    out << "{\"ik_error_m\":" << ik_error << ",\"final_error_m\":" << final_error(d)
        << ",\"hold_samples\":" << hold_samples << ",\"hold_error_m\":" << hold_error
        << ",\"tip_error_m\":" << tip_error
        << ",\"travel_m\":" << travel(d) << ",\"peak_joint_speed_rad_s\":" << peak_speed
        << ",\"arm_contact_steps\":" << contact_steps << ",\"peak_arm_contact_n\":" << peak_force
        << ",\"max_finger_mismatch_m\":" << mismatch << ",\"left_open\":" << q[6]
        << ",\"right_open\":" << q[13] << ",\"in_range\":" << (in_range ? "true" : "false")
        << ",\"passed\":" << (passed(d) ? "true" : "false") << '}';
  }
};

}  // namespace oring
