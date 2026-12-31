#pragma once
#include "arms.h"
#include <functional>
#include <memory>
#include <vector>

namespace oring {

// Begin each trial just above the seal. Only the reset sets qpos. During
// measurement the two physical arms move exclusively through their servos.
class ContactDrive {
  using Vec = std::array<double, 3>;
  Arms arms;
  const mjModel* m;
  int edge, receiver_tip;
  double pitch, level, hold_extension, receiver_pitch;
  bool clear;
  Vec offset{};  // Terminal surface relative to the left grasp site.
  Vec receiver_offset{};  // Fixed jaw midpoint relative to the right grasp site.
  std::function<Vec(double)> path, receiver_path;
  std::vector<mjtNum> acceleration, velocity, effort, jacobian;
  static constexpr double radius = .01426, base = .34;
  static constexpr double carry_start = 1.35;
  static constexpr double spacing = .001;  // s between inverse kinematics samples
  std::array<std::vector<Arms::Pose>,2> route;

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

  Arms::Pose approach(double t, bool right=false) const {
    if (right && !receiver_path) return arms.goal;
    const auto p = right ? receiver_path(t) : target(t);
    const auto& lever = right ? receiver_offset : offset;
    // The station mounts the right base with a half turn about world Z.
    // Rotate both the target and the measured wrist lever into its frame.
    const double sign = right ? -1. : 1.;
    // The calibrated base displacement changes the reach in world space.
    // Arms::solve still takes its reach relative to the nominal .34 m base.
    const double origin=m->body_pos[3*arms.sides[right].base];
    const double x = sign*(p[0]-origin), y = sign*p[1], lateral = sign*lever[1];
    const double radial = std::hypot(x, y);
    if (!(radial > std::abs(lateral))) throw std::runtime_error("Tool offset exceeds reach");
    const double arm_x = std::sqrt(radial*radial - lateral*lateral);
    auto angles = Arms::solve(base-arm_x+sign*lever[0], p[2]-lever[2], right ? receiver_pitch : pitch);
    angles[0] = std::atan2(y,x) - std::atan2(lateral,arm_x);
    // Counter the base yaw with wrist roll so the pads lie on the same
    // tangent plane. Project both rotations onto the flank normal.
    if (!right && path) {
      const double bearing=61*std::numbers::pi/180;
      angles[5]=angles[0]*std::sin(bearing)/(-std::cos(bearing+pitch));
    }
    return angles;
  }

  // Translate the rigid tool mount from its pose at the end of the peel.
  // Keep both world rotations fixed as the bases turn. The slides and
  // blades remain passive. Only the scratch state sees these trial angles.
  void plan(double end) {
    if (!path || !receiver_path || !(end>carry_start && std::isfinite(end)))
      throw std::runtime_error("Invalid carry path");
    std::unique_ptr<mjData,decltype(&mj_deleteData)> scratch(mj_makeData(m),mj_deleteData);
    auto* d=scratch.get();
    if (!d) throw std::runtime_error("Cannot allocate carry state");
    std::vector<mjtNum> jac(6*m->nv);
    const int count=static_cast<int>(std::ceil((end-carry_start)/spacing));
    for (int i=0;i<2;++i) {
      const auto& side=arms.sides[i];
      const int body=m->site_bodyid[i?receiver_tip:arms.tip];
      const auto& motion=i?receiver_path:path;
      Arms::Pose q=approach(carry_start,i);
      auto update=[&] {
        for (int j=0;j<6;++j) d->qpos[m->jnt_qposadr[side.joint[j]]]=q[j];
        mj_kinematics(m,d);
      };
      update();
      const auto start=motion(carry_start);
      Vec origin{};
      mjtNum rotation[4];
      mju_copy3(origin.data(),d->xpos+3*body);
      mju_copy4(rotation,d->xquat+4*body);
      route[i].reserve(count+1);
      route[i].push_back(q);
      for (int k=1;k<=count;++k) {
        const double t=std::min(end,carry_start+k*spacing);
        const auto p=motion(t);
        const auto failure=[&](std::string cause) {
          return std::runtime_error("Carry IK "+cause+" side "+std::to_string(i)+
                                    " ms "+std::to_string(1000*t));
        };
        // The previous knot seeds a local Newton solve on the same branch.
        for (int iteration=0;;++iteration) {
          double error[6],inv[4],delta[4];
          for (int j=0;j<3;++j) error[j]=origin[j]+(p[j]-start[j])-d->xpos[3*body+j];
          mju_negQuat(inv,d->xquat+4*body);
          mju_mulQuat(delta,rotation,inv);
          mju_quat2Vel(error+3,delta,1);
          const double residual=mju_norm(error,6);
          if (residual<1e-12) break;
          if (!std::isfinite(residual) || iteration>=6)
            throw failure("residual times 1e9 "+std::to_string(1e9*residual));
          mj_comPos(m,d);
          mj_jacBody(m,d,jac.data(),jac.data()+3*m->nv,body);
          double J[36],normal[36],rhs[6],dq[6];
          for (int r=0;r<6;++r) for (int j=0;j<6;++j)
            J[6*r+j]=jac[r*m->nv+m->jnt_dofadr[side.joint[j]]];
          mju_mulMatTMat(normal,J,J,6,6,6);
          mju_mulMatTVec(rhs,J,error,6,6);
          if (mju_cholFactor(normal,6,1e-14)!=6) throw failure("singular Jacobian");
          mju_cholSolve(dq,normal,rhs,6);
          for (int j=0;j<6;++j) q[j]+=dq[j];
          update();
        }
        for (int j=0;j<6;++j) {
          const auto* range=m->jnt_range+2*side.joint[j];
          const double rate=std::abs(q[j]-route[i].back()[j])/spacing;
          if (!(q[j]>=range[0] && q[j]<=range[1] && rate<=1.5))
            throw failure("joint "+std::to_string(j+1)+" angle "+std::to_string(q[j])+
                          " rate "+std::to_string(rate));
        }
        route[i].push_back(q);
      }
    }
  }

  // Cubic interpolation keeps the reference velocity continuous across
  // knots for the acceleration feedforward at the finer physics step.
  Arms::Pose pose(double t,bool right=false) const {
    const auto& knots=route[right];
    if (t<=carry_start || knots.empty()) return approach(t,right);
    const double x=(t-carry_start)/spacing;
    const int last=static_cast<int>(knots.size())-1;
    if (x>=last) return knots.back();
    const int k=static_cast<int>(x);
    const double u=x-k,v=1-u;
    Arms::Pose q;
    for (int j=0;j<6;++j) {
      const double a=knots[k][j],b=knots[k+1][j];
      const double da=k ? .5*(b-knots[k-1][j]) : 0;
      const double db=k+1<last ? .5*(knots[k+2][j]-a) : 0;
      q[j]=a+u*(u*(3-2*u)*(b-a)+v*(v*da-u*db));
    }
    return q;
  }

  void reset(mjData* d, const Arms::Pose& left, const Arms::Pose& right) {
    for (int i = 0; i < 2; ++i) {
      const auto& side = arms.sides[i];
      for (int j = 0; j < 6; ++j) {
        const int k = side.joint[j];
        const double q = i ? right[j] : left[j];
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
               std::function<Vec(double)> motion = {}, double extension=0,
               std::function<Vec(double)> receiver = {}, double receiver_degrees=55.,
               double carry_end=0)
      : arms(model, d), m(model), edge(arms.find(mjOBJ_GEOM, "left_terminal")),
        receiver_tip(receiver ? arms.find(mjOBJ_SITE, "right_tool_tip") : -1),
        pitch(degrees*std::numbers::pi/180), level(top), hold_extension(extension),
        receiver_pitch(receiver_degrees*std::numbers::pi/180), clear(miss),
        path(motion), receiver_path(receiver),
        acceleration(m->nv), velocity(m->nv), effort(m->nv), jacobian(3*m->nv) {
    // The last hook segment lies horizontally. Track the rounded end at
    // the named site even when the other end is fractionally lower.
    reset(d, Arms::solve(.06, .06, pitch),
          receiver_path ? Arms::solve(.06, .06, receiver_pitch) : arms.goal);
    offset = point(d);
    mju_subFrom3(offset.data(), d->site_xpos + 3*arms.sides[0].site);
    if (receiver_path) {
      receiver_offset = receiver_point(d);
      mju_subFrom3(receiver_offset.data(), d->site_xpos + 3*arms.sides[1].site);
    }
    if (carry_end!=0) plan(carry_end);
    reset(d, pose(0), pose(0,true));
    if (error(d, 0) > 1e-7)
      throw std::runtime_error("Initial tip error in micrometers: " + std::to_string(error(d,0)*1e6));
    if (receiver_path && !(receiver_error(d,0) <= 1e-7))
      throw std::runtime_error("Initial receiver error in micrometers: " +
                               std::to_string(receiver_error(d,0)*1e6));
    command(d, true);
  }

  Vec point(const mjData* d) const {
    const auto* x = d->site_xpos + 3*arms.tip;
    return {x[0], x[1], x[2]-m->geom_size[3*edge]};
  }

  double error(const mjData* d, double t) const {
    return mju_dist3(point(d).data(), target(t).data());
  }

  Vec receiver_point(const mjData* d) const {
    if (!receiver_path) throw std::runtime_error("No receiver motion specified");
    const auto* p = d->site_xpos + 3*receiver_tip;
    return {p[0], p[1], p[2]};
  }

  double receiver_error(const mjData* d, double t) const {
    const auto p = receiver_point(d);
    return mju_dist3(p.data(), receiver_path(t).data());
  }

  std::array<Arms::Pose,2> targets(double t) const {
    return {pose(t),pose(t,true)};
  }

  std::array<Arms::Pose,2> command(mjData* d, bool initial=false) {
    const double dt = m->opt.timestep;
    const auto q=targets(d->time);
    for (int i=0; i<2; ++i) {
      const auto prev = pose(d->time-dt,i);
      const auto next = pose(d->time+dt,i);
      for (int j=0; j<6; ++j) {
        const int k = arms.sides[i].joint[j], v = m->jnt_dofadr[k];
        if (!std::isfinite(q[i][j]) || q[i][j]<m->jnt_range[2*k] || q[i][j]>m->jnt_range[2*k+1])
          throw std::runtime_error("Contact path exceeds YAM joint range");
        velocity[v] = (q[i][j]-prev[j])/dt;
        acceleration[v] = (next[j]-2*q[i][j]+prev[j])/(dt*dt);
      }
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
        const double desired = q[i][j];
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
    return q;
  }

  double peak_speed() const { return arms.peak_speed; }

  void check(const mjData* d) {
    arms.observe(d);
    if (!arms.in_range || arms.peak_speed >= 2 || arms.mismatch > .0015)
      throw std::runtime_error("Arm exceeded inspection limits at ms "+std::to_string(d->time*1e3)+
          " speed "+std::to_string(arms.peak_speed)+" mismatch "+std::to_string(arms.mismatch)+
          " in range "+std::to_string(arms.in_range));
  }
};

}  // namespace oring
