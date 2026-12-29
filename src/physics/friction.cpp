// Horizontal momentum balance for an unpinned ring on its original groove floor.
#include <mujoco/mujoco.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>

namespace {
constexpr double interval = 0.020;  // settle, drive, coast (seconds each)

struct Motion {
  double x, vx;
};

Motion advance(const mjModel* m, mjData* d, int floor, double acceleration, double& penetration) {
  const int nodes = m->flex_vertnum[0];
  for (int i = 0; i < nodes; ++i) {
    const int body = m->flex_vertbodyid[i];
    d->xfrc_applied[6 * body] = m->body_mass[body] * acceleration;
  }

  const int steps = std::lround(interval / m->opt.timestep);
  const double start = d->time;
  bool supported = false;
  for (int k = 0; k < steps; ++k) {
    mj_step(m, d);
    for (const auto& warning : d->warning)
      if (warning.number) throw std::runtime_error("MuJoCo warning");
    for (int j = 0; j < d->ncon; ++j) {
      const auto& c = d->contact[j];
      if (!((c.geom[0] == floor && c.flex[1] == 0) || (c.geom[1] == floor && c.flex[0] == 0)))
        throw std::runtime_error("Contact outside floor");
      if (!std::isfinite(c.dist)) throw std::runtime_error("Nonfinite contact");
      supported |= c.efc_address >= 0;
      penetration = std::max(penetration, -c.dist);
    }
  }
  if (!supported || std::abs(d->time - start - interval) > 1e-10)
    throw std::runtime_error("Missing support or incorrect interval");

  // Refresh positions and velocities at the same endpoint before comparing impulses.
  mj_forward(m, d);
  double mass = 0, moment = 0, momentum = 0;
  for (int i = 0; i < nodes; ++i) {
    const int body = m->flex_vertbodyid[i];
    mjtNum velocity[6];
    mj_objectVelocity(m, d, mjOBJ_BODY, body, velocity, 0);
    mass += m->body_mass[body];
    moment += m->body_mass[body] * d->xipos[3 * body];
    momentum += m->body_mass[body] * velocity[3];
  }
  if (!(mass > 0) || !std::isfinite(moment) || !std::isfinite(momentum))
    throw std::runtime_error("Invalid mass or motion");
  return {moment / mass, momentum / mass};
}
}  // namespace

int main(int argc, char** argv) try {
  if (argc != 3) throw std::runtime_error("Usage: oring_friction scene.xml friction.csv");
  char error[1024]{};
  std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model(
      mj_loadXML(argv[1], nullptr, error, sizeof(error)), mj_deleteModel);
  if (!model || *error) throw std::runtime_error(*error ? error : "Model load failed");
  auto* m = model.get();
  const int floor = mj_name2id(m, mjOBJ_GEOM, "groove_floor");
  const double g = -m->opt.gravity[2];
  if (floor < 0 || m->nflex != 1 || mj_name2id(m, mjOBJ_FLEX, "ring") != 0 ||
      m->flex_dim[0] != 1 || m->nv != 3*m->flex_vertnum[0] || !(g > 0) ||
      m->opt.gravity[0] != 0 || m->opt.gravity[1] != 0 ||
      m->geom_friction[3*floor] != 0.45 || m->flex_friction[0] != 0.45)
    throw std::runtime_error("Expected a free ring and nominal floor friction");
  const double seat = m->geom_pos[3*floor+2] + m->geom_size[3*floor+2];
  const char plate = std::abs(seat - .00530) < 1e-10 ? 'A' : 'B';
  if (plate == 'B' && std::abs(seat - .00480) > 1e-10)
    throw std::runtime_error("Unknown plate");

  // Remove lateral stops only in this diagnostic. Leave the floor and ring intact.
  for (int i = 0; i < m->ngeom; ++i)
    if (i != floor) m->geom_contype[i] = m->geom_conaffinity[i] = 0;

  std::ofstream out;
  out.exceptions(std::ios::failbit | std::ios::badbit);
  out.open(argv[2], std::ios::app);
  if (std::filesystem::file_size(argv[2]) == 0)
    out << "plate,nodes,dt_s,mu,drive_g,travel_m,end_speed_m_s,residual_speed_m_s,"
           "resistance_g,peak_penetration_m,valid\n";

  struct Load { double mu, drive; };
  for (auto [mu, drive] : {Load{.45, .18}, Load{.45, .80}, Load{.20, .80}, Load{0, .80}}) {
    // Equal-priority surfaces mix by maximum. Normal-only contact avoids a
    // simulator friction floor in the final negative control.
    m->geom_friction[3*floor] = m->flex_friction[0] = mu;
    if (mu == 0) m->geom_condim[floor] = m->flex_condim[0] = 1;
    std::unique_ptr<mjData, decltype(&mj_deleteData)> data(mj_makeData(m), mj_deleteData);
    if (!data) throw std::runtime_error("Allocation failed");
    double penetration = 0;
    const auto start = advance(m, data.get(), floor, 0, penetration);
    const auto end = advance(m, data.get(), floor, drive*g, penetration);
    const auto coast = advance(m, data.get(), floor, 0, penetration);

    // F_resist / (m g) = F_applied / (m g) - delta_v / (g delta_t).
    const double resistance = drive - (end.vx - start.vx) / (g * interval);
    const double travel = end.x - start.x;
    const double speed = g * interval * std::max(0.0, drive - mu);
    const double residual = std::max(0.0, speed - mu*g*interval);
    const double distance = 0.5 * speed * interval;
    const bool valid = std::abs(start.vx) < 1e-5 && penetration < 5e-6 &&
                       std::abs(resistance - std::min(drive, mu)) < .03 &&
                       std::abs(travel - distance) < std::max(5e-6, 0.05 * distance) &&
                       std::abs(coast.vx - residual) < .003;
    out << std::setprecision(15) << plate << ',' << m->flex_vertnum[0] << ',' << m->opt.timestep
        << ',' << mu << ',' << drive << ',' << travel << ',' << end.vx << ',' << coast.vx
        << ',' << resistance << ',' << penetration << ',' << valid << '\n';
  }
  out.close();
  return 0;
} catch (const std::exception& e) {
  std::cerr << "Friction test failed: " << e.what() << '\n';
  return 2;
}
