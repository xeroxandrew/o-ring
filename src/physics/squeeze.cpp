// In-plane deformation under opposing loads. The groove walls remain active.
#include <mujoco/mujoco.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <numbers>
#include <stdexcept>
#include <vector>

namespace {
using std::numbers::pi;

struct Load {
  int body;
  double x, y;
};

void measure(const mjModel* m, int floor, char plate, double force, std::ostream& out) {
  std::unique_ptr<mjData, decltype(&mj_deleteData)> data(mj_makeData(m), mj_deleteData);
  auto* d = data.get();
  if (!d) throw std::runtime_error("Allocation failed");
  mj_forward(m, d);

  // Smooth radial traction over two 60-degree arcs, normalized to the
  // prescribed X resultant per side. Weights follow the material points.
  const int n = m->flex_vertnum[0];
  std::vector<Load> loads;
  int left = 0, right = 0;
  double sum = 0, net_x = 0, net_y = 0;
  for (int i = 0; i < n; ++i) {
    const auto* p = d->flexvert_xpos + 3*i;
    if (p[0] < d->flexvert_xpos[3*left]) left = i;
    if (p[0] > d->flexvert_xpos[3*right]) right = i;
    const double angle = std::atan2(p[1], std::abs(p[0]));
    if (std::abs(angle) >= pi/6) continue;
    const double scale = -(1 + std::cos(6*angle)) / std::hypot(p[0], p[1]);
    const double x = p[0]*scale, y = p[1]*scale;
    loads.push_back({m->flex_vertbodyid[i], x, y});
    if (x > 0) sum += x;
    net_x += x;
    net_y += y;
  }
  if (!(sum > 0) || std::hypot(net_x, net_y) > 1e-9)
    throw std::runtime_error("Unbalanced squeeze");

  const double dt = m->opt.timestep;
  auto ticks = [dt](double seconds) { return int(std::lround(seconds/dt)); };
  const int settle = ticks(.003), ramp = ticks(.013), hold = ticks(.006);
  const int unload = settle + ramp + hold, steps = unload + ramp + ticks(.010);
  double diameter = 0, peak = 0, total = 0, low = 1, high = -1, residual = 0;
  double strain = 0, bottom = 0, wall = 0;
  int wall_steps = 0;
  for (int k = 0; k <= steps; ++k) {
    if (k < steps) {
      const double t = k + 0.5;
      const double phase = std::clamp(std::min(t - settle, unload + ramp - t) / ramp, 0., 1.);
      const double factor = force * (1 - std::cos(pi*phase)) / (2*sum);
      for (auto [body, x, y] : loads) {
        d->xfrc_applied[6*body] = factor*x;
        d->xfrc_applied[6*body+1] = factor*y;
      }
      mj_step(m, d);
    } else {
      mj_forward(m, d);
    }
    for (const auto& warning : d->warning)
      if (warning.number) throw std::runtime_error("MuJoCo warning");
    if (std::abs(d->time - std::min(k+1, steps)*dt) > 1e-10)
      throw std::runtime_error("Unexpected time reset");

    // mj_step retains geometry at the input time. The last mj_forward
    // samples the released endpoint. Chord length ignores rigid motion.
    const double chord = mju_dist3(d->flexvert_xpos + 3*left, d->flexvert_xpos + 3*right);
    if (!std::isfinite(chord)) throw std::runtime_error("Nonfinite diameter");
    if (k == settle) diameter = chord;
    const double reduction = diameter - chord;
    if (k >= settle) peak = std::max(peak, reduction);
    if (k >= unload - hold/2 && k < unload) {
      total += reduction;
      low = std::min(low, reduction);
      high = std::max(high, reduction);
    }
    if (k == steps) residual = reduction;
    for (int i = 0; i < n; ++i) {
      const double e = d->flexedge_length[i] / m->flexedge_length0[i] - 1;
      if (!std::isfinite(e)) throw std::runtime_error("Nonfinite strain");
      strain = std::max(strain, std::abs(e));
    }
    bool touches_wall = false;
    for (int j = 0; j < d->ncon; ++j) {
      const auto& c = d->contact[j];
      if (!std::isfinite(c.dist)) throw std::runtime_error("Nonfinite contact");
      if (c.geom[0] == floor || c.geom[1] == floor) {
        bottom = std::max(bottom, -c.dist);
      } else {
        wall = std::max(wall, -c.dist);
        touches_wall |= c.efc_address >= 0;
      }
    }
    if (k < steps && touches_wall) ++wall_steps;
  }
  const double mean = total / (hold/2);
  // Floor friction can retain deformation after unloading. Report the
  // residual independently of whether the load plateau was steady.
  const bool valid = mean > 1e-6 && peak < .0005 && high - low < std::max(1e-6, .10*mean)
                     && strain < .05 && bottom < 5e-6 && wall < 5e-6 && d->ncon > 0;
  out << plate << ',' << n << ',' << dt << ',' << force << ',' << peak << ',' << mean
      << ',' << high - low << ',' << residual << ',' << strain << ',' << wall_steps
      << ',' << bottom << ',' << wall << ',' << valid << '\n';
}
}  // namespace

int main(int argc, char** argv) try {
  if (argc != 3) throw std::runtime_error("Usage: oring_squeeze scene.xml squeeze.csv");
  char error[1024]{};
  std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model(
      mj_loadXML(argv[1], nullptr, error, sizeof(error)), mj_deleteModel);
  if (!model || *error) throw std::runtime_error(*error ? error : "Model load failed");
  const auto* m = model.get();
  const int floor = mj_name2id(m, mjOBJ_GEOM, "groove_floor");
  if (floor < 0 || m->nflex != 1 || mj_name2id(m, mjOBJ_FLEX, "ring") != 0 ||
      m->flex_dim[0] != 1 || m->flex_vertnum[0] != m->flex_edgenum[0] ||
      m->nv != 3*m->flex_vertnum[0] || m->opt.timestep < .000025 || m->opt.timestep > .0001)
    throw std::runtime_error("Unexpected fixture");
  const double seat = m->geom_pos[3*floor+2] + m->geom_size[3*floor+2];
  const char plate = std::abs(seat - .00530) < 1e-10 ? 'A' : 'B';
  if (plate == 'B' && std::abs(seat - .00480) > 1e-10)
    throw std::runtime_error("Unknown plate");
  std::ofstream out;
  out.exceptions(std::ios::failbit | std::ios::badbit);
  out.open(argv[2], std::ios::app);
  if (std::filesystem::file_size(argv[2]) == 0)
    out << "plate,nodes,dt_s,force_n,peak_reduction_m,hold_reduction_m,hold_span_m,"
           "residual_reduction_m,peak_strain,wall_steps,floor_penetration_m,wall_penetration_m,valid\n";
  out << std::setprecision(15);
  // Free thin ring under diametric point loads: (pi/4 - 2/pi) F R^3 / EI
  // gives about 75 and 226 µm. These guide load selection only.
  for (double force : {0.004, 0.012}) measure(m, floor, plate, force, out);
  out.close();
  return 0;
} catch (const std::exception& e) {
  std::cerr << "Squeeze test failed: " << e.what() << '\n';
  return 2;
}
