// Ring-only calibration. A prescribed load tests recovery independently of the robot.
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
#include <string_view>
#include <vector>

int main(int argc, char** argv) try {
  using std::numbers::pi;
  if (argc != 4 || (std::string_view(argv[1]) != "A" && std::string_view(argv[1]) != "B")) {
    throw std::runtime_error("Usage: oring_validation A|B scene.xml validation.csv");
  }
  char error[1024]{};
  std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model(
      mj_loadXML(argv[2], nullptr, error, sizeof(error)), mj_deleteModel);
  if (!model || *error) throw std::runtime_error(*error ? error : "Model load failed");
  const auto* m = model.get();
  const int floor = mj_name2id(m, mjOBJ_GEOM, "groove_floor");
  if (floor < 0 || m->nflex != 1 || mj_name2id(m, mjOBJ_FLEX, "ring") != 0 ||
      m->flex_dim[0] != 1 || m->flex_vertnum[0] != m->flex_edgenum[0]) {
    throw std::runtime_error("Expected one closed ring and a groove");
  }
  const int n = m->flex_vertnum[0];
  const double dt = m->opt.timestep;
  const double seat = m->geom_pos[3 * floor + 2] + m->geom_size[3 * floor + 2];
  const double expected = argv[1][0] == 'A' ? 0.00530 : 0.00480;
  if (std::abs(seat - expected) > 1e-10 || dt < 0.000025 || dt > 0.0001 ||
      n < 3 || m->nv != 3 * n) {
    throw std::runtime_error("Fixture or timestep mismatch");
  }
  std::unique_ptr<mjData, decltype(&mj_deleteData)> data(mj_makeData(m), mj_deleteData);
  auto* d = data.get();
  if (!d) throw std::runtime_error("Data allocation failed");
  mj_forward(m, d);

  // Integrate the same total force on every mesh. The contact load follows
  // the material points that started within 30 degrees of the +X direction.
  std::vector<double> weights(n);
  double sum = 0;
  for (int i = 0; i < n; ++i) {
    const auto* x = d->flexvert_xpos + 3 * i;
    const double a = std::atan2(x[1], x[0]);
    if (std::abs(a) <= pi / 6) weights[i] = 1 + std::cos(6 * a);
    sum += weights[i];
    int body = m->flex_vertbodyid[i];
    if (body <= 0 || m->body_dofnum[body] != 3) throw std::runtime_error("Expected free nodes");
  }
  if (!(sum > 0)) throw std::runtime_error("Empty loaded arc");

  const int settle = std::lround(0.020 / dt), pulse = std::lround(0.010 / dt);
  const int steps = settle + pulse + std::lround(0.050 / dt);
  std::vector<double> baseline(n);
  double settled = 0, peak = 0, residual = 0, strain = 0, penetration = 0, speed = 0;
  for (int step = 0; step <= steps; ++step) {
    if (step == steps) {
      mj_forward(m, d);
    } else {
      const double u = (step - settle + 0.5) / pulse;
      const double force = u > 0 && u < 1 ? 0.003 * std::pow(std::sin(pi * u), 2) : 0;
      for (int i = 0; i < n; ++i) {
        d->xfrc_applied[6 * m->flex_vertbodyid[i] + 2] = force * weights[i] / sum;
      }
      mj_step(m, d);
    }
    for (const auto& warning : d->warning) {
      if (warning.number) throw std::runtime_error("MuJoCo warning");
    }
    if (std::abs(d->time - std::min(step + 1, steps) * dt) > 1e-10) {
      throw std::runtime_error("Unexpected time reset");
    }
    for (int j = 0; j < d->ncon; ++j) {
      penetration = std::max(penetration, -d->contact[j].dist);
    }
    // mj_step leaves position-dependent quantities at the input state.
    for (int i = 0; i < n; ++i) {
      const double z = d->flexvert_xpos[3 * i + 2];
      const double ratio = d->flexedge_length[i] / m->flexedge_length0[i];
      const auto* v = d->qvel + m->body_dofadr[m->flex_vertbodyid[i]];
      const double vnorm = mju_norm3(v);
      if (!std::isfinite(z) || !std::isfinite(ratio) || !std::isfinite(vnorm)) {
        throw std::runtime_error("Nonfinite ring state");
      }
      if (step == settle) {
        if (std::abs(z - seat - m->flex_radius[0]) > 1e-6)
          throw std::runtime_error("Uneven seating before pulse");
        baseline[i] = z;
        settled += z / n;
      }
      if (step > settle) peak = std::max(peak, z - baseline[i]);
      strain = std::max(strain, std::abs(ratio - 1));
      if (step == steps) {
        residual = std::max(residual, std::abs(z - baseline[i]));
        speed = std::max(speed, vnorm);
      }
    }
  }

  // Smoke limits only. Check convergence across rows before interpreting a measurement.
  const bool valid = peak > 1e-6 && peak < 0.002 && residual < peak * 0.10 &&
                     strain < 0.05 && penetration < 5e-6 && speed < 0.01 && d->ncon > 0;
  std::ofstream out;
  out.exceptions(std::ios::failbit | std::ios::badbit);
  out.open(argv[3], std::ios::app);
  if (std::filesystem::file_size(argv[3]) == 0) {
    out << "plate,nodes,timestep_s,settled_height_m,peak_lift_m,residual_lift_m,peak_strain,"
           "peak_penetration_m,final_speed_m_s,contacts,valid\n";
  }
  out << std::setprecision(15) << argv[1] << ',' << n << ',' << dt << ',' << settled << ','
      << peak << ',' << residual << ',' << strain << ',' << penetration << ',' << speed << ','
      << d->ncon << ',' << valid << '\n';
  out.close();
  if (!valid) {
    std::cerr << "Ring check failed on " << argv[1] << " nodes=" << n << " dt=" << dt
              << " seat=" << settled << " lift=" << peak << " residual=" << residual
              << " strain=" << strain << " penetration=" << penetration << " speed=" << speed
              << " contacts=" << d->ncon << '\n';
  }
  return valid ? 0 : 1;
} catch (const std::exception& e) {
  std::cerr << "Validation failed: " << e.what() << '\n';
  return 2;
}
