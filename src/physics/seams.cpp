// Scan the compiled collision meshes at a fixed radius outside the groove.
#include <mujoco/mujoco.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <memory>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <string>

namespace {
constexpr int count = 128;
constexpr double radius = .017, top = .008, tolerance = 5e-6;

struct Sample {
  double angle, height;
};

std::optional<double> height(const mjModel* m, const mjData* d, int id, double angle) {
  const mjtNum origin[] = {radius * std::cos(angle), radius * std::sin(angle), .012};
  const mjtNum down[] = {0, 0, -1};
  mjtNum normal[3]{};
  const double distance = mj_rayMesh(m, d, id, origin, down, normal);
  if (!std::isfinite(distance)) throw std::runtime_error("Nonfinite rim distance");
  if (distance < 0 || std::abs(normal[2]) < .9) return std::nullopt;
  return origin[2] - distance;
}

// Approach the edge from inside each face. A ray exactly on a shared triangle
// edge can miss both meshes after the compiler rounds their local vertices.
Sample edge(const mjModel* m, const mjData* d, int id, Sample inside, double outside) {
  if (height(m, d, id, outside)) throw std::runtime_error("Rim covers neighboring interior");
  for (int k = 0; k < 24; ++k) {
    const double angle = (inside.angle + outside) / 2;
    if (auto z = height(m, d, id, angle)) inside = {angle, *z};
    else outside = angle;
  }
  return inside;
}
}  // namespace

int main(int argc, char** argv) try {
  if (argc != 2) throw std::invalid_argument("Usage: oring_seams scene.xml");
  char error[1024]{};
  std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model(
      mj_loadXML(argv[1], nullptr, error, sizeof(error)), mj_deleteModel);
  if (!model || *error) throw std::runtime_error(*error ? error : "Model load failed");
  auto* m = model.get();
  std::unique_ptr<mjData, decltype(&mj_deleteData)> data(mj_makeData(m), mj_deleteData);
  if (!data) throw std::runtime_error("Allocation failed");
  auto* d = data.get();
  mj_forward(m, d);

  std::array<int, count> ids;
  std::array<Sample, count> interior;
  for (int i = 0; i < count; ++i) {
    const auto name = "rim_" + std::to_string(i);
    const int id = mj_name2id(m, mjOBJ_GEOM, name.c_str());
    if (id < 0 || m->geom_type[id] != mjGEOM_MESH ||
        !(m->geom_contype[id] || m->geom_conaffinity[id]))
      throw std::runtime_error("Missing collision mesh " + name);
    const auto* center = d->geom_xpos + 3 * id;
    const double angle = std::atan2(center[1], center[0]);
    auto z = height(m, d, id, angle);
    if (!z) throw std::runtime_error("No top face at " + name);
    ids[i] = id;
    interior[i] = {angle, *z};
  }

  double gap = 0, overlap = 0, error_z = 0, step = 0;
  for (int i = 0; i < count; ++i) {
    const int j = (i + 1) % count;
    auto a = interior[i], b = interior[j];
    if (b.angle < a.angle) b.angle += 2 * std::numbers::pi;
    const auto left = edge(m, d, ids[i], a, b.angle);
    const auto right = edge(m, d, ids[j], b, a.angle);
    const double separation = radius * (right.angle - left.angle);
    gap = std::max(gap, separation);
    overlap = std::max(overlap, -separation);
    for (double z : {a.height, left.height, right.height})
      error_z = std::max(error_z, std::abs(z - top));
    step = std::max({step, std::abs(a.height - left.height), std::abs(left.height - right.height),
                     std::abs(right.height - b.height)});
  }
  std::cout << "seams=" << count << " gap_um=" << gap * 1e6 << " overlap_um=" << overlap * 1e6
            << " top_error_um=" << error_z * 1e6 << " step_um=" << step * 1e6 << '\n';
  if (std::max({gap, overlap, error_z, step}) > tolerance)
    throw std::runtime_error("Rim exceeds 5 um tolerance");
  return 0;
} catch (const std::exception& e) {
  std::cerr << "Seam test failed: " << e.what() << '\n';
  return 1;
}
