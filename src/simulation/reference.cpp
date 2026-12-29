#include <mujoco/mujoco.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string_view>
#include <vector>

namespace fs = std::filesystem;

namespace {
constexpr int steps = 5000;

struct Sample {
  double time;
  double height;
  double velocity;
  int contacts;
};

struct Drop {
  double dt;
  double radius;
  double gravity;
  std::vector<Sample> samples;
};

Drop simulate() {
  if (mj_version() != mjVERSION_HEADER) {
    throw std::runtime_error("MuJoCo header and runtime versions differ");
  }
  char error[1024]{};
  std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model(
      mj_loadXML("models/fixtures/reference.xml", nullptr, error, sizeof(error)), mj_deleteModel);
  if (!model || error[0] != '\0') {
    throw std::runtime_error(error[0] ? error : "Failed to load reference model");
  }
  const int sphere = mj_name2id(model.get(), mjOBJ_GEOM, "sphere");
  if (model->nq != 7 || model->nv != 6 || model->njnt != 1 ||
      model->jnt_type[0] != mjJNT_FREE || model->ngeom != 2 || sphere < 0 ||
      model->geom_type[sphere] != mjGEOM_SPHERE || model->opt.integrator != mjINT_EULER) {
    throw std::runtime_error("Expected one free sphere above a plane with Euler integration");
  }
  std::unique_ptr<mjData, decltype(&mj_deleteData)> data(mj_makeData(model.get()), mj_deleteData);
  if (!data) {
    throw std::runtime_error("Failed to allocate MuJoCo data");
  }

  Drop drop{model->opt.timestep, model->geom_size[3 * sphere], -model->opt.gravity[2], {}};
  if (!(drop.gravity > 0 && drop.radius > 0 && drop.dt > 0 && data->qpos[2] > drop.radius)) {
    throw std::runtime_error("Invalid sphere drop parameters");
  }
  drop.samples.reserve(steps + 1);
  for (int i = 0; i <= steps; ++i) {
    // Sample after collision detection and before integration. Reading ncon after
    // a full mj_step would pair the old contact count with the new position.
    mj_step1(model.get(), data.get());
    for (const auto& warning : data->warning) {
      if (warning.number != 0) {
        throw std::runtime_error("MuJoCo reported a numerical or resource warning");
      }
    }
    const Sample sample{data->time, data->qpos[2], data->qvel[2], data->ncon};
    if (!std::isfinite(sample.time) || !std::isfinite(sample.height) ||
        !std::isfinite(sample.velocity) || std::abs(sample.time - i * drop.dt) > 1e-10) {
      throw std::runtime_error("Invalid state or unexpected simulation reset");
    }
    drop.samples.push_back(sample);
    if (i < steps) {
      mj_step2(model.get(), data.get());
    }
  }
  return drop;
}

std::ofstream output_file(const fs::path& path) {
  std::ofstream out;
  out.exceptions(std::ios::badbit | std::ios::failbit);
  out.open(path);
  out << std::setprecision(std::numeric_limits<double>::max_digits10);
  return out;
}

bool evaluate_and_write(const Drop& drop, const fs::path& directory) {
  const double initial = drop.samples.front().height;
  const double expected = std::sqrt(2 * (initial - drop.radius) / drop.gravity);
  const Sample& last = drop.samples.back();
  double first_contact = -1;
  double freefall_error = 0;
  double penetration = 0;
  auto csv = output_file(directory / "trajectory.csv");
  csv << "time_s,height_m,velocity_m_s,contact_count\n";
  for (const auto& [t, z, vz, contacts] : drop.samples) {
    csv << t << ',' << z << ',' << vz << ',' << contacts << '\n';
    if (first_contact < 0 && contacts > 0) {
      first_contact = t;
    }
    if (first_contact < 0) {
      const double exact_height = initial - 0.5 * drop.gravity * t * t;
      freefall_error = std::max(freefall_error, std::abs(z - exact_height));
    }
    penetration = std::max(penetration, drop.radius - z);
  }
  csv.close();

  // Semi-implicit Euler under constant gravity has a height error of g*t*dt/2,
  // about 49.5 micrometers just before impact. Contact tolerances here apply
  // only to this reference sphere and its configured soft-contact response.
  const bool passed = first_contact >= 0 && std::abs(first_contact - expected) <= drop.dt &&
                      freefall_error <= 5e-5 && penetration <= 5e-4 && last.contacts == 1 &&
                      std::abs(last.height - drop.radius) <= 1e-5 && std::abs(last.velocity) <= 1e-4;

  auto json = output_file(directory / "summary.json");
  json << "{\n"
       << "  \"schema_version\": 1,\n"
       << "  \"experiment\": \"sphere_drop\",\n"
       << "  \"mujoco_version\": \"" << mj_versionString() << "\",\n"
       << "  \"passed\": " << std::boolalpha << passed << ",\n"
       << "  \"timestep_s\": " << drop.dt << ",\n"
       << "  \"steps\": " << steps << ",\n"
       << "  \"initial_height_m\": " << initial << ",\n"
       << "  \"sphere_radius_m\": " << drop.radius << ",\n"
       << "  \"gravity_m_s2\": " << drop.gravity << ",\n"
       << "  \"duration_s\": " << last.time << ",\n"
       << "  \"first_contact_s\": " << first_contact << ",\n"
       << "  \"expected_contact_s\": " << expected << ",\n"
       << "  \"max_freefall_error_m\": " << freefall_error << ",\n"
       << "  \"final_height_m\": " << last.height << ",\n"
       << "  \"final_speed_m_s\": " << std::abs(last.velocity) << ",\n"
       << "  \"max_penetration_m\": " << penetration << "\n}\n";
  json.close();
  return passed;
}
}  // namespace

int main(int argc, char** argv) {
  if (argc != 3 || std::string_view(argv[1]) != "--output-dir" || !argv[2][0]) {
    std::cerr << "Usage: oring_reference --output-dir <directory>\n";
    return 2;
  }
  try {
    const fs::path directory(argv[2]);
    if (fs::exists(directory / "trajectory.csv") || fs::exists(directory / "summary.json")) {
      throw std::runtime_error("Use a new output directory to preserve the previous run");
    }
    const Drop drop = simulate();
    fs::create_directories(directory);
    if (!evaluate_and_write(drop, directory)) {
      std::cerr << "Sphere drop failed the physics checks. Inspect summary.json.\n";
      return 1;
    }
    return 0;
  } catch (const std::exception& error) {
    std::cerr << "Reference run failed: " << error.what() << '\n';
    return 2;
  }
}
