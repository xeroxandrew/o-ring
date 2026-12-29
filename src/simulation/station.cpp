// Drive both arms to the inspection pose twice. Only the first pass renders.
#include "../robotics/arms.h"

#include <GL/osmesa.h>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <vector>

namespace fs = std::filesystem;

namespace {
class Views {
  OSMesaContext gl;
  std::array<unsigned char, 4> pixel{};
  mjvScene scene{};
  mjrContext context{};
  mjvOption option{};
  mjvCamera camera{};
  static constexpr int width = 1280, height = 900;
  std::vector<unsigned char> rgb;

 public:
  explicit Views(const mjModel* m) : rgb(width * height * 3) {
    gl = OSMesaCreateContextExt(OSMESA_RGBA, 24, 8, 0, nullptr);
    if (!gl || !OSMesaMakeCurrent(gl, pixel.data(), GL_UNSIGNED_BYTE, 1, 1))
      throw std::runtime_error("OSMesa setup failed");
    mjv_defaultCamera(&camera);
    camera.type = mjCAMERA_FIXED;
    mjv_defaultOption(&option);
    option.geomgroup[3] = 0;  // collision proxies
    option.sitegroup[4] = 0;
    option.flags[mjVIS_FLEXEDGE] = 1;
    option.flags[mjVIS_FLEXVERT] = option.flags[mjVIS_FLEXSKIN] = 0;
    mjv_defaultScene(&scene);
    mjv_makeScene(m, &scene, 4096);
    mjr_defaultContext(&context);
    mjr_makeContext(m, &context, mjFONTSCALE_100);
    mjr_resizeOffscreen(width, height, &context);
    mjr_setBuffer(mjFB_OFFSCREEN, &context);
    if (context.currentBuffer != mjFB_OFFSCREEN)
      throw std::runtime_error("No offscreen framebuffer");
  }

  ~Views() {
    mjr_freeContext(&context);
    mjv_freeScene(&scene);
    OSMesaDestroyContext(gl);
  }

  void save(const mjModel* m, mjData* d, const fs::path& path) {
    const char* names[] = {"overview", "overhead", "left_wrist_cam", "right_wrist_cam", "closeup"};
    for (int i = 0; i < 5; ++i) {
      camera.fixedcamid = mj_name2id(m, mjOBJ_CAMERA, names[i]);
      if (camera.fixedcamid < 0) throw std::runtime_error("Missing camera");
      mjv_updateScene(m, d, &option, nullptr, &camera, mjCAT_ALL, &scene);
      const mjrRect view = i ? mjrRect{320*(i-1), 0, 320, 180} : mjrRect{0, 180, width, 720};
      mjr_render(view, &scene, &context);
    }
    mjr_readPixels(rgb.data(), nullptr, {0, 0, width, height}, &context);
    if (mjr_getError()) throw std::runtime_error("OpenGL error");
    std::ofstream file(path, std::ios::binary);
    file.exceptions(std::ios::failbit | std::ios::badbit);
    file << "P6\n" << width << ' ' << height << "\n255\n";
    for (int row = height-1; row >= 0; --row)
      file.write(reinterpret_cast<char*>(rgb.data() + row * width * 3), width * 3);
    file.close();
  }
};

std::string approach(const mjModel* m, mjData* d, const fs::path& frames, Views* views, std::ostream& metrics) {
  mj_resetData(m, d);
  oring::Arms arms(m, d);
  std::ostringstream log;
  log << std::setprecision(17) << "time_s";
  for (const char prefix : {'q', 'u'})
    for (int i = 0; i < 14; ++i) log << ',' << prefix << i;
  log << ",ring_height_m\n";
  const double dt = m->opt.timestep;
  const int floor = mj_name2id(m, mjOBJ_GEOM, "groove_floor");
  if (floor < 0) throw std::runtime_error("Missing groove floor");
  const double seat = m->geom_pos[3*floor+2] + m->geom_size[3*floor+2] + m->flex_radius[0];
  const int steps = std::lround(1.5 / dt);
  if (steps < 15000 || steps > 60000 || steps % 150 || std::abs(steps*dt-1.5) > 1e-12)
    throw std::runtime_error("Unsupported timestep");
  for (int tick = 0; tick <= steps; ++tick) {
    if (std::abs(d->time - tick * dt) > 1e-9) throw std::runtime_error("Unexpected time reset");
    for (const auto& w : d->warning)
      if (w.number) throw std::runtime_error("MuJoCo warning");
    if (tick % (steps / 150) == 0) {
      mj_forward(m, d);
      double height = 0;
      for (int i = 0; i < m->flex_vertnum[0]; ++i) {
        const double z = d->flexvert_xpos[3*i+2];
        if (!std::isfinite(z) || std::abs(z - seat) > 5e-6)
          throw std::runtime_error("Ring left the seated height range");
        height += z / m->flex_vertnum[0];
      }
      log << d->time;
      for (double value : arms.state(d)) log << ',' << value;
      for (double value : arms.targets(d)) log << ',' << value;
      log << ',' << height << '\n';
      if (views && tick < steps && tick % (steps / 30) == 0)
        views->save(m, d, frames / (std::to_string(tick / (steps / 30)) + ".ppm"));
    }
    if (tick < steps) {
      arms.command(d);
      mj_step(m, d);
      arms.observe(d);
    }
    // mj_step leaves site positions at the input time. For the last sample
    // the mj_forward above has already computed the final positions.
    arms.check_hold(d, tick * dt);
  }
  if (!arms.passed(d)) {
    arms.write_json(d, std::cerr);
    throw std::runtime_error("Inspection motion failed");
  }
  arms.write_json(d, metrics);
  return log.str();
}
}  // namespace

int main(int argc, char** argv) try {
  if (argc != 6) throw std::runtime_error("Usage: oring_station scene.xml output frames A|B hook|probe");
  const fs::path out(argv[2]), frames(argv[3]);
  const std::string plate(argv[4]), tool(argv[5]);
  if ((plate != "A" && plate != "B") || (tool != "hook" && tool != "probe"))
    throw std::runtime_error("Unknown trial");
  char error[2048]{};
  std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model(
      mj_loadXML(argv[1], nullptr, error, sizeof(error)), mj_deleteModel);
  const auto* m = model.get();
  if (!m || *error) throw std::runtime_error(*error ? error : "Load failed");
  if (m->nflex != 1 || m->nu != 14 || m->ncam < 5 || !m->flex_vertnum[0])
    throw std::runtime_error("Unexpected station layout");
  std::unique_ptr<mjData, decltype(&mj_deleteData)> data(mj_makeData(m), mj_deleteData);
  auto* d = data.get();
  if (!d) throw std::runtime_error("Data allocation failed");
  fs::create_directory(frames);
  Views views(m);
  std::ostringstream first, replay;
  first << std::setprecision(15);
  replay << std::setprecision(15);
  const auto trace = approach(m, d, frames, &views, first);
  if (approach(m, d, frames, nullptr, replay) != trace || first.str() != replay.str())
    throw std::runtime_error("Trajectory changed after reset");
  std::ofstream(out / "trajectory.csv") << trace;
  std::ofstream summary(out / "summary.json");
  summary << std::setprecision(12) << "{\"plate\":\"" << plate << "\",\"tool\":\"" << tool
          << "\",\"mujoco_version\":\"" << mj_versionString() << "\",\"duration_s\":" << d->time
          << ",\"timestep_s\":" << m->opt.timestep << ",\"replay_identical\":true,\"arms\":"
          << first.str() << "}\n";
  return 0;
} catch (const std::exception& e) {
  std::cerr << "Station failed: " << e.what() << '\n';
  return 1;
}
