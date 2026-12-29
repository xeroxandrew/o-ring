#pragma once

#include <mujoco/mujoco.h>
#include <GL/osmesa.h>
#include <array>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <numbers>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace oring {
class ContactViews {
  static constexpr int width = 1280, height = 900;
  static constexpr mjrRect macro{16, 108, 836, 695};
  OSMesaContext gl{};
  std::array<unsigned char, 4> pixel{};
  std::vector<unsigned char> rgb;
  mjvScene scene{};
  mjrContext context{};
  mjvOption option{};
  mjvCamera camera{};

  void release() {
    mjr_freeContext(&context);
    mjv_freeScene(&scene);
    OSMesaDestroyContext(gl);
  }

  void view(const mjModel* m, mjData* d, mjrRect rect, const char* name, const char* title) {
    camera.fixedcamid = mj_name2id(m, mjOBJ_CAMERA, name);
    if (camera.fixedcamid < 0) throw std::runtime_error(std::string("Missing camera ") + name);
    mjv_updateScene(m, d, &option, nullptr, &camera, mjCAT_ALL, &scene);
    mjr_render(rect, &scene, &context);
    mjr_overlay(mjFONT_NORMAL, mjGRID_TOPLEFT, rect, title, nullptr, &context);
  }

  // Project a millimetre parallel to the image plane at the unloaded seal crown.
  void scale(const mjModel* m, const mjData* d, double crown) {
    const int id = camera.fixedcamid;
    const auto* eye = d->cam_xpos + 3 * id;
    const auto* r = d->cam_xmat + 9 * id;
    const double depth = (eye[0] + .01426) * r[2] + eye[1] * r[5] + (eye[2] - crown) * r[8];
    const double span = 2 * depth * std::tan(m->cam_fovy[id] * std::numbers::pi / 360);
    if (!(span > .003 && span < .1)) throw std::runtime_error("Unexpected contact camera scale");
    const int length = static_cast<int>(std::lround(.001 * macro.height / span));
    const int x = macro.left + 26, y = macro.bottom + 30;
    mjr_rectangle({x-12, y-17, length+180, 36}, .04f, .09f, .12f, 1);
    mjr_rectangle({x, y, length, 3}, 1, 1, 1, 1);
    mjr_label({x+length, y-17, 168, 36}, mjFONT_NORMAL, "1 mm at seal",
              .04f, .09f, .12f, 1, 1, 1, 1, &context);
  }

  void metric(int column, const char* title, const char* text) {
    const int x = 16 + 314 * column;
    mjr_label({x, 62, 306, 32}, mjFONT_NORMAL, title, .08f, .14f, .18f, 1,
              .65f, .8f, .85f, &context);
    mjr_label({x, 14, 306, 48}, mjFONT_NORMAL, text, .08f, .14f, .18f, 1,
              1, 1, 1, &context);
  }

  void metric(int column, const char* title, double value, const char* units) {
    std::ostringstream number;
    number << std::setprecision(4) << value << ' ' << units;
    metric(column, title, number.str().c_str());
  }

 public:
  explicit ContactViews(const mjModel* m) : rgb(width * height * 3) {
    gl = OSMesaCreateContextExt(OSMESA_RGBA, 24, 8, 0, nullptr);
    if (!gl) throw std::runtime_error("OSMesa setup failed");
    if (!OSMesaMakeCurrent(gl, pixel.data(), GL_UNSIGNED_BYTE, 1, 1)) {
      OSMesaDestroyContext(gl);
      throw std::runtime_error("OSMesa binding failed");
    }
    mjv_defaultCamera(&camera);
    camera.type = mjCAMERA_FIXED;
    mjv_defaultOption(&option);
    option.geomgroup[3] = 0;  // collision proxies
    option.sitegroup[4] = 0;
    option.flags[mjVIS_FLEXEDGE] = 1;
    option.flags[mjVIS_FLEXVERT] = option.flags[mjVIS_FLEXSKIN] = 0;
    mjv_defaultScene(&scene);
    mjv_makeScene(m, &scene, 4096);
    scene.flags[mjRND_SHADOW] = 0;  // Avoid a bench-scale shadow map in the macro view.
    mjr_defaultContext(&context);
    mjr_makeContext(m, &context, mjFONTSCALE_150);
    mjr_resizeOffscreen(width, height, &context);
    mjr_setBuffer(mjFB_OFFSCREEN, &context);
    if (context.currentBuffer != mjFB_OFFSCREEN) {
      release();
      throw std::runtime_error("No offscreen framebuffer");
    }
  }

  ContactViews(const ContactViews&) = delete;
  ContactViews& operator=(const ContactViews&) = delete;
  ~ContactViews() { release(); }

  void save(const mjModel* m, mjData* d, const std::filesystem::path& outputPPM,
            const std::string& plate, const std::string& tool, double time_s,
            double normal_N, double tangential_N, double deflection_m, double penetration_m) {
    const bool loaded = normal_N > 1e-7;
    frame(m, d, plate, "Seal contact  /  Plate " + plate + "  /  " + tool, time_s,
          loaded ? "LOADED" : "UNLOADED", loaded);
    metric(0, "Normal force", normal_N * 1000, "mN");
    metric(1, "Tangential force", tangential_N * 1000, "mN");
    metric(2, "Diameter change", deflection_m * 1e6, "um");
    metric(3, "Max overlap (all)", penetration_m * 1e6, "um");
    write(outputPPM);
  }

  void save_extraction(const mjModel* m, mjData* d, const std::filesystem::path& outputPPM,
                       const std::string& plate, const std::string& tool,
                       const std::string& experiment, const char* phase, double time_s,
                       double tip_N, double heel_N, double lift_m, double overlap_m,double bend_m,
                       double slip_m) {
    const auto title = (experiment == "flank" ? "Side load" : experiment == "seat" ? "Seating" :
                        experiment=="bend" ? "Blade seating" : experiment=="tolerance" ? "Placement" :
                        experiment=="margin" ? "Margin" :
                        experiment=="depth" ? "Out 50 um / Up 50 um" :
                        experiment=="refine" ? "Center / Up 50 um" :
                        experiment=="threshold" ? "In 50 um / Up 50 um" :
                        experiment=="damping" ? "Damping 0.5 / Up 40 um" : "Lift test") +
                       std::string("  /  Plate ") + plate + "  /  " + tool;
    const bool loaded = (tool=="clip"?std::min(tip_N,heel_N):tip_N+heel_N)>1e-7;
    frame(m, d, plate, title, time_s, std::string(phase) + (loaded ? " / LOADED" : " / FREE"), loaded);
    metric(0, tool == "clip" ? "Outer normal" : "Tip normal", tip_N * 1000, "mN");
    if (tool == "clip") metric(1, "Inner normal", heel_N * 1000, "mN");
    else if (tool == "hook") metric(1, "Heel normal", heel_N * 1000, "mN");
    else metric(1, "Heel normal", "No heel");
    metric(2, "Ring lift", lift_m * 1e6, "um");
    if (slip_m>=0) metric(3, slip_m>.0001?"Slip above 100 um":"Hold slip / 100 um limit",slip_m*1e6,"um");
    else if (bend_m>=0) metric(3, "Blade bend",bend_m*1e6,"um");
    else metric(3, "Max overlap (all)", overlap_m * 1e6, "um");
    write(outputPPM);
  }

  void save_capture(const mjModel* m, mjData* d, const std::filesystem::path& output,
                    const std::string& plate, double t, double left, double right,
                    double height, double slip) {
    const char* phase=t<.45?"INSERT":t<.48?"SEAT":t<.60?"LIFT":t<.70?"PICKER HOLD":
                      t<.80?"APPROACH":t<.85?"CLOSE":t<1?"RELEASE":"RECEIVER HOLD";
    frame(m, d, plate, "Second arm  /  Plate "+plate, t, phase, right>1e-7);
    metric(0, "Picker normal", left*1000, "mN");
    metric(1, "Receiver normal", right*1000, "mN");
    metric(2, "Lift at receiver", height*1e6, "um");
    if (t<1) metric(3, "Receiver slip", "Awaiting hold");
    else metric(3, "Receiver slip", slip*1e6, "um");
    write(output);
  }

  void save_release(const mjModel* m, mjData* d, const std::filesystem::path& output,
                    const std::string& plate, double t, double outer, double inner,
                    double depth, double height) {
    frame(m, d, plate, "Slip-out  /  Plate "+plate, t,
          outer+inner>1e-7?"PAD CONTACT":"UNLOADED", outer+inner>1e-7);
    metric(0, "Outer normal", outer*1000, "mN");
    metric(1, "Inner normal", inner*1000, "mN");
    metric(2, "Receiver overlap", depth*1e6, "um");
    metric(3, "Lift at receiver", height*1e6, "um");
    write(output);
  }

 private:
  void frame(const mjModel* m, mjData* d, const std::string& plate, const std::string& title,
             double time_s, const std::string& status, bool loaded) {
    mjr_rectangle({0, 0, width, height}, .04f, .09f, .12f, 1);
    view(m, d, macro, "contact", "Tool tip");
    scale(m, d, plate == "A" ? .00883 : .00833);
    view(m, d, {864, 578, 400, 225}, "closeup", "Fixture");
    view(m, d, {864, 343, 400, 225}, "left_wrist_cam", "Left wrist");
    view(m, d, {864, 108, 400, 225}, "overview", "Station");

    mjr_label({16, 820, 650, 60}, mjFONT_BIG, title.c_str(), .04f, .09f, .12f, 1,
              1, 1, 1, &context);
    std::ostringstream time;
    time << std::fixed << std::setprecision(1) << time_s * 1000 << " ms";
    mjr_label({666, 820, 302, 60}, mjFONT_BIG, time.str().c_str(), .04f, .09f, .12f, 1,
              .65f, .8f, .85f, &context);
    mjr_label({988, 826, 276, 48}, mjFONT_NORMAL, status.c_str(),
              loaded ? .99f : .60f, .76f, loaded ? .33f : .82f, 1, .04f, .09f, .12f, &context);
  }

  void write(const std::filesystem::path& outputPPM) {
    mjr_readPixels(rgb.data(), nullptr, {0, 0, width, height}, &context);
    if (mjr_getError()) throw std::runtime_error("OpenGL error");
    std::ofstream file(outputPPM, std::ios::binary);
    file.exceptions(std::ios::failbit | std::ios::badbit);
    file << "P6\n" << width << ' ' << height << "\n255\n";
    for (int row = height - 1; row >= 0; --row)
      file.write(reinterpret_cast<const char*>(rgb.data() + row * width * 3), width * 3);
    file.close();
  }
};
}  // namespace oring
