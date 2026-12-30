#pragma once

#include <mujoco/mujoco.h>
#include <GL/osmesa.h>
#include <algorithm>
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

  void view(const mjModel* m, mjData* d, mjrRect rect, const char* name, const char* title,
            double lift=0) {
    camera.fixedcamid = mj_name2id(m, mjOBJ_CAMERA, name);
    if (camera.fixedcamid < 0) throw std::runtime_error(std::string("Missing camera ") + name);
    mjv_updateScene(m, d, &option, nullptr, &camera, mjCAT_ALL, &scene);
    // Translate only the rendered view. The model camera stays fixed.
    if (lift>0) for (auto& eye : scene.camera) eye.pos[2] += static_cast<float>(lift);
    mjr_render(rect, &scene, &context);
    mjr_overlay(mjFONT_NORMAL, mjGRID_TOPLEFT, rect, title, nullptr, &context);
  }

  void fixture(const mjModel* m, mjData* d, mjrRect rect, const char* title,
               double z, double span, double azimuth, double elevation,
               double x=0, double y=0) {
    mjvCamera lens{};
    mjv_defaultCamera(&lens);
    lens.type = mjCAMERA_FREE;
    lens.lookat[0] = x;
    lens.lookat[1] = y;
    lens.lookat[2] = z;
    lens.azimuth = azimuth;
    lens.elevation = elevation;
    lens.distance = span / (2 * std::tan(m->vis.global.fovy * std::numbers::pi / 360));
    mjv_updateScene(m, d, &option, nullptr, &lens, mjCAT_ALL, &scene);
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

  void save_peel(const mjModel* m, mjData* d, const std::filesystem::path& output,
                 const std::string& plate, double t, double left, double right,
                 double clear_fraction, double minimum_gap, bool valid) {
    const char* phase=t<.45?"INSERT":t<.48?"SEAT":t<.60?"FIRST LIFT":
                      t<.85?"PICKER HOLD":t<1.25?"PEEL":"HOLD";
    // Widen the view as the tools rise so the groove stays in frame.
    auto tip=[&](const char* name) {
      const int site=mj_name2id(m,mjOBJ_SITE,name);
      if (site<0) throw std::runtime_error("Missing peel tool");
      return d->site_xpos[3*site+2];
    };
    const double lift=std::max(0., (tip("left_tool_tip")+tip("right_tool_tip"))*.5-.008);
    mjr_rectangle({0, 0, width, height}, .04f, .09f, .12f, 1);
    fixture(m,d,macro,"Ring and groove",.011+.4*lift,.042+.56*lift,125,-20);
    view(m,d,{864,578,400,225},"contact","Clips",lift);
    fixture(m,d,{864,343,400,225},"Overhead",.008+.5*lift,.049+.45*lift,90,-89);
    view(m,d,{864,108,400,225},"overview","Station");
    header("Coordinated peel  /  Plate "+plate,t,valid?phase:"INVALID",!valid);

    if (!(clear_fraction>=-1e-12 && clear_fraction<=1+1e-12))
      throw std::runtime_error("Invalid peel fraction");
    clear_fraction=std::clamp(clear_fraction,0.,1.);
    const int progress=static_cast<int>(clear_fraction*macro.width);
    mjr_rectangle({macro.left,macro.bottom,macro.width,6}, .08f, .14f, .18f, 1);
    if (progress>0) mjr_rectangle({macro.left,macro.bottom,progress,6}, .14f, .78f, .72f, 1);
    metric(0, "Picker normal", left*1000, "mN");
    metric(1, "Receiver normal", right*1000, "mN");
    metric(2, "Ring above plate", std::floor(clear_fraction*1000)/10, "%");
    metric(3, "Lowest point vs plate", minimum_gap*1000, "mm");
    write(output);
  }

 private:
  void tray_views(const mjModel* m, mjData* d, double t, bool deposit) {
    // Follow the actual ring even if a clip loses its grip. Keep a fixed
    // overhead view of the whole route so translation remains visible.
    if (m->nflex!=1 || m->flex_vertnum[0]<3) throw std::runtime_error("Missing tray ring");
    const int n=m->flex_vertnum[0];
    std::array<double,3> center{};
    for (int i=0;i<n;++i)
      for (int j=0;j<3;++j) center[j]+=d->flexvert_xpos[3*i+j]/n;
    const auto [x,y,z]=center;
    const double lift=std::clamp(z-.008,0.,.024);
    mjr_rectangle({0,0,width,height}, .04f, .09f, .12f, 1);
    // Tilt over the near wall on approach, then hold the camera height
    // fixed so the ring visibly descends to the tray floor.
    const double u=deposit?std::clamp((t-3.5)/.5,0.,1.):0.;
    const double f=u*u*(3-2*u);
    fixture(m,d,macro,"Ring and clips",std::lerp(z+.003-.4*lift,.014,f),
            std::lerp(.046+1.5*lift,.061,f),120,-30-32*f,x,y);
    if (deposit)
      fixture(m,d,{864,578,400,225},"Groove",.008,.056,90,-89);
    else
      fixture(m,d,{864,578,400,225},"Side profile",z+.002-.3*lift,.038,90,-12,x,y);
    // Look from inside the far wall to see the seal touch down.
    if (deposit && t>=3.9)
      fixture(m,d,{864,343,400,225},"Tray profile",.014,.048,270,-10,x,y);
    else
      fixture(m,d,{864,343,400,225},"Plate to tray",.012,.250,147,-89,.065,.110);
    view(m,d,{864,108,400,225},"overview","Station");
  }

  static const char* tray_phase(double t,double left,double right,double above_rim,double inside) {
    return t<.35?"INSERT":t<.48?"SEAT":std::min(left,right)<=1e-7?"GRIP LOST":
           t<.60?"FIRST LIFT":t<.85?"PICKER HOLD":t<1.25?"PEEL":t<1.35?"HOLD":
           above_rim<=0?"BELOW RIM":inside<0?"ABOVE RIM":"OVER TRAY";
  }

 public:
  void save_tray(const mjModel* m, mjData* d, const std::filesystem::path& file,
                 const std::string& plate, double t, double left, double right,
                 double above_rim, double inside, bool valid) {
    tray_views(m,d,t,false);
    const char* phase=tray_phase(t,left,right,above_rim,inside);
    header("Tray transfer  /  Plate "+plate,t,valid?phase:"INVALID",!valid);
    metric(0,"Picker normal",left*1000,"mN");
    metric(1,"Receiver normal",right*1000,"mN");
    metric(2,"Ring bottom vs rim",above_rim*1000,"mm");
    metric(3,"Inside tray (XY)",inside*1000,"mm");
    write(file);
  }

  void save_deposit(const mjModel* m, mjData* d, const std::filesystem::path& file,
                    const std::string& plate, double t, double left, double right,
                    double above_rim, double inside, bool valid, bool empty,
                    bool released, double speed) {
    tray_views(m,d,t,true);
    const bool inspecting=t>=4.60-1e-9;
    const char* phase=t<=4.10+1e-9?tray_phase(t,left,right,above_rim,inside):
                      !released?(t<4.135?"OPENING":"AWAIT RELEASE"):inside<0?"OUTSIDE TRAY":
                      t<4.25?"UNLOADED":t<4.55?"WITHDRAW":inspecting?"INSPECT":"SETTLE";
    header("Tray release  /  Plate "+plate,t,valid?phase:"INVALID",!valid);
    metric(0,"Picker normal",left*1000,"mN");
    metric(1,"Receiver normal",right*1000,"mN");
    metric(2,"Max vertex speed",speed*1000,"mm/s");
    metric(3,inspecting?"Groove inspection":"Groove occupancy",empty?"Empty":"Occupied");
    write(file);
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
    header(title,time_s,status,loaded);
  }

  void header(const std::string& title, double time_s, const std::string& status, bool loaded) {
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
