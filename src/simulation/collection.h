#pragma once

#include "../physics/deposit.h"
#include "../physics/variation.h"
#include "../rendering/calibration.h"
#include "../rendering/policy.h"
#include "../robotics/policy.h"
#include <charconv>
#include <iterator>
#include <random>
#include <string_view>

namespace oring::collection {
namespace fs=std::filesystem;
using policy::State;
constexpr int count=int(30*capture::finish+.5);
constexpr int opening=int(30*capture::open_at+.5);
constexpr double slide=.000380,drive=51*slide;

// The script refines the step at 4.4 s, exactly on a camera boundary.
inline int boundary(int frame,const capture::Trial& c) {
  return policy::tick(std::min(frame,opening),c.dt)+
         policy::tick(std::max(0,frame-opening),deposit::landing_step(c));
}

inline State target(const std::array<std::array<double,6>,2>& angles,
                    const capture::Script& script,double t) {
  State q{};
  for (int i:{0,1}) {
    for (int j=0;j<6;++j) q[7*i+j]=angles[i][j];
    q[7*i+6]=script.opening(t,i)/drive;
  }
  return q;
}

inline unsigned parse_seed(std::string_view text) {
  unsigned seed=0;
  const auto [end,ec]=std::from_chars(text.data(),text.data()+text.size(),seed);
  if (ec!=std::errc{} || end!=text.data()+text.size())
    throw std::runtime_error("Expected unsigned camera seed");
  return seed;
}

inline void scene(mjModel* m,const capture::Trial& c,const fs::path& dir,std::string_view text) {
  const unsigned seed=parse_seed(text);
  const int camera=mj_name2id(m,mjOBJ_CAMERA,"overhead");
  if (c.experiment!="deposit" || camera<0 || m->cam_bodyid[camera]!=0 || m->nlight<2 ||
      !fs::is_directory(dir) || !fs::is_empty(dir))
    throw std::runtime_error("Expected deposit scene and empty episode directory");

  // Seed zero retains the reference optics. Only move the fixed camera in
  // its horizontal plane, leaving the wrist calibration and physics intact.
  std::mt19937 random(seed);
  auto offset=[&] { return seed?2.*random()/random.max()-1.:0.; };
  auto* xy=m->cam_pos+3*camera;
  for (int j:{0,1}) xy[j]+=.010*offset();
  const double scale[]={1+.10*offset(),1+.10*offset()};
  for (int i:{0,1}) for (int j=0;j<3;++j) {
    m->light_diffuse[3*i+j]*=scale[i];
    m->light_specular[3*i+j]*=scale[i];
  }
  std::ofstream out(dir/"scene.json");
  out.exceptions(std::ios::failbit|std::ios::badbit);
  out<<std::setprecision(17)<<"{\"seed\":"<<seed<<",\"overhead_xy_m\":["<<xy[0]<<','<<xy[1]
     <<"],\"light_scale\":["<<scale[0]<<','<<scale[1]<<"],\"shallow_um\":"<<c.shallow()
     <<",\"radial_um\":"<<c.radial()<<",\"mujoco_version\":\""<<mj_versionString()<<"\"";
  if (const auto* v=variation::find(c.mode)) {
    out<<",\"variation\":{\"radius_delta_um\":"<<v->radius_delta_um
       <<",\"young_pa\":"<<v->young_pa<<",\"friction\":"<<v->friction
       <<",\"base_delta_um\":"<<v->base_delta_um<<",\"jaw_delta_um\":"<<v->jaw_delta_um<<'}';
  }
  out<<"}\n";
  out.close();
}

class Episode {
  const mjModel* m;
  const capture::Trial& trial;
  fs::path frames;
  policy::Joints joints;
  policy::Cameras cameras;
  std::unique_ptr<mjData,decltype(&mj_deleteData)> view;
  std::ofstream rgb,rows,evaluator,calibration;
  int frame=0,next_tick=0;

  int id(mjtObj kind,const std::string& name) const {
    const int k=mj_name2id(m,kind,name.c_str());
    if (k<0) throw std::runtime_error("Missing collection component "+name);
    return k;
  }

  void append(const State& q) {
    for (float x:q) {
      if (!std::isfinite(x)) throw std::runtime_error("Invalid transition");
      rows<<','<<x;
    }
  }

 public:
  Episode(const mjModel* model,const capture::Trial& c,const fs::path& dir,const fs::path& review)
      :m(model),trial(c),frames(review),joints(m,true),cameras(m),view(mj_makeData(m),mj_deleteData),
       rgb(dir/"rgb.bin",std::ios::binary),rows(dir/"transitions.csv"),
       evaluator(dir/"evaluator.csv"),calibration(dir/"calibration.csv") {
    if (!view || (!frames.empty() && !fs::create_directory(frames)))
      throw std::runtime_error("Cannot initialize episode");
    for (auto* stream:{&rgb,&rows,&evaluator,&calibration}) {
      stream->exceptions(std::ios::failbit|std::ios::badbit);
      *stream<<std::setprecision(17);
    }
    rows<<"frame,tick,time_s,next_tick,next_time_s";
    for (auto group:{"state","velocity","command","applied","next"})
      for (int i=0;i<14;++i) rows<<','<<group<<'_'<<i;
    rows<<'\n';
    calibration<<policy::calibration_header;
    evaluator<<"frame,time_s,left_x_m,left_y_m,left_z_m,left_qw,left_qx,left_qy,left_qz,"
               "right_x_m,right_y_m,right_z_m,right_qw,right_qx,right_qy,right_qz,"
               "left_outer_n,left_inner_n,right_outer_n,right_inner_n,left_up_n,right_up_n,"
               "tray_up_n,overlap_m,strain,groove_hits,left_outer_m,left_inner_m,right_outer_m,right_inner_m";
    for (int i=0;i<trial.nodes;++i)
      for (auto axis:{"x","y","z"}) evaluator<<",ring_"<<i<<'_'<<axis<<"_m";
    evaluator<<'\n';
  }

  // Close the previous transition with this observation, including at
  // 4.7 s. There is no command or image for an extra terminal transition.
  bool observe(int k,double t,const mjData* d) {
    if (k!=next_tick) return false;
    const auto state=joints.read(d);
    if (frame) {
      append(state);
      rows<<'\n';
    }
    if (frame==count) {
      rows.close();
      rgb.close();
      evaluator.close();
      calibration.close();
      return false;
    }
    next_tick=boundary(frame+1,trial);
    const double next_time=frame<opening?next_tick*trial.dt:
        capture::open_at+(next_tick-boundary(opening,trial))*deposit::landing_step(trial);
    rows<<frame<<','<<k<<','<<t<<','<<next_tick<<','<<next_time;
    append(state);

    // The script needs the previous solver state for feedforward. Refresh
    // camera kinematics on a scratch copy before issuing its next command.
    mju_copy(view->qpos,d->qpos,m->nq);
    view->time=d->time;
    mj_fwdPosition(m,view.get());
    policy::write_calibration(calibration,m,view.get(),true,frame);
    cameras.capture(view.get());
    for (const auto& image:cameras.images)
      rgb.write(reinterpret_cast<const char*>(image.data()),image.size());
    if (!frames.empty())
      cameras.save(frames/(std::to_string(frame)+".ppm"),trial.plate+"   "+trial.mode+
                   "   "+std::to_string(frame+1)+" / "+std::to_string(count));
    return true;
  }

  // Sample the reference and actual servo inputs on the first physics
  // step of the interval. The native controller keeps running between rows.
  void action(const mjData* d,const std::array<std::array<double,6>,2>& angles,
              const capture::Script& script,double t) {
    State velocity{},applied{};
    for (int i:{0,1}) {
      const std::string prefix=i?"right_":"left_";
      auto speed=[&](const std::string& name) { return d->qvel[m->jnt_dofadr[id(mjOBJ_JOINT,prefix+name)]]; };
      auto control=[&](const std::string& name) { return d->ctrl[id(mjOBJ_ACTUATOR,prefix+name)]; };
      for (int j=0;j<6;++j) {
        const auto name="joint"+std::to_string(j+1);
        velocity[7*i+j]=speed(name);
        applied[7*i+j]=control(name);
      }
      velocity[7*i+6]=(speed("outer_slide")+speed("inner_slide"))/(2*slide);
      applied[7*i+6]=control("outer_slide_open")/drive;
      if (control("outer_slide_open")!=control("inner_slide_open"))
        throw std::runtime_error("Asymmetric clip command");
    }
    append(velocity);
    append(target(angles,script,t));
    append(applied);
  }

  // After step2, the forces and derived positions still refer to the start
  // of the step. Never read the already advanced qpos/qvel for this frame.
  void measure(const mjData* d,double t,const extraction::Load& l,const extraction::Load& r,
               double support,int hits) {
    evaluator<<frame<<','<<t;
    for (auto name:{"left_tool_tip","right_tool_tip"}) {
      const int tip=id(mjOBJ_SITE,name);
      mjtNum q[4];
      mju_mat2Quat(q,d->site_xmat+9*tip);
      for (int j=0;j<3;++j) evaluator<<','<<d->site_xpos[3*tip+j];
      for (double x:q) evaluator<<','<<x;
    }
    double strain=0;
    for (int i=0;i<trial.nodes;++i)
      strain=std::max(strain,std::abs(d->flexedge_length[i]/m->flexedge_length0[i]-1));
    evaluator<<','<<l.tip<<','<<l.heel<<','<<r.tip<<','<<r.heel<<','<<l.vertical<<','<<r.vertical
             <<','<<support<<','<<l.overlap<<','<<strain<<','<<hits
             <<','<<l.tip_overlap<<','<<l.heel_overlap<<','<<r.tip_overlap<<','<<r.heel_overlap;
    for (int i=0;i<3*trial.nodes;++i) evaluator<<','<<d->flexvert_xpos[i];
    evaluator<<'\n';
    ++frame;
  }

  void check() const {
    if (frame!=count || rows.is_open()) throw std::runtime_error("Incomplete episode");
  }
};

inline void test_pilot() {
  using namespace capture;
  if (parse_seed("0")!=0 || parse_seed("12345")!=12345)
    throw std::runtime_error("Wrong camera seed");
  for (auto bad:{"","-1","1.5"," 1","1 ","42949672960"}) {
    try { parse_seed(bad); } catch (const std::runtime_error&) { continue; }
    throw std::runtime_error("Accepted malformed seed");
  }
  static_assert(std::size(pilot_cases)==12+std::size(variation::cases));
  for (const auto& p:pilot_cases) {
    const Script s{{"A","deposit",std::string(p.name),96,report_step},0};
    const auto left=s.picker(.45);
    if (pilot(s.run.mode)!=&p || outward(s.run.mode) ||
        bool(variation::find(p.name))!=p.name.starts_with("stress") ||
        std::abs(left[0]+radius+p.radial_um*1e-6)>1e-12 ||
        std::abs(left[2]+.000250-p.shallow_um*1e-6)>1e-12)
      throw std::runtime_error("Wrong pilot placement");
  }
  const Script missed{{"B","deposit","missed",96,report_step},0};
  const Script retry{{"B","deposit","retry",96,report_step},0};
  const double dt=deposit::landing_step(retry.run);
  const double correction=open_at+(boundary(133,retry.run)-boundary(132,retry.run))*dt;
  if (!(correction<retry_at && correction+dt>retry_at && finish-inspect>=.100-1e-12))
    throw std::runtime_error("Incorrect retry clock");
  for (int f=0;f<=count;++f) {
    const double t=f<opening?boundary(f,retry.run)*report_step:
        open_at+(boundary(f,retry.run)-boundary(opening,retry.run))*dt;
    if (missed.picker(t)!=retry.picker(t) || missed.receiver(t)!=retry.receiver(t))
      throw std::runtime_error("Arm preview revealed correction");
    if (f<=133 && target({},missed,t)!=target({},retry,t))
      throw std::runtime_error("Early retry command");
  }
  for (bool right:{false,true}) {
    if (missed.opening(finish,right)!=0 || retry.opening(open_at,right)!=0 ||
        retry.opening(correction,right)!=0 || retry.opening(correction+dt,right)<=0 ||
        retry.opening(134./30,right)!=drive)
      throw std::runtime_error("Incorrect missed opening or correction");
  }
  for (auto tool:{&Script::picker,&Script::receiver}) {
    const auto start=(missed.*tool)(open_at);
    if ((missed.*tool)(finish)!=(retry.*tool)(finish) ||
        std::abs((retry.*tool)(inspect)[2]-start[2]-.012)>1e-12 ||
        (retry.*tool)(finish)!=(retry.*tool)(inspect))
      throw std::runtime_error("Incomplete retry withdrawal");
  }
}

inline void test() {
  test_pilot();
  const capture::Trial run{"A","deposit","nominal",96,capture::report_step};
  if (count!=141 || opening!=132 || boundary(opening,run)!=176000 || boundary(count,run)!=224000)
    throw std::runtime_error("Invalid collection boundaries");
  for (int frame=0;frame<=count;++frame) {
    const int k=boundary(frame,run);
    const double dt=frame<opening?run.dt:deposit::landing_step(run);
    const double time=frame<opening?k*dt:capture::open_at+(k-176000)*dt;
    if (std::abs(time-frame/30.)>dt/2) throw std::runtime_error("Collection clock drift");
  }
  for (const auto& p:capture::outward_cases) {
    const capture::Script script{{"A","deposit",std::string(p.name),96,capture::report_step},0};
    const auto left=script.picker(.45);
    if (capture::outward(script.run.mode)!=&p ||
        std::abs(left[0]+capture::radius+p.radial_um*1e-6)>1e-12 ||
        std::abs(left[2]+.000250-p.shallow_um*1e-6)>1e-12)
      throw std::runtime_error("Wrong outward placement");
    const auto closed=target({},script,capture::open_at);
    const auto opened=target({},script,capture::open_at+.001);
    if (closed[6]!=0 || closed[13]!=0 || opened[6]!=1 || opened[13]!=1)
      throw std::runtime_error("Wrong release command");
  }
}
}  // namespace oring::collection
