// The inference process sees only three unannotated images and the joint state.
// Stop on a measured fault and verify the same actions from a clean reset.
#include "../robotics/policy.h"
#include "../rendering/policy.h"
#include "../physics/policy.h"
#include "../physics/impact.h"
#include "../physics/calibration.h"
#include "../rendering/calibration.h"
#include "collection.h"
#include "contact_grid.h"
#include "floor_response.h"
#include "handoff_guards.h"
#include "impulse.h"
#include "paths.h"
#include "preview.h"
#include "slides.h"
#include <array>
#include <bit>
#include <cstdint>
#include <fstream>
#include <future>
#include <iomanip>
#include <iostream>
#include <limits>
#include <optional>
#include <sstream>

namespace fs=std::filesystem;
using namespace oring::policy;
namespace {
static_assert(sizeof(Chunk)==16*14*4 && std::endian::native==std::endian::little);

constexpr int replay_frames=141;
static_assert(replay_frames/30. == oring::capture::finish);
static_assert(replay_frames == oring::collection::count);

// Only the four development validation resets are available to this comparison.
bool validation_case(std::string_view plate,std::string_view task,std::string_view window,
                     std::string_view seed,std::string_view mode,std::string_view label) {
  if(task!="refined" || window!="4" || (label!="pretrained" && label!="adapted")) return false;
  if(plate=="A") return (mode=="valid1" && seed=="1007") || (mode=="valid2" && seed=="1008");
  if(plate=="B") return (mode=="valid1" && seed=="2007") || (mode=="valid2" && seed=="2008");
  return false;
}

void test_validation() {
  for(auto label:{"pretrained","adapted"}) {
    if(!validation_case("A","refined","4","1007","valid1",label) ||
       !validation_case("A","refined","4","1008","valid2",label) ||
       !validation_case("B","refined","4","2007","valid1",label) ||
       !validation_case("B","refined","4","2008","valid2",label))
      throw std::runtime_error("Missing validation start");
  }
  if(validation_case("C","refined","4","1007","valid1","adapted") ||
     validation_case("B","refined","4","1007","valid1","adapted") ||
     validation_case("A","refined","4","1007","valid2","adapted") ||
     validation_case("A","refined","4","1007","test1","adapted") ||
     validation_case("A","refined","4","1007","train1","adapted") ||
     validation_case("A","ring","4","1007","valid1","adapted") ||
     validation_case("A","refined","16","1007","valid1","adapted") ||
     validation_case("A","refined","4","1007","valid1","other"))
    throw std::runtime_error("Unexpected validation start");
}

// The script supplies one target per complete 30 Hz interval. Validate the
// entire tape up front, including commands beyond a possible early stop.
std::vector<Chunk> read_targets(std::istream& in) {
  std::vector<Chunk> tape((replay_frames+15)/16);
  for(int frame=0;frame<replay_frames;++frame) {
    auto& q=tape[frame/16][frame%16];
    if(!in.read(reinterpret_cast<char*>(q.data()),sizeof q))
      throw std::runtime_error("Incomplete replay target");
    for(float x:q) if(!std::isfinite(x)) throw std::runtime_error("Nonfinite replay target");
  }
  if(in.peek()!=std::char_traits<char>::eof() || !in.eof() || in.bad())
    throw std::runtime_error("Unexpected replay data");
  return tape;
}

// Three future samples fit in a 16-command chunk with a 4-step refresh.
const State& knot(const std::vector<Chunk>& tape,int index) {
  const int i=std::clamp(index,0,replay_frames-1);
  return tape.at(i/16)[i%16];
}

struct Segment {
  const State &previous,&start,&end,&next;
};

Segment segment(const std::vector<Chunk>& knots,int frame) {
  return {knot(knots,frame-1),knot(knots,frame),knot(knots,frame+1),knot(knots,frame+2)};
}

// Keep the executed prefix. Only the current prediction can supply preview
// knots, including on replay when later chunks are already in memory.
void refresh(std::vector<Chunk>& plan,int frame,const Chunk& chunk) {
  for(int j=0;j<4+3 && frame+j<replay_frames;++j)
    plan.at((frame+j)/16)[(frame+j)%16]=chunk[j];
}

// Invert Arms::solve at one target. Its x coordinate is measured outward
// from the station, so a world +X shift has opposite signs at the two arms.
// The planar approach keeps the wrist pitch and both clip channels intact.
void translate_arm(State& q,int arm,double dx,double rise) {
  if(dx==0 && rise==0) return;
  const double shoulder=q[arm+1],elbow=q[arm+2],pitch=shoulder-elbow-q[arm+3];
  const double angle=elbow-shoulder+std::atan2(.060,.245);
  const double fore=std::hypot(.245,.060),reach=.074+.0353+.1347;
  const double x=.340-.020+.264*std::cos(shoulder)-fore*std::cos(angle)-reach*std::cos(pitch);
  const double z=.104+.264*std::sin(shoulder)+fore*std::sin(angle)-reach*std::sin(pitch);
  const auto next=oring::Arms::solve(x+(arm?dx:-dx),z+rise,pitch);
  for(int j=1;j<=3;++j) q[arm+j]=static_cast<float>(next[j]);
}

State lifted_target(State q,double rise) {
  translate_arm(q,0,0,rise);
  return q;
}

// Preserve all four original chunks. The tracker reads through k+3, so
// target 19 is the earliest change that leaves the first 16 commands intact.
double lift_height(int k) {
  return .0015*oring::capture::ramp(k/30.,.60,.72);
}

void append_lift(PreviewPlan& plan) {
  if(!plan.lifting() || plan.crossed.size()!=PreviewPlan::handoff_frames/4)
    throw std::runtime_error("Missing seated prefix");
  const auto& last=plan.crossed.back();
  const State seat=last[3];
  if(seat[6]!=0 || seat[13]!=0 || !std::all_of(last.begin()+1,last.begin()+7,
                                               [&](const State& q){ return q==seat; }))
    throw std::runtime_error("Lift requires a stationary closed seat");
  for(int frame=PreviewPlan::handoff_frames;frame<plan.frames;frame+=4) {
    auto& chunk=plan.crossed.emplace_back();
    for(int j=0;j<16;++j) chunk[j]=lifted_target(seat,lift_height(frame+j));
  }
}

// The short and lead schedules both arrive at target 2. Only lead shifts
// target 1. Preview 2 also affects the first Hermite interval.
double lateral_shift(const PreviewPlan& plan,int k) {
  const int finish=plan.code=="lateral"?4:plan.code=="early"?3:2;
  const int start=finish-(plan.code=="short"?1:2);
  return plan.correction_um*1e-6*oring::capture::ramp(k,start,finish);
}

void plan_lateral(PreviewPlan& plan) {
  for(int frame=0;frame<PreviewPlan::handoff_frames;frame+=4) {
    // Derive the entire approach from the original pair before translating
    // any commands. Feeding a shifted target 1 back would change every stride.
    auto& chunk=plan.crossed.emplace_back(plan.fixed_targets(frame));
    for(int i=0;i<16;++i) {
      const double dx=lateral_shift(plan,frame+i);
      for(int arm:{0,7}) translate_arm(chunk[i],arm,dx,0);
    }
  }
  append_lift(plan);
}

// Check every distinct suffix knot using the loaded fixture. Only scratch
// data sees the trial angles. The physical arms follow the normal servos.
void check_lift(const mjModel* m,const PreviewPlan& plan) {
  std::unique_ptr<mjData,decltype(&mj_deleteData)> scratch(mj_makeData(m),mj_deleteData);
  const int site=mj_name2id(m,mjOBJ_SITE,"left_tool_tip");
  if(!scratch || site<0) throw std::runtime_error("Missing picker for lift check");
  const int body=m->site_bodyid[site];
  auto* d=scratch.get();
  std::array<int,6> joints;
  for(int j=0;j<6;++j) {
    joints[j]=mj_name2id(m,mjOBJ_JOINT,("left_joint"+std::to_string(j+1)).c_str());
    if(joints[j]<0) throw std::runtime_error("Missing picker joint");
  }
  mjtNum origin[3],rotation[4];
  State prior=plan.crossed[3][3];
  for(int k=16;k<plan.frames;++k) {
    const auto& q=plan.crossed[k/4][k%4];
    for(int j=0;j<6;++j) {
      const int id=joints[j];
      const auto* range=m->jnt_range+2*id;
      if(!(range[0]<=q[j] && q[j]<=range[1] && 30*std::abs(q[j]-prior[j])<=1.5))
        throw std::runtime_error("Lift exceeds picker range or speed");
      d->qpos[m->jnt_qposadr[id]]=q[j];
    }
    mj_kinematics(m,d);
    const auto* orientation=d->xquat+4*body;
    // mj_kinematics updates the body, not the site 192 mm from its origin.
    mjtNum position[3];
    mju_rotVecQuat(position,m->site_pos+3*site,orientation);
    for(int i=0;i<3;++i) position[i]+=d->xpos[3*body+i];
    if(k==16) {
      mju_copy3(origin,position);
      mju_copy4(rotation,orientation);
    }
    const mjtNum goal[]{origin[0],origin[1],origin[2]+lift_height(k)};
    mjtNum delta[3];
    mju_subQuat(delta,orientation,rotation);
    if(!(mju_dist3(position,goal)<.5e-6 && mju_norm3(delta)<1e-6))
      throw std::runtime_error("Nonvertical picker target");
    prior=q;
  }
}

// Compare the exact float32 targets sent to the servos with an unshifted
// plan, including every overlapping preview and the full lift. Kinematics
// uses separate scratch data and never moves the physical arms at reset.
void check_lateral(const mjModel* m,const PreviewPlan& plan,const fs::path& out) {
  auto base=plan;
  base.correction_um=0;
  base.crossed.clear();
  plan_lateral(base);
  std::unique_ptr<mjData,decltype(&mj_deleteData)> scratch(mj_makeData(m),mj_deleteData);
  auto* d=scratch.get();
  if(!d) throw std::runtime_error("Missing lateral check state");
  double position_error=0,rotation_error=0;
  for(int arm:{0,7}) {
    const std::string prefix=arm?"right_":"left_";
    const int site=mj_name2id(m,mjOBJ_SITE,(prefix+"tool_tip").c_str());
    if(site<0) throw std::runtime_error("Missing lateral mount");
    const int body=m->site_bodyid[site];
    int joints[6];
    for(int j=0;j<6;++j) {
      joints[j]=mj_name2id(m,mjOBJ_JOINT,(prefix+"joint"+std::to_string(j+1)).c_str());
      if(joints[j]<0) throw std::runtime_error("Missing lateral joint");
    }
    auto pose=[&](const State& q,mjtNum* pos,mjtNum* rot) {
      for(int j=0;j<6;++j) {
        const int joint=joints[j];
        const auto* limit=m->jnt_range+2*joint;
        const double angle=q[arm+j];
        if(!(limit[0]<=angle && angle<=limit[1]))
          throw std::runtime_error("Lateral target outside joint range");
        d->qpos[m->jnt_qposadr[joint]]=angle;
      }
      mj_kinematics(m,d);
      mju_copy4(rot,d->xquat+4*body);
      mju_rotVecQuat(pos,m->site_pos+3*site,rot);
      mju_addTo3(pos,d->xpos+3*body);
    };
    for(int frame=0;frame<plan.frames;frame+=4) for(int i=0;i<16;++i) {
      const auto& nominal=base.crossed.at(frame/4)[i];
      const auto& chunk=plan.crossed.at(frame/4);
      const auto& q=chunk[i];
      const double dx=lateral_shift(plan,frame+i);
      for(int j=arm;j<=arm+6;++j) {
        if((dx==0 || j==arm || j>=arm+4) && q[j]!=nominal[j])
          throw std::runtime_error("Lateral correction changed a fixed channel");
        if(i && j<arm+6 && 30*std::abs(q[j]-chunk[i-1][j])>1.5)
          throw std::runtime_error("Lateral target exceeds speed limit");
      }
      mjtNum goal[3],ref[4],actual[3],rot[4],delta[3];
      pose(nominal,goal,ref);
      pose(q,actual,rot);
      goal[0]+=dx;
      mju_subQuat(delta,rot,ref);
      const double distance=mju_dist3(actual,goal),angle=mju_norm3(delta);
      if(!(distance<.5e-6 && angle<1e-6))
        throw std::runtime_error("Lateral target missed the requested translation");
      position_error=std::max(position_error,distance);
      rotation_error=std::max(rotation_error,angle);
    }
  }
  std::ofstream file(out/"lateral.csv");
  if(!(file<<std::setprecision(17)<<plan.correction_um<<','<<position_error*1e6<<','<<rotation_error<<'\n'))
    throw std::runtime_error("Missing lateral check output");
}

// Start smoothing only when the cubic and the new spline can meet at
// rest. Clip apertures have a separate drive and can move during a hold.
bool arm_hold(const std::vector<Chunk>& tape,int frame) {
  if(frame<1 || frame+2>=replay_frames) return false;
  const auto& q=knot(tape,frame);
  for(int offset:{-1,1,2}) {
    const auto& other=knot(tape,frame+offset);
    for(int j=0;j<14;++j)
      if(j%7!=6 && q[j]!=other[j]) return false;
  }
  return true;
}

void test_targets() {
  std::string raw;
  for(int frame=0;frame<replay_frames;++frame) {
    State q{};
    q.back()=frame;
    raw.append(reinterpret_cast<const char*>(q.data()),sizeof q);
  }
  std::istringstream input(raw);
  auto tape=read_targets(input);
  for(int i=0;i<replay_frames;++i)
    if(tape.at(i/16)[i%16].back()!=i) throw std::runtime_error("Shifted replay target");
  if(arm_hold(tape,0) || !arm_hold(tape,15) || arm_hold(tape,replay_frames-2))
    throw std::runtime_error("Incorrect replay hold");
  // No blend at frame zero. Its cubic must use exactly knots 0, 0, 1, 2
  // even when the remainder of the action chunk is present in the plan.
  const auto first=segment(tape,0);
  if(&first.previous!=&tape[0][0] || &first.start!=&tape[0][0] ||
     &first.end!=&tape[0][1] || &first.next!=&tape[0][2])
    throw std::runtime_error("Wrong first interval preview");
  tape[1][1][12]=.01f;
  if(arm_hold(tape,15)) throw std::runtime_error("Moving joint at splice");
  auto plan=tape;
  Chunk chunk{};
  for(int frame=0;frame<replay_frames;frame+=4) {
    for(int j=0;j<16;++j) chunk[j].back()=frame*100+j;
    refresh(plan,frame,chunk);
    if(frame && knot(plan,frame-1).back()!=(frame-4)*100+3)
      throw std::runtime_error("Rewrote an executed knot");
    for(int j=0;j<7;++j)
      if(knot(plan,frame+j).back()!=frame*100+std::min(j,replay_frames-1-frame))
        throw std::runtime_error("Stale policy preview");
  }
  auto reject=[](const std::string& bytes) {
    std::istringstream invalid(bytes);
    try { read_targets(invalid); }
    catch(const std::runtime_error&) { return; }
    throw std::runtime_error("Accepted malformed replay");
  };
  reject(raw+"x");
  reject(raw.substr(1));
  const float bad=std::numeric_limits<float>::quiet_NaN();
  raw.replace(raw.size()-sizeof bad,sizeof bad,reinterpret_cast<const char*>(&bad),sizeof bad);
  reject(raw);
}

Chunk request(int frame,const State& q,const Cameras& views) {
  const uint32_t index=frame;
  std::cout.write(reinterpret_cast<const char*>(&index),sizeof index);
  std::cout.write(reinterpret_cast<const char*>(q.data()),sizeof q);
  for (auto& im:views.images) {
    if (im.size()!=640*360*3) throw std::runtime_error("Wrong camera shape");
    std::cout.write(reinterpret_cast<const char*>(im.data()),im.size());
  }
  std::cout.flush();
  return read_chunk(std::cin);
}

// Positive controls with known cube coordinates. Feed the same absolute
// targets as a model would, without guiding the servos between frames.
State stock_target(const std::string& task,const State& initial,int frame) {
  const auto ramp=[frame](int first,int last) {
    const double u=std::clamp(double(frame-first)/(last-first),0.,1.);
    return u*u*(3-2*u);
  };
  State q=initial;
  if(task=="demo_both") {
    const auto up=oring::Arms::solve(.130,.260);
    for(int side:{0,7}) for(int j=0;j<6;++j)
      q[side+j]=std::lerp(double(initial[side+j]),up[j],ramp(0,36));
    return q;
  }
  if(task!="demo_reach" && task!="demo_block")
    throw std::runtime_error("Unknown stock control");
  const auto down=oring::Arms::solve(.100,.020,std::numbers::pi/2);
  const auto up=oring::Arms::solve(.100,.085,std::numbers::pi/2);
  for(int j=0;j<6;++j) {
    const double approach=std::lerp(double(initial[j]),down[j],ramp(0,39));
    q[j]=std::lerp(approach,up[j],task=="demo_block"?ramp(65,82):0.);
  }
  if(task=="demo_block") q[6]=std::lerp(double(initial[6]),.21,ramp(49,57));
  return q;
}

// Stock fingers and one free, 32 mm cube. A contact between an arm
// and anything except the cube is a stop, including arm-arm contact.
struct Block {
  int block,site[2],base[2],fingers[2];
  double nearest=1,highest=0;
  int held=0;
  bool reached=false,lift=false,coordinated=false,touched=false;
  std::string stop;
  Block(const mjModel* m,mjData* d) {
    oring::Arms start(m,d,true);
    block=mj_name2id(m,mjOBJ_BODY,"block");
    for(int i:{0,1}) {
      std::string p=i?"right_":"left_";
      site[i]=mj_name2id(m,mjOBJ_SITE,(p+"grasp_site").c_str());
      base[i]=mj_name2id(m,mjOBJ_BODY,(p+"arm").c_str());
      fingers[i]=mj_name2id(m,mjOBJ_BODY,i?"left_right_finger":"left_left_finger");
      if(site[i]<0 || base[i]<0 || fingers[i]<0) throw std::runtime_error("Missing stock arm");
    }
    if(block<0 || m->nu!=14) throw std::runtime_error("Missing free block");
  }
  void sample(const mjModel* m,const mjData* d) {
    auto arm=[&](int b){
      for(;b>0;b=m->body_parentid[b]) if(b==base[0] || b==base[1]) return true;
      return false;
    };
    bool contact[2]{};
    for(int i=0;i<d->ncon;++i) {
      const auto& c=d->contact[i];
      if(c.efc_address<0) continue;
      const int a=m->geom_bodyid[c.geom[0]],b=m->geom_bodyid[c.geom[1]];
      if(!arm(a)&&!arm(b)) continue;
      if(a!=block && b!=block) stop="rigid_contact";
      else {
        touched=true;
        for(int body=a==block?b:a;body>0;body=m->body_parentid[body])
          for(int j:{0,1}) contact[j]|=body==fingers[j];
      }
    }
    const auto* x=d->xpos+3*block;
    const auto* l=d->site_xpos+3*site[0];
    const auto* r=d->site_xpos+3*site[1];
    nearest=std::min(nearest,mju_dist3(l,x));
    highest=std::max(highest,x[2]-.016);
    reached|=nearest<.05;
    held=contact[0] && contact[1] && x[2]>.036 ? held+1:0;
    lift|=(held-1)*m->opt.timestep>=.100;
    coordinated|=l[2]>.23 && r[2]>.23;
  }
};

// Offline kinematics on measured joint poses. Never stream these poses to a drive.
void recorded(const mjModel* m,mjData* d,bool render) {
  if(m->nu!=14) throw std::runtime_error("Stock arms required");
  int sites[2],address[2][8];
  for(int i:{0,1}) {
    const std::string p=i?"right_":"left_";
    sites[i]=mj_name2id(m,mjOBJ_SITE,(p+"grasp_site").c_str());
    for(int j=0;j<8;++j) {
      const auto suffix=j<6?"joint"+std::to_string(j+1):j==6?"left_finger":"right_finger";
      const int id=mj_name2id(m,mjOBJ_JOINT,(p+suffix).c_str());
      if(sites[i]<0 || id<0) throw std::runtime_error("Missing recorded joint");
      address[i][j]=m->jnt_qposadr[id];
    }
  }
  std::optional<Cameras> camera;
  if(render) camera.emplace(m);
  State q;
  while(std::cin.read(reinterpret_cast<char*>(q.data()),sizeof q)) {
    for(float v:q) if(!std::isfinite(v)) throw std::runtime_error("Bad recorded pose");
    for(int i:{0,1}) for(int j=0;j<8;++j)
      d->qpos[address[i][j]]=j<6?q[7*i+j]:.0475*q[7*i+6];
    mj_fwdPosition(m,d);
    if(render) {
      camera->capture(d);
      for(const auto& im:camera->images)
        std::cout.write(reinterpret_cast<const char*>(im.data()),im.size());
    } else for(int site:sites)
      std::cout.write(reinterpret_cast<const char*>(d->site_xpos+3*site+2),sizeof(double));
  }
  if(!std::cin.eof() || std::cin.gcount()) throw std::runtime_error("Truncated recorded pose");
}

// Subdivide the original rounded intervals. Rounding directly on the
// finer grid would change the duration and derivatives of the commands.
struct Clock {
  double dt;
  int ratio;
  int subdivisions=1;

  // The first frame uses at least 16 subdivisions. The B1 refinement
  // doubles the integration rate for every frame, including frame zero.
  static Clock handoff(double dt,int factor) {
    return {dt,factor>=16?1:16/factor,factor};
  }
  int boundary(int frame) const {
    const double base=dt*subdivisions;
    return subdivisions*(tick(frame,base)+(frame?tick(1,base)*(ratio-1):0));
  }
  double time(int step) const {
    const int fine=std::min(step,boundary(1));
    return (step-fine+double(fine)/ratio)*dt;
  }
};

void test_clock() {
  const Clock reference{6.25e-6,16};
  const auto full=Clock::handoff(reference.dt/16,16),twice=Clock::handoff(reference.dt/32,32);
  if(twice.ratio!=1 || twice.boundary(1)!=170656 ||
     full.boundary(PreviewPlan::isolation_frames)!=682672 ||
     twice.boundary(PreviewPlan::isolation_frames)!=1365344 || twice.time(842972)!=full.time(421486))
    throw std::runtime_error("Incorrect B1 refinement clock");
  for(int f=0;f<=PreviewPlan::isolation_frames;++f)
    if(twice.time(twice.boundary(f))!=full.time(full.boundary(f)))
      throw std::runtime_error("Shifted B1 observation");
  for (int factor:{1,2,4}) {
    const Clock fine{reference.dt/factor,16,factor};
    if (fine.boundary(1)!=85328*factor || fine.boundary(replay_frames)!=831995*factor)
      throw std::runtime_error("Wrong replay step count");
    for (int f=0;f<=150;++f) {
      const int step=reference.boundary(f);
      const double t=reference.time(step);
      if (std::abs(t-f/30.)>reference.dt/2 || fine.boundary(f)!=step*factor ||
          fine.time(step*factor)!=t)
        throw std::runtime_error("Clock drift across refinement");
    }
  }
  const int first=reference.boundary(1);
  for(int factor:{1,2,4,8,16}) {
    const auto fine=Clock::handoff(reference.dt/factor,factor);
    const int end=fine.boundary(4);
    if(fine.boundary(1)!=first || end!=85328+16000*factor ||
       fine.boundary(16)!=85328+80000*factor)
      throw std::runtime_error("Wrong handoff step count");
    if(factor==16 && fine.boundary(PreviewPlan::replan_frames)!=1024000)
      throw std::runtime_error("Wrong archived prediction horizon");
    if(factor==16 && (fine.boundary(24)!=2048000 || fine.boundary(PreviewPlan::lift_frames)!=2389328))
      throw std::runtime_error("Wrong lift or hold horizon");
    if(fine.time(1)!=reference.dt/16 ||
       std::abs(fine.time(end)-fine.time(end-1)-reference.dt/factor)>1e-15)
      throw std::runtime_error("Changed first or last handoff interval");
    for(int f=0;f<=PreviewPlan::lift_frames;++f)
      if(fine.time(fine.boundary(f))!=reference.time(reference.boundary(f)))
        throw std::runtime_error("Shifted handoff camera time");
    for(int step=0;step<=reference.boundary(16);++step) {
      const int matched=step<=first?step:first+factor*(step-first);
      if(fine.time(matched)!=reference.time(step))
        throw std::runtime_error("Shifted handoff solve");
    }
  }
}

// Count accepted solves, including the first loaded solve. Both replan
// experiments use the same integration step before and after frame one.
struct LoadIntervals {
  struct Run {
    int longest=0,current=0;
    void sample(bool loaded) {
      current=loaded?current+1:0;
      longest=std::max(longest,current);
    }
  } left,both;

  void sample(const std::array<double,4>& pads) {
    const bool picker=std::min(pads[0],pads[1])>oring::extraction::loaded;
    left.sample(picker);
    both.sample(picker && std::min(pads[2],pads[3])>oring::extraction::loaded);
  }

  std::string row(const Clock& clock) const {
    if(clock.ratio!=1) throw std::runtime_error("Expected uniform load intervals");
    std::ostringstream out;
    out<<std::setprecision(17)<<left.longest*clock.dt<<','<<left.current*clock.dt<<','
       <<both.longest*clock.dt<<','<<both.current*clock.dt<<'\n';
    return out.str();
  }
};

void test_load_intervals() {
  const double threshold=oring::extraction::loaded,high=threshold+1;
  LoadIntervals loads;
  loads.sample({high,high,high,high});
  loads.sample({high,high,high,high});
  loads.sample({high,threshold,high,high});
  loads.sample({high,high,threshold,high});
  loads.sample({high,high,high,threshold});
  loads.sample({high,high,high,high});
  if(loads.row(Clock{.25,1})!="0.75,0.75,0.5,0.25\n")
    throw std::runtime_error("Joined disjoint load intervals");
  loads.sample({threshold,high,high,high});
  if(loads.row(Clock{.25,1})!="0.75,0,0.5,0\n")
    throw std::runtime_error("Lost longest load interval");
}

struct Result {
  std::string trace,metrics,pair,impact,views;
  double gap;
  int blend_start;
  std::string slides,extrema,paths,slide_stop;
  std::pair<std::string,std::string> contacts;
  std::string impulse,guards,load,lift,lateral_margins;
  bool operator==(const Result&) const = default;
};

// The first simulation publishes an applied chunk every four commands.
// The replay owns its tape and never requests inference.
using Sender=std::array<std::promise<Chunk>,PreviewPlan::lift_frames/4>;
using Receiver=std::array<std::future<Chunk>,PreviewPlan::lift_frames/4>;

Receiver subscribe(Sender& sender) {
  Receiver receiver;
  for(std::size_t i=0;i<sender.size();++i) receiver[i]=sender[i].get_future();
  return receiver;
}

void test_early_stop() {
  Receiver receiver;
  Chunk first{};
  first[0][0]=1;
  {
    Sender sender;
    receiver=subscribe(sender);
    sender[0].set_value(first);
  }
  if(receiver[0].get()!=first) throw std::runtime_error("Changed live prediction");
  try { receiver[1].get(); }
  catch(const std::future_error& e) {
    if(e.code()==std::future_errc::broken_promise) return;
    throw;
  }
  throw std::runtime_error("Accepted prediction after guard");
}

void test_receiver(const std::array<Chunk,4>& fixed,const PreviewPlan& lift) {
  auto recorded=fixed;
  for(int c=0;c<4;++c) for(int i=0;i<16;++i) {
    if(c==3 && i>=1 && i<=6) continue; // stationary splice
    const float delta=.001f*(16*c+i+1);
    recorded[c][i][13]=delta;
    if(c || i>=2) for(int j=0;j<14;++j) if(j%7!=6) recorded[c][i][j]+=delta;
  }
  auto bytes=[&] {
    return std::string(reinterpret_cast<const char*>(fixed.data()),sizeof fixed)+
           std::string(reinterpret_cast<const char*>(recorded.data()),sizeof recorded);
  };
  for(std::string_view code:{"fixed","arms","clip","recorded"}) {
    std::istringstream input(bytes());
    auto plan=PreviewPlan::bounded(code,&input,"--receiver");
    if(!plan.replan_test || plan.offset_test() || plan.fixed_speed || plan.start)
      throw std::runtime_error("Unexpected receiver controller");
    append_lift(plan);
    for(int c=0;c<4;++c) for(int i=0;i<16;++i) for(int j=0;j<14;++j) {
      const bool use_recorded=code=="recorded" || (j==13?code=="clip":code=="arms");
      if(plan.crossed[c][i][j]!=(use_recorded?recorded:fixed)[c][i][j])
        throw std::runtime_error("Changed receiver swap or preview");
    }
    if(plan.crossed.size()!=7 || !std::equal(plan.crossed.begin()+4,plan.crossed.end(),lift.crossed.begin()+4))
      throw std::runtime_error("Changed receiver lift");
  }
  auto reject=[](std::string_view code,const std::string& data) {
    std::istringstream input(data);
    try { PreviewPlan::bounded(code,&input,"--receiver"); }
    catch(const std::runtime_error&) { return; }
    throw std::runtime_error("Accepted invalid receiver tapes");
  };
  for(auto code:{"base","clips","both","seat",""}) reject(code,bytes());
  reject("arms",bytes().substr(0,8*sizeof(Chunk)-1));
  reject("clip",bytes()+"x");
  // Validate both sources even for controls that discard an entire tape.
  for(float* target:{&recorded[0][0][0],&recorded[0][1][7],&recorded[3][15][6],&recorded[3][3][13]}) {
    const auto old=*target;
    *target+=.01f;
    reject("fixed",bytes());
    *target=old;
  }
  recorded[3][15][13]=std::numeric_limits<float>::quiet_NaN();
  reject("fixed",bytes());
}

void test_lateral() {
  State q{};
  for(int arm:{0,7}) {
    const auto pose=oring::Arms::solve(.06,.06,(arm?55:79)*std::numbers::pi/180);
    std::copy(pose.begin(),pose.end(),q.begin()+arm);
  }
  const std::string row(reinterpret_cast<const char*>(q.data()),sizeof q);
  auto input=[&](double dx) {
    return row+row+std::string(reinterpret_cast<const char*>(&dx),sizeof dx);
  };
  auto reject=[](std::string_view code,const std::string& bytes) {
    std::istringstream in(bytes);
    try { PreviewPlan::bounded(code,&in,"--offset"); }
    catch(const std::runtime_error&) { return; }
    throw std::runtime_error("Accepted invalid lateral input");
  };
  struct Schedule { std::string_view code; std::array<double,4> weights; };
  constexpr Schedule schedules[]{
    {"lateral",{0,0,0,.5}},{"early",{0,0,.5,1}},
    {"short",{0,0,1,1}},{"lead",{0,.5,1,1}}
  };
  for(const auto& schedule:schedules) {
    for(double bad:{-25.01,25.01,std::numeric_limits<double>::infinity(),
                    std::numeric_limits<double>::quiet_NaN()})
      reject(schedule.code,input(bad));
    reject(schedule.code,row+row);
    reject(schedule.code,input(0)+"x");
  }
  reject("unknown",input(0));
  reject("fixed",input(0));
  std::istringstream in(row+row);
  auto fixed=PreviewPlan::bounded("fixed",&in,"--offset");
  for(int frame=0;frame<16;frame+=4) fixed.crossed.push_back(fixed.fixed_targets(frame));
  append_lift(fixed);
  for(const auto& [code,weights]:schedules) for(double um:{-25.,0.,8.125,25.}) {
    std::istringstream stream(input(um));
    auto plan=PreviewPlan::bounded(code,&stream,"--offset");
    plan_lateral(plan);
    if(!plan.offset_test() || !plan.lateral() || plan.code!=code || plan.fixed_speed!=1.775 ||
       plan.correction_um!=um || plan.crossed.size()!=7)
      throw std::runtime_error("Unexpected lateral plan");
    for(int c=0;c<7;++c) for(int i=0;i<16;++i) {
      const int k=4*c+i;
      const double dx=um*1e-6*(k<4?weights[k]:1.);
      const auto& target=plan.crossed[c][i];
      const auto& base=fixed.crossed[c][i];
      if(dx==0 && std::memcmp(target.data(),base.data(),sizeof(State)))
        throw std::runtime_error("Lateral plan changed an unshifted target");
      if(i<12 && c && (c!=4 || i<3) && target!=plan.crossed[c-1][i+4])
        throw std::runtime_error("Changed lateral preview at refresh");
      for(int arm:{0,7}) {
        const double pitch=(arm?55:79)*std::numbers::pi/180;
        const auto expected=oring::Arms::solve(.06+(arm?dx:-dx),.06+(c>=4 && !arm?lift_height(k):0),pitch);
        for(int j=0;j<7;++j) {
          if(j>=1 && j<=3 ? std::abs(target[arm+j]-expected[j])>5e-7 : target[arm+j]!=base[arm+j])
            throw std::runtime_error("Unexpected lateral knot");
        }
      }
    }
  }
  // Check the moving approach, including every preview and the lift.
  auto moving=[&](std::string_view code) {
    std::istringstream stream(input(25.));
    auto plan=PreviewPlan::bounded(code,&stream,"--offset");
    for(int arm:{0,7}) (*plan.start)[1][arm+1]+=.0001f;
    plan_lateral(plan);
    return plan;
  };
  auto compare=[](const PreviewPlan& from,const PreviewPlan& to,int first,int last) {
    if(from.start!=to.start) throw std::runtime_error("Changed the stride input");
    for(int c=0;c<7;++c) for(int i=0;i<16;++i) {
      const auto& a=from.crossed[c][i];
      const auto& b=to.crossed[c][i];
      const int k=4*c+i;
      const bool changed=std::memcmp(a.data(),b.data(),sizeof(State))!=0;
      if(changed!=(first<=k && k<=last) || a[6]!=b[6] || a[13]!=b[13])
        throw std::runtime_error("Early translation changed unrelated commands");
    }
  };
  const auto current=moving("lateral"),early=moving("early");
  const auto short_ramp=moving("short"),lead=moving("lead");
  compare(current,early,2,3);
  compare(early,short_ramp,2,2);
  compare(short_ramp,lead,1,1);
  std::vector<Chunk> sent(1);
  refresh(sent,0,lead.crossed.front());
  const auto first=segment(sent,0);
  if(first.start!=short_ramp.crossed[0][0] || first.end!=lead.crossed[0][1] || first.next!=short_ramp.crossed[0][2])
    throw std::runtime_error("Changed the first lead interval");
}

void test_lift_path() {
  const double pitch=79*std::numbers::pi/180;
  const auto angles=oring::Arms::solve(.06,.06,pitch);
  State seat{};
  std::copy(angles.begin(),angles.end(),seat.begin());
  seat[0]=.02f;
  seat[5]=-.1f;
  seat[9]=.25f;
  std::array<Chunk,4> original{};
  for(int i=0;i<4;++i) {
    original[i].fill(seat);
    original[i][0][6]=.25f;
    if(i<3) original[i][6][2]+=.002f*i;
  }
  const std::string bytes(reinterpret_cast<const char*>(original.data()),sizeof original);
  std::istringstream in(bytes);
  auto plan=PreviewPlan::bounded("lift",&in,"--retention");
  for(const auto code:{"fixed","seat","picker","arms"}) {
    std::istringstream pair(bytes.substr(0,2*sizeof(State)));
    const auto offset=PreviewPlan::bounded(code,&pair,"--offset");
    if(offset.code!=code || !offset.offset_test() || !offset.start || !offset.replan_test ||
       (offset.fixed_speed>0)!=(std::string_view(code)=="fixed"))
      throw std::runtime_error("Changed alignment handoff");
  }
  append_lift(plan);
  if(!plan.lifting() || !plan.replan_test || plan.crossed.size()!=7 ||
     !std::equal(original.begin(),original.end(),plan.crossed.begin()))
    throw std::runtime_error("Lift changed seated prefix");
  test_receiver(original,plan);
  Sender sender;
  auto receiver=subscribe(sender);
  std::vector<Chunk> knots(2);
  for(int i=0;i<7;++i) {
    sender[i].set_value(plan.crossed[i]);
    const auto chunk=receiver[i].get();
    if(chunk!=plan.crossed[i]) throw std::runtime_error("Changed lift replay");
    // At each suffix refresh the three targets used as preview by the
    // preceding command must persist, including the fourth seating chunk.
    if(i>=4) for(int j=0;j<3;++j)
      if(knot(knots,4*i+j)!=chunk[j]) throw std::runtime_error("Changed lift splice");
    refresh(knots,4*i,chunk);
    if(i==4 || i==6) for(int j=0;j<6;++j) {
      const auto q=[&](int offset) { return knot(knots,4*i+offset)[j]; };
      const auto p=Blend(q(-2),q(-1),q(0),q(1),q(2),q(3)).at(0,1./30);
      if(p.position!=q(0) || p.velocity!=0 || p.acceleration!=0)
        throw std::runtime_error("Moving lift endpoint");
    }
  }
  for(int i=4;i<7;++i) for(int j=0;j<16;++j) {
    const auto& q=plan.crossed[i][j];
    const int k=i*4+j;
    if((q==seat)!=(k<=18) || (q==plan.crossed.back().back())!=(k>=22) ||
       (i>4 && j<12 && q!=plan.crossed[i-1][j+4]))
      throw std::runtime_error("Shifted lift or preview");
    const auto expected=oring::Arms::solve(.06,.06+lift_height(k),pitch);
    for(int a=0;a<14;++a) {
      if(a>=1 && a<=3 ? std::abs(q[a]-expected[a])>5e-7 : q[a]!=seat[a])
        throw std::runtime_error("Unexpected lift target");
    }
  }
  auto reject=[](std::string_view name,const std::string& data) {
    std::istringstream input(data);
    try { PreviewPlan::bounded(name,&input,"--retention"); }
    catch(const std::runtime_error&) { return; }
    throw std::runtime_error("Accepted invalid lift input");
  };
  reject("script",bytes);
  reject("lift",bytes.substr(1));
  reject("lift",bytes+"x");
  for(int k:{6,13}) {
    auto open=original;
    for(auto& q:open[3]) q[k]=.1f;
    reject("lift",std::string(reinterpret_cast<const char*>(open.data()),sizeof open));
  }
  original[3][6][1]+=.001f;
  reject("lift",std::string(reinterpret_cast<const char*>(original.data()),sizeof original));
}

void observe_drive(std::ostream& out,const mjModel* m,const mjData* d,int frame,double t) {
  out<<frame<<','<<t;
  for (std::string prefix:{"left_","right_"}) {
    const int tip=mj_name2id(m,mjOBJ_SITE,(prefix+"tool_tip").c_str());
    if(tip<0) throw std::runtime_error("Missing replay tool");
    for(int j=0;j<3;++j) out<<','<<d->site_xpos[3*tip+j];
    for(int j=1;j<=6;++j) {
      const int a=mj_name2id(m,mjOBJ_ACTUATOR,(prefix+"joint"+std::to_string(j)).c_str());
      if(a<0) throw std::runtime_error("Missing replay servo");
      out<<','<<d->ctrl[a];
    }
  }
  out<<'\n';
}

Result run(mjModel* m,mjData* d,Cameras* cam,const fs::path& frames,const std::string& plate,
           const std::string& task,int window,int seed,std::vector<Chunk>& tape,
           int nodes,int factor,bool shifted,bool first_command,const std::string& placement="nominal",
           const std::string& controller="hold",const std::string& model_label="",
           std::ostream* diagnostics=nullptr,
           std::ostream* margins=nullptr,SlideMode slide_mode=SlideMode::off,PathPlan paths={},
           const PreviewPlan& isolation={},bool grid=false,bool integrate=false,int matched_step=0,
           Sender* sender=nullptr,Receiver* receiver=nullptr) {
  const bool replay=task=="replay";
  const bool handoff=grid || isolation.frames==PreviewPlan::handoff_frames || isolation.replan_test;
  const bool mixed=slide_mode==SlideMode::mixed;
  const bool validation=task=="refined" && placement!="nominal";
  const auto caption=plate+"   "+placement+"   "+model_label;
  const bool preview=validation && controller=="primed";
  const bool smooth=preview || (replay && controller!="hold" && controller!="advance");
  const bool impact=task=="impact";
  const bool probe=impact || task=="guard_base" || task=="guard_half" || task=="guard_quarter" ||
                   task=="fine_start";
  const bool refined=replay || task=="refined" || task=="fine_start";
  const bool prefix=task=="guard_prefix" || task=="wide" || task=="protected";
  const bool protect=refined || task=="protected";
  const bool ring=task=="ring" || refined || task=="hold" || probe || prefix;
  const int length=(replay || validation)?replay_frames:(first_command || probe)?1:prefix?19:
                   task=="hold"?15:task=="mock"?45:ring?150:90;
  const int horizon=isolation.enabled()?isolation.frames:paths.frames?paths.frames:(mixed || grid)?window:length;
  mj_resetData(m,d);
  std::optional<Extraction> seal;
  std::optional<Block> block;
  if(ring) seal.emplace(m,d,plate,factor,nodes,shifted,placement,(replay || handoff) && factor>1);
  else block.emplace(m,d);
  if(margins) seal->initial_margins(d);
  std::optional<Impact> hit;
  if(impact) hit.emplace(m,factor);
  std::optional<ContactGrid> contacts;
  if(grid) contacts.emplace(m);
  std::optional<GuardTrace> guards;
  if(matched_step) guards.emplace(m,matched_step);
  std::optional<ImpulseTrace> impulses;
  if(integrate) {
    // Cutoffs are common original camera-grid ticks, strictly before
    // the earliest guard on each of the three reference trajectories.
    if(seed==1007) impulses.emplace(m,12800,12992);
    else if(seed==1008) impulses.emplace(m,6720,21332);
    else if(seed==2007) impulses.emplace(m,7040,7612);
    else throw std::runtime_error("Unknown impulse window");
  }
  const double dt=m->opt.timestep;
  const Clock clock=handoff?Clock::handoff(dt,factor):Clock{dt,refined?16:1,replay?factor:1};
  const int lift_start=clock.boundary(16),hold_start=clock.boundary(24);
  LoadIntervals loads;
  if(paths.frames && (paths.frames>length ||
     !paths.ends_in(clock.boundary(paths.frames-1),clock.boundary(paths.frames))))
    throw std::runtime_error("Script prefix does not end in the last guard frame");
  const int left=mj_name2id(m,mjOBJ_GEOM,"left_d405"),right=mj_name2id(m,mjOBJ_GEOM,"right_d405");
  if(left<0 || right<0) throw std::runtime_error("Missing camera collision geometry");
  double housing=2.;
  Joints drive(m,ring);
  drive.reset(d);
  const auto initial=drive.read(d);
  std::optional<SlideTrace> slides;
  if(slide_mode!=SlideMode::off) {
    slides.emplace(m,d);
    slides->sample(d,0,0,drive,seal->pad_loads,true);
  }
  std::ostringstream trace,row,views,path,lateral_margins;
  if(paths.enabled) path_header(path);
  views<<std::setprecision(validation?17:12)<<calibration_header;
  trace<<std::setprecision(17);
  row<<std::setprecision(17);
  std::string stop;
  int step=0,frame=0,bounds=0,slew=0;
  int blend_start=controller=="blend"?0:length;
  std::vector<Chunk> plan(preview?(length+15)/16:0);
  const auto& knots=preview?plan:tape;
  const bool live=preview && cam && !mixed && !isolation.cached() && !isolation.fixed_speed &&
                  isolation.crossed.empty();
  PreviewPlan suffix;
  std::unique_ptr<mjData,decltype(&mj_deleteData)> observation(live?mj_makeData(m):nullptr,mj_deleteData);
  if(live && !observation) throw std::runtime_error("Missing observation buffer");
  double moved[2]{},finger[2]{};
  for(;frame<horizon && stop.empty();++frame) {
    const int begin=clock.boundary(frame);
    const int last=clock.boundary(frame+1);
    if(step!=begin) throw std::runtime_error("Policy timing drift");
    m->opt.timestep=frame?dt:dt/clock.ratio;
    const bool refresh_now=preview && frame%window==0;
    const bool request_now=refresh_now && live && (!isolation.offset_test() || frame<PreviewPlan::handoff_frames);
    if(refresh_now) {
      if(request_now) {
        // The controller needs the previous solve's friction constraints.
        // Read the current pose on a copy so step1 cannot overwrite them.
        mj_copyData(observation.get(),m,d);
        mj_step1(m,observation.get());
        cam->capture(observation.get());
        tape.push_back(request(frame,drive.read(observation.get()),*cam));
        // Store the applied chunk before deriving any preview knots.
        // Replay consumes this same tape without querying the model again.
        isolation.apply(frame,tape.back(),tape.size()>1?&tape[tape.size()-2]:nullptr);
      } else if(receiver) {
        tape.push_back(receiver->at(frame/window).get());
      } else if(!isolation.crossed.empty()) {
        tape.push_back(isolation.crossed.at(frame/window));
      } else if(isolation.offset_test() && frame>=PreviewPlan::handoff_frames) {
        // Only the executed approach determines the lift. No new prediction
        // or plate position is available to this part of the controller.
        if(frame==PreviewPlan::handoff_frames) {
          suffix=isolation;
          suffix.crossed=tape;
          append_lift(suffix);
          check_lift(m,suffix);
        }
        tape.push_back(suffix.crossed.at(frame/window));
      } else if(isolation.fixed_speed) {
        tape.push_back(isolation.fixed_targets(frame,initial));
      }
      if(sender) sender->at(frame/window).set_value(tape.back());
      refresh(plan,frame,tape.at(frame/window));
    }
    std::vector<Blend> blends;
    if(smooth && controller=="primed" && blend_start==length && arm_hold(knots,frame))
      blend_start=frame;
    if(smooth && frame>=blend_start) {
      for(int j=0;j<14;++j) {
        // Clamp history at the hold to avoid carrying descent into lift.
        auto q=[&](int offset) {return knot(knots,std::max(blend_start,frame+offset))[j];};
        blends.emplace_back(q(-2),q(-1),q(0),q(1),q(2),q(3));
      }
    }
    const auto track=[&] {
      const auto s=segment(knots,frame);
      drive.track(d,s.previous,s.start,s.end,s.next,
                  double(step-begin)/(last-begin),clock.time(last)-clock.time(begin),
                  controller!="cubic",controller=="soft",blends.empty()?nullptr:&blends);
    };
    if(smooth) track();
    mj_step1(m,d);
    const auto state=drive.read(d);
    write_calibration(views,m,d,ring,frame);
    if(cam) {
      if(request_now) {
        auto images=cam->images;
        cam->capture(d);
        if(state!=drive.read(observation.get()) || images!=cam->images)
          throw std::runtime_error("Live tracker observation mismatch");
      } else cam->capture(d);
      if(isolation.offset_test() && !frame) {
        // Pair the raw, unannotated reset views before evaluating outcomes.
        std::ofstream initial_views(frames/"reset.rgb",std::ios::binary);
        for(const auto& image:cam->images)
          initial_views.write(reinterpret_cast<const char*>(image.data()),image.size());
        initial_views.close();
        if(!initial_views) throw std::runtime_error("Missing offset reset observations");
        if(isolation.lateral()) {
          const int id=mj_name2id(m,mjOBJ_BODY,"plate");
          if(id<=0) throw std::runtime_error("Missing calibration plate");
          if(m->body_pos[3*id]==0) cam->wrist_calibration(d,frames);
        }
      }
      const std::string label=validation?caption:replay?plate+"   "+controller+"   "+placement+
          (margins?"   "+std::to_string(1e6*dt)+" us":""):
          impact?plate+"   "+std::to_string(nodes)+(shifted?" shifted":" nodes")+
          "   "+std::to_string(1e6*dt)+" us":
          task+"   "+plate+"   seed "+std::to_string(seed)+"   window "+std::to_string(window);
      cam->save(frames/(std::to_string(frame)+".ppm"),label+
                "   "+std::to_string(frame)+" / "+std::to_string(horizon));
      if(!replay && !preview && frame%window==0) {
        auto chunk=request(frame,state,*cam);
        // Interface mode sends an echo through the same binary bridge.
        // The excitation is generated here, never by the model adapter.
        if(task=="mock" || task=="hold" || task.starts_with("demo_")) {
          int index=frame;
          for(auto& a:chunk) {
            if(a!=state) throw std::runtime_error("Incorrect state echo");
            if(task.starts_with("demo_")) {
              a=stock_target(task,initial,index++);
              continue;
            }
            a=initial;
            if(task=="mock") {
              a[0]+=.045f;
              a[7]-=.030f;
              a[6]=.30f;
              a[13]=.90f;
            }
          }
        }
        tape.push_back(chunk);
      }
    }
    const auto target=tape.at(frame/window)[frame%window];
    bool limited=false;
    for(;step<last && stop.empty();) {
      if(step!=begin) {
        if(smooth) track();
        mj_step1(m,d);
      }
      // Sample every 250 us or faster. This is an intervention in the
      // guarded comparison only. Keep the original collision shapes.
      if(step%(clock.subdivisions==32?80:40)==0 || step==begin) {
        const double distance=mj_geomDistance(m,d,left,right,2.,nullptr);
        if(!std::isfinite(distance)) throw std::runtime_error("Invalid housing distance");
        housing=std::min(housing,distance);
      }
      if(!smooth) {
        drive.command(d,replay && controller=="advance"?knot(tape,frame+1):target,m->opt.timestep);
      }
      if(diagnostics && step==begin) observe_drive(*diagnostics,m,d,frame,clock.time(step));
      limited|=drive.limited;
      if(ring) seal->prepare(d);
      mj_step2(m,d);
      if(ring) {
        seal->sample(d,clock.time(step));
        stop=seal->stop;
        if(protect && stop.empty() && housing<=.001) stop="camera_clearance";
      } else {
        block->sample(m,d);
        stop=block->stop;
      }
      for(const auto& w:d->warning) if(w.number) stop="invalid_warning";
      if(isolation.replan_test && stop.empty()) loads.sample(seal->pad_loads);
      if(isolation.lifting() && stop.empty() && step>=lift_start)
        seal->sample_lift(d,step,lift_start,hold_start);
      if(hit) hit->sample(m,d,step,!stop.empty() || step+1==last);
      if(contacts) {
        const int period=frame==0?64:4*factor;
        contacts->sample(d,*seal,step+1,clock.time(step),(step-begin)%period==0 || step+1==last);
      }
      if(impulses) impulses->sample(d,*seal,step+1,clock.time(step));
      if(guards) {
        const int period=frame==0?256:16*factor;
        guards->sample(d,*seal,drive,step+1,clock.time(step),(step-begin)%period==0 || step+1==last);
      }
      if(paths.enabled && (paths.record(frame,step,begin,last,!stop.empty(),clock.subdivisions) ||
                           isolation.record(step+1))) {
        path<<step+1<<','<<clock.time(step);
        seal->write_path(path,d);
        path<<'\n';
      }
      ++step;
      if(slides) {
        // 200 us through the paired prefix, then 1 ms. The first
        // interval runs at 16 times the nominal integration rate.
        const int period=frame==0?32*clock.ratio:frame<window?32:160;
        const bool record=step==1 || (step-begin)%period==0 || step==last || !stop.empty();
        slides->sample(d,step,clock.time(step),drive,seal->pad_loads,record);
      }
    }
    const auto after=drive.read(d);
    for(int i:{0,1}) {
      const int j=i*7;
      moved[i]=(i?-1:1)*(after[j]-initial[j]);
      finger[i]=(i?1:-1)*(after[j+6]-initial[j+6]);
    }
    bounds+=limited;
    slew+=drive.slewed;
    trace<<frame<<','<<clock.time(begin)<<','<<clock.time(step)<<','<<limited<<','<<drive.slewed;
    for(auto v:{state,target,drive.applied(),after})
      for(float x:v) trace<<','<<x;
    trace<<'\n';
  }
  if((grid || mixed || paths.frames || isolation.enabled()) && stop.empty()) stop="prefix";
  const std::string pair=ring?seal->stop_pair(d):"none";
  if(ring) {
    mj_fwdPosition(m,d);
    seal->finish(d);
    if(margins) seal->write_margins(*margins);
    // Read the guard history as executed. Enabling the outward test's
    // separate reset measurement would change the reference comparison.
    if(isolation.lateral()) seal->write_margins(lateral_margins);
    if((replay && seal->hits) || (validation && (seal->hits || !stop.empty()))) seal->deposited=false;
  }
  bool success=false;
  if(stop.empty()) {
    if(task=="hold") success=seal->hits==128 && !seal->engaged;
    else if(task=="mock") success=moved[0]>.015 && moved[1]>.01 && finger[0]>.2 && finger[1]>.1;
    else if(task=="ring" || task=="refined" || replay) success=!first_command && seal->deposited;
    else if(probe || prefix) success=false;  // a replay prefix cannot qualify
    else if(task=="reach" || task=="demo_reach") success=block->reached;
    else if(task=="block" || task=="demo_block") success=block->lift;
    else if(task=="both" || task=="demo_both") success=block->coordinated;
    else throw std::runtime_error("Unknown task");
    stop=success?"success":"horizon";
  }
  if(cam && (task=="ring" || refined || probe || prefix)) {
    // Freeze the terminal state for the viewer without advancing physics.
    cam->capture(d);
    const auto terminal=frames/(std::to_string(frame)+".ppm");
    if(first_command) {
      std::ostringstream label;
      label<<task<<" "<<plate<<"  seed "<<seed<<"  "<<stop<<"  "
           <<std::fixed<<std::setprecision(3)<<clock.time(step)*1000<<" ms";
      cam->save(terminal,label.str());
    } else {
      const auto label=validation?caption:replay?plate+"   "+controller:
          impact?plate+" "+std::to_string(nodes)+(shifted?" shifted":" nodes")+
          " "+std::to_string(1e6*dt)+" us":plate+"   seed "+std::to_string(seed)+"   window "+std::to_string(window);
      cam->save(terminal,label+"   "+stop+"   "+std::to_string(clock.time(step)*1000)+" ms");
    }
  }
  row<<task<<','<<frame<<','<<step<<','<<clock.time(step)<<','<<dt<<','<<stop<<','<<success<<','
     <<bounds<<','<<slew<<','<<moved[0]<<','<<moved[1]<<','<<finger[0]<<','<<finger[1]<<','
     <<(block?block->nearest:0)<<','<<(block?block->highest:0)<<','<<(block && block->touched)<<','
     <<(ring && seal->engaged)<<','<<(ring && seal->lifted)<<','<<(ring && seal->retained)<<','
     <<(ring && seal->captured)<<','<<(ring && seal->cleared)<<','<<(ring && seal->arrived)<<','
     <<(ring && seal->released)<<','<<(ring && seal->deposited)<<','<<(ring?seal->hits:0)<<','
     <<(ring?seal->peak_n:0)<<','<<(ring?seal->overlap:0)<<','<<(ring?seal->gap:0);
  return {trace.str(),row.str(),pair,hit?hit->summary():"",views.str(),housing,blend_start,
          slides?slides->trace():"",slides?slides->extrema(d,seal->stopped_slide):"",path.str(),
          (grid || isolation.enabled())?preview_stop(m,d,seal->stopped_slide):"",
          contacts?contacts->finish():std::pair<std::string,std::string>{},
          impulses?impulses->finish():"",guards?guards->finish():"",isolation.replan_test?loads.row(clock):"",
          isolation.lifting()?seal->lift_row(step,stop=="prefix" && step==clock.boundary(horizon),dt):"",
          lateral_margins.str()};
}

void save(const fs::path& dir,const Result& sample) {
  std::ofstream gap(dir/"camera_gap.txt");
  if(!(gap<<std::setprecision(17)<<sample.gap)) throw std::runtime_error("Camera clearance output");
  std::ofstream impact(dir/"impact.csv"),views(dir/"views.csv");
  if(!(impact<<sample.impact) || !(views<<sample.views)) throw std::runtime_error("Diagnostic output");
  std::ofstream trace(dir/"states.csv"),out(dir/"result.csv"),pair(dir/"pair.txt");
  if(!(trace<<sample.trace) || !(out<<sample.metrics<<'\n') || !(pair<<sample.pair))
    throw std::runtime_error("Policy output");
  if(!sample.slides.empty()) {
    std::ofstream slides(dir/"slides.csv"),extrema(dir/"extrema.csv");
    if(!(slides<<sample.slides) || !(extrema<<sample.extrema))
      throw std::runtime_error("Slide output");
  }
  if(!sample.paths.empty()) {
    std::ofstream paths(dir/"paths.csv");
    if(!(paths<<sample.paths)) throw std::runtime_error("Tool path output");
  }
  if(!sample.contacts.first.empty()) {
    std::ofstream contacts(dir/"contacts.csv"),events(dir/"events.csv");
    if(!(contacts<<sample.contacts.first) || !(events<<sample.contacts.second))
      throw std::runtime_error("Contact grid output");
  }
  if(!sample.impulse.empty()) {
    std::ofstream impulse(dir/"impulse.json");
    if(!(impulse<<sample.impulse)) throw std::runtime_error("Impulse output");
  }
  if(!sample.guards.empty()) {
    std::ofstream guards(dir/"guards.csv");
    if(!(guards<<sample.guards)) throw std::runtime_error("Guard output");
  }
  if(!sample.load.empty()) {
    std::ofstream load(dir/"load.csv");
    if(!(load<<sample.load)) throw std::runtime_error("Load interval output");
  }
  if(!sample.lift.empty()) {
    std::ofstream lift(dir/"lift.csv");
    if(!(lift<<sample.lift)) throw std::runtime_error("Lift retention output");
  }
  if(!sample.lateral_margins.empty()) {
    std::ofstream margins(dir/"margin.csv");
    if(!(margins<<sample.lateral_margins)) throw std::runtime_error("Lateral margin output");
  }
}

void save_preview(const fs::path& dir,const std::vector<Chunk>& tape,const Result& sample) {
  std::ofstream targets(dir/"targets.bin",std::ios::binary),stopped(dir/"slide_stop.txt");
  if(!targets.write(reinterpret_cast<const char*>(tape.data()),sizeof(Chunk)*tape.size()) ||
     !(stopped<<sample.slide_stop))
    throw std::runtime_error("Preview diagnostic output");
}

// Recover the applied chunk once from the paired source tapes. All mesh and
// timestep comparisons can then use those same bytes without another inference.
Chunk contact_targets(std::istream& in,bool mix) {
  if(mix) return PreviewPlan::parse("001",std::nullopt).targets(in);
  const auto chunk=read_chunk(in);
  if(in.peek()!=std::char_traits<char>::eof() || !in.eof() || in.bad())
    throw std::runtime_error("Unexpected contact replay data");
  return chunk;
}

void test_contact_targets() {
  Chunk script{},learned{};
  for(auto& q:learned) q.fill(1);
  std::string raw(reinterpret_cast<const char*>(&script),sizeof script);
  raw.append(reinterpret_cast<const char*>(&learned),sizeof learned);
  std::istringstream pair(raw);
  const auto targets=contact_targets(pair,true);
  std::istringstream applied(std::string(reinterpret_cast<const char*>(&targets),sizeof targets));
  if(targets[0][0]!=0 || targets[1][7]!=0 || targets[0][6]!=1 || targets[2]!=learned[2] ||
     contact_targets(applied,false)!=targets)
    throw std::runtime_error("Changed applied contact targets");
  std::istringstream extra(raw);
  try { contact_targets(extra,false); }
  catch(const std::runtime_error&) { return; }
  throw std::runtime_error("Accepted multiple contact chunks");
}
}

int main(int argc,char** argv) try {
  if(argc==2 && std::string_view(argv[1])=="--test") {
    oring::variation::test_plate_offset();
    test_clock();
    test_load_intervals();
    test_lift_retention();
    test_lift_path();
    test_lateral();
    test_contact_grid();
    test_guard_targets();
    test_guard_trace();
    test_impulse();
    test_floor_response();
    test_contact_targets();
    test_validation();
    test_early_stop();
    test_paths();
    test_preview();
    test_slide_targets();
    test_targets(); test_policy(); test_score(); test_calibration(); return 0;
  }
  const bool outward=(argc==8 || argc==9) && std::string_view(argv[4])=="--outward";
  const bool impulses=argc==11 && std::string_view(argv[4])=="--impulse";
  const bool guards=argc==12 && std::string_view(argv[4])=="--handoff-guards";
  const bool grid=guards || impulses || ((argc==10 || argc==11) && std::string_view(argv[4])=="--contact-grid");
  const bool replay=argc>=7 && argc<=9 && std::string_view(argv[4])=="--replay";
  const bool script=argc==13 && std::string_view(argv[8])=="--paths-script";
  const bool mask=(argc==11 || argc==12) && std::string_view(argv[8])=="--preview";
  const bool offset=argc==13 && std::string_view(argv[8])=="--offset";
  const bool isolate=argc>8 && std::string_view(argv[8])=="--isolate";
  const bool receiver_test=argc>8 && std::string_view(argv[8])=="--receiver";
  if(receiver_test && argc!=12) throw std::runtime_error("Expected paired receiver tapes");
  const auto variant=(argc==11 || argc==12 || offset || isolate)?std::string_view(argv[8]):std::string_view{};
  const bool fixed=variant=="--fixed-speed",cross=variant=="--cross",measured=variant=="--measured";
  const bool retention=variant=="--retention" || receiver_test;
  const bool bounded=fixed || cross || measured || retention || offset || isolate ||
                     variant=="--bounded" || variant=="--replan" || variant=="--replan-full" || variant=="--steer";
  if(isolate && (argc!=13 || std::string_view(argv[4])!="B" || std::string_view(argv[7])!="2007" ||
                 std::string_view(argv[9])!="valid1" || std::string_view(argv[5])!="refined" ||
                 std::string_view(argv[6])!="4" ||
                 (std::string_view(argv[12])!="16" && std::string_view(argv[12])!="32")))
    throw std::runtime_error("Expected B1 and 16 or 32 subdivisions");
  const int handoff=isolate?std::stoi(argv[12]):bounded?16:variant=="--handoff-fine"?4:variant=="--handoff"?1:0;
  if(argc!=3 && !replay && argc!=8 && argc!=9 && argc!=11 && !script && !mask && !handoff && !grid)
    throw std::runtime_error("Invalid policy arguments");
  const std::string_view shift=offset?argv[12]:isolate?"25":receiver_test?"-25":"0";
  if(shift!="-25" && shift!="0" && shift!="25") throw std::runtime_error("Invalid plate offset");
  const int plate_um=shift=="0"?0:shift=="25"?25:-25;
  auto model=oring::variation::load(argv[1],replay?argv[6]:"",plate_um);
  auto* m=model.get();
  // Only saved or model-free seating commands use the denser fixture.
  const bool dense=fixed?std::string_view(argv[10])=="dense":
                   variant=="--replan-full" && std::string_view(argv[10])=="seat" &&
                   m->nflex==1 && m->flex_vertnum[0]==144;
  if((fixed || cross || measured || retention || offset || isolate) &&
     (m->nflex!=1 || m->flex_vertnum[0]!=(dense?144:96)))
    throw std::runtime_error("Unexpected seating mesh");
  std::unique_ptr<mjData,decltype(&mj_deleteData)> d(mj_makeData(m),mj_deleteData);
  if(!d) throw std::runtime_error("Missing policy state");
  if(argc==3) {
    const std::string_view mode=argv[2];
    if(mode!="--heights" && mode!="--poses") throw std::runtime_error("Unknown calibration mode");
    recorded(m,d.get(),mode=="--poses");
    return 0;
  }
  if(grid) {
    // oring_policy scene output plate --contact-grid placement seed nodes factor phase [001]
    const std::string plate=argv[3],placement=argv[5],phase=argv[9];
    if(!validation_case(plate,"refined","4",argv[6],placement,"adapted") ||
       (phase!="aligned" && phase!="half") || (!impulses && argc==11 && std::string_view(argv[10])!="001"))
      throw std::runtime_error("Invalid contact replay");
    auto choice=[](std::string_view arg,std::initializer_list<int> allowed) {
      for(int n:allowed) if(arg==std::to_string(n)) return n;
      throw std::runtime_error("Unexpected contact grid");
    };
    const int seed=std::stoi(argv[6]),nodes=choice(argv[7],{96,144,192}),factor=choice(argv[8],{1,2,4,8,16});
    if(impulses) {
      if(factor<8 || seed==2008) throw std::runtime_error("Unexpected impulse case");
      if(std::string_view(argv[10])=="progressive") progressive_floor(m,6.25e-6/factor);
      else configure_floor(m,choice(argv[10],{300,75,26,13}),6.25e-6/factor);
    }
    int matched=0;
    if(guards) {
      matched=std::stoi(argv[11]);
      if(factor<8 || seed==2008 || std::to_string(matched)!=argv[11] ||
         matched<1 || matched>Clock::handoff(6.25e-6/factor,factor).boundary(4))
        throw std::runtime_error("Invalid guard reference");
      progressive_floor(m,6.25e-6/factor);
    }
    std::vector<Chunk> tape{guards?guard_targets(std::cin,argv[10]):contact_targets(std::cin,!impulses && argc==11)};
    auto execute=[&] {
      return run(m,d.get(),nullptr,{},plate,"refined",4,seed,tape,nodes,factor,phase=="half",
                 false,placement,"primed","",nullptr,nullptr,SlideMode::off,{},{},true,impulses,matched);
    };
    const auto sample=execute();
    m->opt.timestep=6.25e-6;
    if(sample!=execute()) throw std::runtime_error("Contact replay mismatch");
    save_preview(argv[2],tape,sample);
    save(argv[2],sample);
    return 0;
  }
  if(replay || outward) {
    // oring_policy scene output plate --replay actions.bin placement [controller [frames]]
    // oring_policy scene output plate --outward actions.bin placement factor [frames]
    const std::string plate=argv[3],placement=argv[6];
    const std::string control=outward?"primed":argc>=8?argv[7]:"hold";
    if(control!="hold" && control!="advance" && control!="cubic" && control!="soft" &&
       control!="firm" && control!="blend" && control!="primed")
      throw std::runtime_error("Unknown replay controller");
    if(plate!="A" && plate!="B") throw std::runtime_error("Unexpected replay plate");
    int factor=1;
    if(outward) {
      const std::string_view level=argv[7];
      if(!oring::capture::outward(placement) || (level!="1" && level!="2" && level!="4"))
        throw std::runtime_error("Invalid outward replay");
      factor=level.front()-'0';
    } else if(!oring::capture::pilot(placement) &&
              !oring::deposit::cases("deposit").contains({placement,96,oring::capture::report_step}))
      throw std::runtime_error("Unexpected replay fixture");
    std::ifstream actions(argv[5],std::ios::binary);
    auto tape=read_targets(actions);
    std::unique_ptr<Cameras> cam;
    fs::path frames;
    if(argc==9) {
      frames=argv[8];
      if(!fs::create_directory(frames)) throw std::runtime_error("Expected new frames directory");
      cam=std::make_unique<Cameras>(m);
    }
    std::ofstream diagnostics,margins;
    if(outward) {
      margins.exceptions(std::ios::failbit|std::ios::badbit);
      margins.open(fs::path(argv[2])/"margin.csv");
    }
    if(argc>=8) {
      diagnostics.exceptions(std::ios::failbit|std::ios::badbit);
      diagnostics.open(fs::path(argv[2])/"drive.csv");
      diagnostics<<std::setprecision(17);
    }
    save(argv[2],run(m,d.get(),cam.get(),frames,plate,"replay",16,0,tape,96,factor,false,false,
                     placement,control,"",argc>=8?&diagnostics:nullptr,outward?&margins:nullptr));
    if(outward) margins.close();
    return 0;
  }
  const std::string plate=argv[4],task=argv[5];
  const int window=std::stoi(argv[6]),seed=std::stoi(argv[7]);
  // oring_policy scene output frames plate refined 4 seed --validation mode label
  // oring_policy scene output frames plate refined 4 seed --slides-live mode adapted
  // oring_policy scene output frames plate refined 4 seed --slides mode mask
  // oring_policy scene output frames plate refined 4 seed --paths-live mode adapted
  // oring_policy scene output frames plate refined 4 seed --paths-script mode frames stop1 stop2
  // oring_policy scene output frames plate refined 4 seed --preview mode mask
  // oring_policy scene output frames plate refined 4 seed --preview mode script stop1,stop2,...
  // oring_policy scene output frames plate refined 4 seed --handoff mode 001 script.bin
  // oring_policy scene output frames plate refined 4 seed --handoff mode 111
  // oring_policy scene output frames plate refined 4 seed --handoff mode script stop1,stop2,...
  // --handoff-fine accepts the same arguments and refines frames 1 through 15.
  // oring_policy scene output frames plate refined 4 seed --bounded mode tangent|original prefix.bin
  // oring_policy scene output frames plate refined 4 seed --bounded mode script
  // oring_policy scene output frames plate refined 4 seed --replan mode tangent|fresh|carry|raw|axis|tube prefix.bin
  // oring_policy scene output frames plate refined 4 seed --replan-full mode axis|edge|cap|joint|reach|seat prefix.bin
  // oring_policy scene output frames plate refined 4 seed --steer mode axis|tube|reach|seat prefix.bin
  // oring_policy scene output frames plate refined 4 seed --steer mode script
  // oring_policy scene output frames plate refined 4 seed --fixed-speed mode slow|fixed|fast|dense prefix.bin
  // oring_policy scene output frames plate refined 4 seed --measured mode measured pairs.bin
  // oring_policy scene output frames plate refined 4 seed --cross mode base|arms|clips|both tapes.bin
  // oring_policy scene output frames plate refined 4 seed --retention mode lift prefix.bin
  // oring_policy scene output frames plate refined 4 seed --offset mode fixed|seat|picker|arms|lateral|early|short|lead pair.bin -25|0|25
  // oring_policy scene output frames B refined 4 2007 --isolate valid1 variant tapes.bin 16|32
  // oring_policy scene output frames plate refined 4 seed --receiver mode fixed|arms|clip|recorded pair.bin
  const auto counts=argc==12?std::optional<std::string_view>(argv[11]):std::nullopt;
  PreviewPlan isolation;
  if(bounded) {
    if(seed==2008) throw std::runtime_error("Unexpected handoff start");
    std::ifstream input;
    if(argc>=12) input.open(argv[11],std::ios::binary);
    isolation=isolate?PreviewPlan::isolate(argv[10],input,handoff):
                      PreviewPlan::bounded(argv[10],argc>=12?&input:nullptr,variant);
    if(retention) {
      append_lift(isolation);
      check_lift(m,isolation);
    }
    progressive_floor(m,6.25e-6/handoff);
  } else if(handoff && argc==12 && std::string_view(argv[10])=="001") {
    std::ifstream input(argv[11],std::ios::binary);
    isolation=PreviewPlan::handoff(input);
  } else if(mask || handoff) isolation=PreviewPlan::parse(argv[10],counts,handoff);
  const bool mixed=argc==11 && std::string_view(argv[8])=="--slides";
  const bool live=argc==11 && std::string_view(argv[8])=="--slides-live";
  const bool learned=argc==11 && std::string_view(argv[8])=="--paths-live";
  const auto paths=script?PathPlan::script(argv[10],argv[11],argv[12]):PathPlan{learned || isolation.enabled()};
  const auto slides=mixed?SlideMode::mixed:live?SlideMode::live:SlideMode::off;
  const bool preview=paths.enabled || mixed || live || (argc==11 && std::string_view(argv[8])=="--validation-primed");
  const bool validation=preview || (argc==11 && std::string_view(argv[8])=="--validation");
  const std::string control=preview?"primed":"hold";
  const bool impact=argc==11 && !validation;
  const std::string placement=validation?argv[9]:"nominal",label=script?"script":validation?argv[10]:"";
  std::vector<Chunk> tape;
  if(validation) {
    if(!validation_case(plate,task,argv[6],argv[7],placement,mixed || script || isolation.enabled()?"adapted":label) ||
       ((live || learned) && label!="adapted") ||
       !fs::is_directory(argv[3]) || !fs::is_empty(argv[3]))
      throw std::runtime_error("Unexpected validation request");
    if(mixed) tape.push_back(slide_targets(std::cin,label));
    if(isolation.cached()) tape.push_back(isolation.targets(std::cin));
    const oring::capture::Trial trial{plate,"deposit",placement,dense?144:96,oring::capture::report_step};
    oring::collection::scene(m,trial,argv[2],argv[7]);
    if(offset || isolate || receiver_test) {
      const int floor=mj_name2id(m,mjOBJ_GEOM,"groove_floor");
      if(floor<0) throw std::runtime_error("Missing groove floor");
      const double dx=m->body_pos[3*m->geom_bodyid[floor]]*1e6;
      std::ofstream measured_shift(fs::path(argv[2])/"plate_um.txt");
      if(!(std::abs(dx-plate_um)<1e-8) || !(measured_shift<<std::setprecision(17)<<dx))
        throw std::runtime_error("Incorrect compiled displacement");
    }
    if(offset && isolation.lateral()) {
      plan_lateral(isolation);
      check_lateral(m,isolation,argv[2]);
      check_lift(m,isolation);
    }
  }
  const bool first_command=argc==9;
  if(first_command && (std::string_view(argv[8])!="--first-command" || (task!="ring" && task!="refined")))
    throw std::runtime_error("Invalid first command diagnostic");
  if((plate!="A" && plate!="B") || (window!=16 && window!=4) || seed<0 ||
     impact!=(task=="impact") || task=="replay") throw std::runtime_error("Invalid policy run");
  const int nodes=impact?std::stoi(argv[8]):dense?144:96;
  const int factor=handoff?handoff:impact?std::stoi(argv[9]):task=="guard_half"?2:task=="guard_quarter"?4:1;
  const bool shifted=impact && std::string_view(argv[10])=="half";
  if(factor<1 || factor>64 || (factor&(factor-1))) throw std::runtime_error("Invalid substeps");
  if(task=="wide" || task=="protected") {
    const int id=mj_name2id(m,mjOBJ_CAMERA,"right_wrist_cam");
    if(id<0 || m->cam_sensorsize[2*id+1]<=0) throw std::runtime_error("Uncalibrated lens");
    for(int j:{0,1}) m->cam_intrinsic[4*id+j]*=.75f;
  }
  Cameras cam(m);
  // Destroy the sender before joining the worker, including during stack
  // unwinding. A replay that tries to pass a live stop gets a broken promise.
  std::future<Result> parallel;
  std::optional<Sender> sender;
  if(bounded) {
    std::unique_ptr<mjModel,decltype(&mj_deleteModel)> copy(mj_copyModel(nullptr,m),mj_deleteModel);
    if(!copy) throw std::runtime_error("Missing replay model");
    parallel=std::async(std::launch::async,[&,model=std::move(copy),receiver=subscribe(sender.emplace())]() mutable {
      std::unique_ptr<mjData,decltype(&mj_deleteData)> state(mj_makeData(model.get()),mj_deleteData);
      if(!state) throw std::runtime_error("Missing replay state");
      std::vector<Chunk> actions;
      return run(model.get(),state.get(),nullptr,{},plate,task,window,seed,actions,nodes,factor,shifted,
                 first_command,placement,control,label,nullptr,nullptr,slides,paths,isolation,false,false,0,
                 nullptr,&receiver);
    });
  }
  auto sample=run(m,d.get(),&cam,argv[3],plate,task,window,seed,tape,nodes,factor,shifted,
                  first_command,placement,control,label,nullptr,nullptr,slides,paths,isolation,false,false,0,
                  sender?&*sender:nullptr);
  sender.reset();
  // Restore the nominal integration step before constructing the replay.
  if(task=="refined" || task=="fine_start") m->opt.timestep=6.25e-6;
  const auto repeated=bounded?parallel.get():
    run(m,d.get(),nullptr,argv[3],plate,task,window,seed,tape,nodes,factor,shifted,
        first_command,placement,control,label,nullptr,nullptr,slides,paths,isolation);
  if(sample!=repeated) throw std::runtime_error("Policy replay mismatch");
  if(isolation.enabled()) {
    const auto chunks=std::size_t((isolation.frames+window-1)/window);
    if(tape.empty() || tape.size()>chunks || (mask && sample.blend_start!=replay_frames))
      throw std::runtime_error("Unexpected preview horizon or blend");
    save_preview(argv[2],tape,sample);
  }
  if(preview) {
    std::ofstream blend(fs::path(argv[2])/"blend.txt");
    if(!(blend<<sample.blend_start)) throw std::runtime_error("Missing blend time");
  }
  save(argv[2],sample);
  return 0;
} catch(const std::exception& e) {
  std::cerr<<e.what()<<'\n';
  return 1;
}
