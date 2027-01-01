#pragma once
#include "../physics/policy.h"
#include "../robotics/policy.h"
#include "slides.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <iomanip>
#include <map>
#include <sstream>

namespace oring::policy {

// The initial two knots set each arm's stride for the whole handoff.
// Recomputing it on a later preview would compound earlier corrections.
inline void limit_strides(Chunk& targets,bool tangent,const Chunk& initial,const State* boundary=nullptr) {
  using Vector=std::array<double,6>;
  auto norm=[](const Vector& x) {
    double sum=0;
    for(double v:x) sum+=v*v;
    return std::sqrt(sum);
  };
  for(int arm:{0,7}) {
    Vector stride;
    for(int j=0;j<6;++j) stride[j]=double(initial[1][arm+j])-initial[0][arm+j];
    const double radius=norm(stride)*(tangent?.5:1.);
    // Without carry, redecide knots 0 and 1 from the last executed knot.
    for(int i=boundary?0:2;i<16;++i) {
      const auto& prev=i?targets[i-1]:*boundary;
      auto& next=targets[i];
      if(radius==0) {
        std::copy_n(prev.begin()+arm,6,next.begin()+arm);
        continue;
      }
      Vector center,delta;
      for(int j=0;j<6;++j) {
        center[j]=prev[arm+j]+(tangent?stride[j]:0.);
        delta[j]=next[arm+j]-center[j];
      }
      const double length=norm(delta);
      if(length<=radius) continue;
      const double scale=radius/length;
      for(int j=0;j<6;++j) next[arm+j]=static_cast<float>(center[j]+delta[j]*scale);
    }
  }
}

inline void limit_strides(Chunk& targets,bool tangent) {
  limit_strides(targets,tangent,targets);
}

// The first two commanded poses define a line per arm. Use absolute knot
// numbers so neither the origin nor the stride moves at a replan.
inline void steer_arms(Chunk& targets,const Chunk& initial,int frame,bool axis) {
  using Vector=std::array<double,6>;
  auto dot=[](const Vector& a,const Vector& b) {
    double sum=0;
    for(int j=0;j<6;++j) sum+=a[j]*b[j];
    return sum;
  };
  for(int arm:{0,7}) {
    Vector stride;
    for(int j=0;j<6;++j) stride[j]=double(initial[1][arm+j])-initial[0][arm+j];
    const double squared=dot(stride,stride);
    auto project=[&](Vector& point,const Vector& center,double radius) {
      Vector delta;
      for(int j=0;j<6;++j) delta[j]=point[j]-center[j];
      const double length=std::sqrt(dot(delta,delta));
      if(length<=radius) return;
      const double scale=radius/length;
      for(int j=0;j<6;++j) point[j]=center[j]+scale*delta[j];
    };
    for(int i=2;i<16;++i) {
      const auto& prev=targets[i-1];
      auto& next=targets[i];
      if(squared==0) {
        std::copy_n(prev.begin()+arm,6,next.begin()+arm);
        continue;
      }
      Vector candidate;
      if(axis) {
        Vector step;
        for(int j=0;j<6;++j) step[j]=double(next[arm+j])-prev[arm+j];
        const double speed=std::clamp(dot(step,stride)/squared,.9,1.1);
        for(int j=0;j<6;++j) candidate[j]=prev[arm+j]+speed*stride[j];
      } else {
        Vector advance,line;
        for(int j=0;j<6;++j) {
          candidate[j]=next[arm+j];
          advance[j]=prev[arm+j]+stride[j];
          line[j]=initial[0][arm+j]+(frame+i)*stride[j];
        }
        // Limit each correction, then bound its accumulated displacement.
        project(candidate,advance,.5*std::sqrt(squared));
        project(candidate,line,.125*std::sqrt(squared));
      }
      for(int j=0;j<6;++j) next[arm+j]=static_cast<float>(candidate[j]);
    }
  }
}

inline constexpr double seat_depth=17.73;  // initial joint-space strides

// Signed distance along the initial joint-space direction, in strides.
inline double seat_progress(const State& q,const Chunk& initial,int arm) {
  double along=0,squared=0;
  for(int j=arm;j<arm+6;++j) {
    const double stride=double(initial[1][j])-initial[0][j];
    along+=(double(q[j])-initial[0][j])*stride;
    squared+=stride*stride;
  }
  return squared?along/squared:0.;
}

// The first two arm knots are already committed. Project subsequent knots
// onto the same axis until seating, then repeat the exact terminal pose.
inline void seat_arms(Chunk& targets,const Chunk& initial,int frame,const Chunk* previous,bool grip) {
  if(frame<0 || frame%4 || (frame && !previous)) throw std::runtime_error("Missing seating history");
  for(int arm:{0,7}) {
    std::array<double,6> stride;
    std::array<float,6> goal;
    double squared=0;
    for(int j=0;j<6;++j) {
      stride[j]=double(initial[1][arm+j])-initial[0][arm+j];
      squared+=stride[j]*stride[j];
      goal[j]=static_cast<float>(initial[0][arm+j]+seat_depth*stride[j]);
    }
    auto seated=[&](const State& q) {
      return squared>0 && std::equal(goal.begin(),goal.end(),q.begin()+arm);
    };
    for(int i=2;i<16;++i) {
      const auto& prev=targets[i-1];
      auto& next=targets[i];
      if(!squared || seated(prev)) {
        std::copy(goal.begin(),goal.end(),next.begin()+arm);
        continue;
      }
      double along=0;
      for(int j=0;j<6;++j) along+=(double(next[arm+j])-prev[arm+j])*stride[j];
      const double speed=std::clamp(along/squared,1.70,1.85);
      const double position=std::min(seat_depth,seat_progress(prev,initial,arm)+speed);
      for(int j=0;j<6;++j) next[arm+j]=static_cast<float>(initial[0][arm+j]+position*stride[j]);
    }
    if(!grip) continue;
    // Read the last two executed knots across a replan, never the discarded
    // clip preview. Keep the seat knot open and close over two intervals.
    auto history=[&](int i)->const State& { return i<0?(*previous)[4+i]:targets[i]; };
    const int clip=arm+6;
    for(int i=0;i<16;++i) {
      auto& request=targets[i][clip];
      if(frame+i>=2 && seated(history(i-1))) {
        request=seated(history(i-2))?0.f:.5f*history(i-1)[clip];
        continue;
      }
      const double u=std::clamp(seat_progress(targets[i],initial,arm)/2.5,0.,1.);
      const double lower=260*u*u*(3-2*u)/380;
      request=static_cast<float>(std::clamp(double(request),lower,280./380));
    }
  }
}

inline void test_seat_arms() {
  Chunk initial{},previous{};
  initial[1][0]=1;
  initial[1][7]=-2;
  for(int frame:{0,4,8,12}) {
    Chunk grip{};
    for(auto& q:grip) {
      q[0]=q[7]=100;
      q[1]=q[8]=5;
      q[6]=frame==12?1.f:.1f;
      q[13]=frame==12?0.f:1.f;
    }
    for(int i=0;i<2;++i) for(int arm:{0,7}) {
      const auto& q=frame?previous[4+i]:initial[i];
      std::copy_n(q.begin()+arm,6,grip[i].begin()+arm);
    }
    const auto raw=grip;
    auto arms=grip;
    const auto* last=frame?&previous:nullptr;
    seat_arms(arms,initial,frame,last,false);
    seat_arms(grip,initial,frame,last,true);
    for(int i=0;i<16;++i) {
      const int k=frame+i;
      const double left=k?std::min(17.73,1+1.85*(k-1)):0;
      const double right=k?std::min(17.73,1+1.70*(k-1)):0;
      if(std::abs(grip[i][0]-left)>1e-5 || std::abs(grip[i][7]+2*right)>1e-5 ||
         grip[i][1]!=0 || grip[i][8]!=0 || (k>=11 && (grip[i][0]!=17.73f || grip[i][7]!=-35.46f)))
        throw std::runtime_error("Changed seating axis or depth");
      for(int j=0;j<14;++j)
        if(arms[i][j]!=(j%7==6?raw[i][j]:grip[i][j]))
          throw std::runtime_error("Coupled seating and clip controls");
      const double scale=k<12?1.:k==12?.5:0.;
      const double opening=k==0?.1:k==1?260*.352/380:260./380;
      if(std::abs(grip[i][6]-opening*scale)>1e-7 || std::abs(grip[i][13]-280./380*scale)>1e-7)
        throw std::runtime_error("Changed seated clip history");
    }
    previous=grip;
  }
  initial[1][7]=0;
  auto targets=initial;
  targets[2][0]=2.75f;
  targets[2][7]=1;
  seat_arms(targets,initial,0,nullptr,true);
  if(targets[2][0]!=2.75f || targets[2][7]!=0 || targets[15][13]!=0)
    throw std::runtime_error("Lost model speed or moved stationary arm");
}

// Apply the correction before the tracker sees any preview.
inline Chunk guard_targets(std::istream& in,std::string_view code) {
  if(code=="111" || code=="011" || code=="100" || code=="000")
    return slide_targets(in,code);
  // A separate reference control uses the archived left arm only.
  if(code=="left") {
    const auto script=read_chunk(in);
    auto targets=read_chunk(in);
    if(in.peek()!=std::char_traits<char>::eof() || !in.eof() || in.bad())
      throw std::runtime_error("Unexpected handoff data");
    for(int i=2;i<16;++i) std::copy_n(script[i].begin(),6,targets[i].begin());
    return targets;
  }
  if(code=="stride" || code=="tangent") {
    // The recording already contains the two scripted arm targets.
    // Reject a second tape so the limiter cannot see any later script.
    auto targets=read_chunk(in);
    if(in.peek()!=std::char_traits<char>::eof() || !in.eof() || in.bad())
      throw std::runtime_error("Unexpected extra prediction");
    limit_strides(targets,code=="tangent");
    return targets;
  }
  const int divisor=code=="half"?2:code=="quarter"?4:code=="eighth"?8:code=="sixteenth"?16:0;
  if(!divisor) throw std::runtime_error("Unknown handoff correction");
  auto targets=slide_targets(in,"111");
  for(int i=2;i<16;++i) for(int j=0;j<6;++j) {
    const double anchor=targets[1][j];
    targets[i][j]=static_cast<float>(anchor+(double(targets[i][j])-anchor)/divisor);
  }
  return targets;
}

struct GuardSample {
  struct Slide {
    double q=0,v=0,low=0,high=0,ctrl=0,force=0,bend=0;
  };
  int step=0;
  double t=0,end=0,ref=0;
  Slide inner,outer;
  double tip=0,heel=0,peak=0;
  Margin bound;
  std::array<double,3> terminal{},heel_center{};
  double inner_start=0,inner_speed=0;
};

// Retain the first solve attaining each extremum, including the separate
// contributors to the clearance bound. These can precede the stop by many
// solves, and a short contact may fall entirely between regular samples.
struct GuardHistory {
  GuardSample last,first_tip,first_heel,tip,heel,inner_low,inner_high,outer_low,outer_high,
              inner_bend,outer_bend,tip_min,shaft_min,margin_min;
  std::map<int,GuardSample> rows;

  void remember(const GuardSample& s,bool regular,int matched) {
    if(s.step!=last.step+1) throw std::runtime_error("Missing handoff solve");
    if(regular || s.step==1 || s.step==matched) rows.emplace(s.step,s);
    if(!first_tip.step && s.tip>0) first_tip=s;
    if(!first_heel.step && s.heel>0) first_heel=s;
    if(s.tip>tip.tip) tip=s;
    if(s.heel>heel.heel) heel=s;
    if(!last.step || s.inner.q<inner_low.inner.q) inner_low=s;
    if(!last.step || s.inner.q>inner_high.inner.q) inner_high=s;
    if(!last.step || s.outer.q<outer_low.outer.q) outer_low=s;
    if(!last.step || s.outer.q>outer_high.outer.q) outer_high=s;
    if(s.inner.bend>inner_bend.inner.bend) inner_bend=s;
    if(s.outer.bend>outer_bend.outer.bend) outer_bend=s;
    if(!last.step || s.bound.tip<tip_min.bound.tip) tip_min=s;
    if(!last.step || s.bound.shaft<shaft_min.bound.shaft) shaft_min=s;
    if(!last.step || s.bound.value<margin_min.bound.value) margin_min=s;
    last=s;
  }

  std::string finish() {
    if(!last.step) throw std::runtime_error("Missing handoff trace");
    for(const auto* s:{&last,&first_tip,&first_heel,&tip,&heel,&inner_low,&inner_high,
                       &outer_low,&outer_high,&inner_bend,&outer_bend,&tip_min,&shaft_min,&margin_min})
      if(s->step) rows.emplace(s->step,*s);
    std::ostringstream out;
    out<<std::setprecision(17)
       <<"step,t_s,end_s,left_ref,inner_m,inner_m_s,inner_low_m,inner_high_m,inner_ctrl_n,inner_n,"
         "outer_m,outer_m_s,outer_low_m,outer_high_m,outer_ctrl_n,outer_n,tip_n,heel_n,"
         "inner_bend_m,outer_bend_m,peak_bend_m,tip_m,shaft_m,allowance_m,margin_m,"
         "tip_x_m,tip_y_m,tip_z_m,heel_x_m,heel_y_m,heel_z_m,inner_start_m,inner_start_m_s\n";
    for(const auto& [step,s]:rows) {
      out<<step<<','<<s.t<<','<<s.end<<','<<s.ref;
      for(const auto* a:{&s.inner,&s.outer})
        out<<','<<a->q<<','<<a->v<<','<<a->low<<','<<a->high<<','<<a->ctrl<<','<<a->force;
      out<<','<<s.tip<<','<<s.heel<<','<<s.inner.bend<<','<<s.outer.bend<<','<<s.peak
         <<','<<s.bound.tip<<','<<s.bound.shaft<<','<<s.bound.allowance<<','<<s.bound.value;
      for(double x:s.terminal) out<<','<<x;
      for(double x:s.heel_center) out<<','<<x;
      out<<','<<s.inner_start<<','<<s.inner_speed<<'\n';
    }
    return out.str();
  }
};

class GuardTrace {
  struct Axis {
    int joint,motor;
    Axis(const mjModel* m,const std::string& name)
        : joint(mj_name2id(m,mjOBJ_JOINT,name.c_str())),
          motor(mj_name2id(m,mjOBJ_ACTUATOR,(name+"_open").c_str())) {
      if(joint<0 || motor<0 || !m->jnt_limited[joint] || m->actuator_trnid[2*motor]!=joint ||
         m->actuator_trntype[motor]!=mjTRN_JOINT || m->actuator_gear[6*motor]!=1)
        throw std::runtime_error("Missing bounded handoff slide");
    }
    GuardSample::Slide read(const mjModel* m,const mjData* d,double bend) const {
      return {d->qpos[m->jnt_qposadr[joint]],d->qvel[m->jnt_dofadr[joint]],
              m->jnt_range[2*joint],m->jnt_range[2*joint+1],d->ctrl[motor],d->actuator_force[motor],bend};
    }
  };
  const mjModel* m;
  int matched,terminal,heel;
  Axis inner,outer;
  GuardHistory history;

 public:
  GuardTrace(const mjModel* model,int matched_step)
      : m(model),matched(matched_step),terminal(mj_name2id(m,mjOBJ_GEOM,"left_terminal")),
        heel(mj_name2id(m,mjOBJ_GEOM,"left_heel")),inner(m,"left_inner_slide"),outer(m,"left_outer_slide") {
    if(terminal<0 || heel<0) throw std::runtime_error("Missing handoff pads");
  }

  // Step2 leaves the pad poses at t. Blade deflections were measured in
  // prepare at that same pose. Only the slide q and v are at end_s.
  void sample(const mjData* d,const Extraction& seal,const Joints& drive,int step,double t,bool regular) {
    const auto& bend=seal.left_bend();
    GuardSample s;
    s.step=step;
    s.t=t;
    s.end=t+m->opt.timestep;
    s.ref=drive.applied()[6];
    s.inner=inner.read(m,d,bend.current[1]);
    s.outer=outer.read(m,d,bend.current[0]);
    // Unit-gear joint transmission lengths and speeds still refer to t.
    s.inner_start=d->actuator_length[inner.motor];
    s.inner_speed=d->actuator_velocity[inner.motor];
    s.tip=seal.pad_loads[0];
    s.heel=seal.pad_loads[1];
    s.peak=bend.maximum();
    s.bound=seal.left_margin();
    std::copy_n(d->geom_xpos+3*terminal,3,s.terminal.begin());
    std::copy_n(d->geom_xpos+3*heel,3,s.heel_center.begin());
    history.remember(s,regular,matched);
  }

  std::string finish() { return history.finish(); }
};

inline void test_guard_targets() {
  Chunk script{},handoff{};
  for(int i=0;i<16;++i) for(int j=0;j<14;++j) {
    handoff[i][j]=(i%2?-1.f:1.f)*(i*14+j+1)/97.f;
    script[i][j]=i<2?handoff[i][j]:0.f;
  }
  auto bytes=[&] {
    std::string raw(reinterpret_cast<const char*>(&script),sizeof script);
    raw.append(reinterpret_cast<const char*>(&handoff),sizeof handoff);
    return raw;
  };
  for(auto mask:{"111","011","100","000"}) {
    std::istringstream a(bytes()),b(bytes());
    if(guard_targets(a,mask)!=slide_targets(b,mask))
      throw std::runtime_error("Changed handoff control");
  }
  std::istringstream left(bytes());
  const auto control=guard_targets(left,"left");
  for(int i=0;i<16;++i) for(int j=0;j<14;++j)
    if(control[i][j]!=(j<6?script:handoff)[i][j])
      throw std::runtime_error("Changed left-only reference");
  int divisor=1;
  for(auto code:{"half","quarter","eighth","sixteenth"}) {
    divisor*=2;
    auto expected=handoff;
    for(int i=2;i<16;++i) for(int j=0;j<6;++j)
      expected[i][j]=static_cast<float>(((divisor-1)*double(handoff[1][j])+handoff[i][j])/divisor);
    for(float future:{0.f,1.f}) {
      for(int i=2;i<16;++i) script[i].fill(future);
      std::istringstream in(bytes());
      if(guard_targets(in,code)!=expected)
        throw std::runtime_error("Incorrect left arm handoff displacement");
    }
  }
  // A 3-4-5 stride on the left. The right arm starts at rest.
  script[0]=handoff[0]={};
  script[1]=handoff[1]={3,4};
  handoff[2][0]=30;
  handoff[2][1]=40;
  for(int j=2;j<6;++j) handoff[2][j]=0;
  for(std::string_view code:{"stride","tangent"}) {
    const bool tangent=code=="tangent";
    std::istringstream in(bytes().substr(sizeof script));
    const auto out=guard_targets(in,code);
    if(out[0]!=handoff[0] || out[1]!=handoff[1] ||
       out[2][0]!=(tangent?7.5f:6.f) || out[2][1]!=(tangent?10.f:8.f))
      throw std::runtime_error("Incorrect first limited stride");
    for(int i=2;i<16;++i) {
      double sum=0;
      for(int j=0;j<6;++j) {
        const double center=double(out[i-1][j])+(tangent?handoff[1][j]:0.);
        const double delta=out[i][j]-center;
        sum+=delta*delta;
        if(out[i][7+j]!=0) throw std::runtime_error("Moved stationary arm");
      }
      if(std::sqrt(sum)>(tangent?2.5:5.)+1e-5 ||
         out[i][6]!=handoff[i][6] || out[i][13]!=handoff[i][13])
        throw std::runtime_error("Exceeded stride bound or changed clips");
    }
    std::istringstream extra(bytes());
    bool rejected=false;
    try { guard_targets(extra,code); }
    catch(const std::runtime_error&) { rejected=true; }
    if(!rejected) throw std::runtime_error("Accepted extra script");
    // An in-bound request on the right must have no effect on the left.
    auto paired=handoff;
    paired[1][12]=2;
    std::fill_n(paired[2].begin()+7,6,0.f);
    paired[2][12]=tangent?4.5f:2.5f;
    const auto request=paired[2][12];
    limit_strides(paired,tangent);
    if(paired[2][12]!=request || !std::equal(out[2].begin(),out[2].begin()+6,paired[2].begin()))
      throw std::runtime_error("Coupled arm stride limits");
  }
}

inline void test_guard_trace() {
  GuardHistory history;
  GuardSample s;
  for(int step=1;step<=9;++step) {
    s.step=step;
    s.heel=step==2?.1:0;
    s.inner.bend=step==3?1e-5:0;
    s.inner.q=step==4?.0004:.0003;
    if(step==5) s.bound.value=-1e-6;
    history.remember(s,step==7,6);
  }
  const auto csv=history.finish();
  if(history.heel.step!=2 || history.inner_bend.step!=3 || history.inner_high.step!=4 ||
     history.margin_min.step!=5 || history.rows.size()!=8 || !history.rows.contains(6) ||
     !history.rows.contains(7) || !history.rows.contains(9) || std::count(csv.begin(),csv.end(),'\n')!=9)
    throw std::runtime_error("Lost handoff guard sample");
  std::istringstream in(csv);
  for(std::string line;std::getline(in,line);)
    if(std::count(line.begin(),line.end(),',')!=32) throw std::runtime_error("Bad handoff guard row");
}

}  // namespace oring::policy
