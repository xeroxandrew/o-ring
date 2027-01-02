#pragma once
#include "handoff_guards.h"
#include "slides.h"
#include <algorithm>
#include <charconv>
#include <cstring>
#include <limits>
#include <optional>
#include <vector>

namespace oring::policy {

using TrainingPairs=std::array<std::array<State,2>,5>;
using Stride=std::array<double,14>;
constexpr double training_rate=1.775;

inline State read_stride_state(std::istream& in) {
  State q;
  if(!in.read(reinterpret_cast<char*>(q.data()),sizeof q))
    throw std::runtime_error("Missing stride input");
  for(float x:q) if(!std::isfinite(x)) throw std::runtime_error("Nonfinite stride input");
  return q;
}

// The worker supplies the first two arm targets from each training placement.
// Retain the median displacement in double precision. Rounding a synthetic
// second pose and subtracting the measured start would change the stride.
inline Stride read_training_stride(std::istream& in) {
  TrainingPairs train;
  for(auto& pair:train) for(auto& q:pair) {
    q=read_stride_state(in);
    if(q[6]!=0 || q[13]!=0) throw std::runtime_error("Unexpected training clip input");
  }
  Stride stride{};
  for(int j=0;j<14;++j) if(j%7!=6) {
    std::array<double,5> steps;
    for(int i=0;i<5;++i) steps[i]=double(train[i][1][j])-train[i][0][j];
    std::sort(steps.begin(),steps.end());
    stride[j]=steps[2];
  }
  return stride;
}

// Each bit selects the source of one entire arm target. The script is
// also run separately with its own grippers to measure reference poses.
struct PreviewPlan {
  std::string_view code;
  std::vector<int> stops;
  int frames=0;
  std::optional<Chunk> start;
  bool replan_test=false;
  double fixed_speed=0;
  std::vector<Chunk> crossed{};
  std::optional<Stride> training_stride{};
  double correction_um=0;

  // One-interval swaps use saved predictions. For the longer handoff
  // the model must see its own observations again at frames 4, 8 and 12.
  static constexpr int handoff_frames=16;
  static constexpr int replan_frames=12;
  static constexpr int lift_frames=28;
  static constexpr int isolation_frames=8;
  bool enabled() const { return frames!=0; }
  bool lifting() const { return frames==lift_frames; }
  bool offset_test() const { return lifting() && start.has_value(); }
  static bool lateral_mode(std::string_view mode) {
    return mode=="lateral" || mode=="early" || mode=="short" || mode=="lead";
  }
  bool lateral() const { return lateral_mode(code); }
  bool cached() const { return frames==1 && code!="script" && code!="111"; }

  // Zero selects the original single interval. Both handoff grids keep
  // its timing and subdivide only the subsequent 15 commands.
  static PreviewPlan parse(std::string_view code,std::optional<std::string_view> counts,
                           int handoff=0) {
    if(handoff!=0 && handoff!=1 && handoff!=4)
      throw std::runtime_error("Unexpected handoff subdivision");
    PreviewPlan result{code,{},handoff?handoff_frames:1,{}};
    if(code!="script") {
      if(counts || (handoff && code!="111") || code.size()!=3 ||
         code.find_first_not_of("01")!=std::string_view::npos)
        throw std::runtime_error("Invalid arm preview mask");
      return result;
    }
    if(!counts) throw std::runtime_error("Missing reference solves");
    // Two adapters with either eight masks or two handoff conditions.
    const std::size_t limit=handoff?4:16;
    const int first=tick(1,6.25e-6);
    const int last=16*first+handoff*(tick(result.frames,6.25e-6)-first);
    auto remaining=*counts;
    while(true) {
      const auto split=remaining.find(',');
      const auto token=remaining.substr(0,split);
      int step=0;
      const auto [end,error]=std::from_chars(token.data(),token.data()+token.size(),step);
      if(error!=std::errc{} || end!=token.data()+token.size() || step<1 || step>last ||
         result.stops.size()==limit || result.record(step))
        throw std::runtime_error("Invalid reference solve");
      result.stops.push_back(step);
      if(split==std::string_view::npos) return result;
      remaining.remove_prefix(split+1);
    }
  }

  bool record(int step) const {
    return std::find(stops.begin(),stops.end(),step)!=stops.end();
  }

  static PreviewPlan handoff(std::istream& in) {
    PreviewPlan result{"001",{},handoff_frames,read_chunk(in)};
    require_end(in);
    return result;
  }

  // At +25 um on B1 only two replies arrived before the guard. Keep
  // each chunk's own previews, including the new clip targets at frame 4.
  static PreviewPlan isolate(std::string_view code,std::istream& in,int factor) {
    const bool speed=code=="slow" || code=="middle";
    if ((factor!=16 && factor!=32) ||
        (!speed && code!="fixed" && code!="live" && code!="arms" && code!="clips" &&
         code!="left" && code!="right"))
      throw std::runtime_error("Unknown B1 intervention");
    const std::array<Chunk,2> fixed{read_chunk(in),read_chunk(in)};
    const std::array<Chunk,2> live{read_chunk(in),read_chunk(in)};
    require_end(in);
    for(int i:{0,1}) for(int j=0;j<14;++j) if(j%7!=6) {
      if(fixed[0][i][j]!=live[0][i][j] || fixed[0][4+i][j]!=fixed[1][i][j] ||
         live[0][4+i][j]!=live[1][i][j])
        throw std::runtime_error("Changed B1 opening or carried arm target");
    }
    // The guard pose is at the beginning of solve 421487, not its end.
    const int matched=1+(421487-1)*(factor/16);
    PreviewPlan result{code,{matched},isolation_frames,{},true};
    const bool arms=code!="fixed" && code!="clips";
    const bool left=code=="live" || code=="clips" || code=="right" || speed;
    const bool right=code=="live" || code=="clips" || code=="left" || speed;
    for(int c:{0,1}) {
      auto& target=result.crossed.emplace_back();
      for(int i=0;i<16;++i) for(int j=0;j<14;++j)
        target[i][j]=(j==6?left:j==13?right:arms)?live[c][i][j]:fixed[c][i][j];
    }
    if(speed) {
      // Carry the change to the first picker step forward. Replacing just
      // knot 2 would apply the opposite speed change to the next interval.
      // Even at 1.85 the seat is not reached until knot 11 (1+9*1.85<17.73).
      const auto& first=live[0];
      if(!(std::abs(seat_progress(first[2],first,0)-2.85)<.001))
        throw std::runtime_error("Expected the fast B1 picker step");
      const double rate=code=="slow"?1.70:1.775;
      for(int j=0;j<6;++j) {
        const double start=first[0][j],stride=first[1][j]-start;
        const float next=static_cast<float>(start+(1+rate)*stride);
        const double shift=double(next)-first[2][j];
        for(int c:{0,1}) for(int k=std::max(2,4*c);k<=10;++k)
          result.crossed[c][k-4*c][j]=static_cast<float>(live[c][k-4*c][j]+shift);
      }
    }
    return result;
  }

  // The live controller gets just two rows of the verified handoff.
  // The separate script client supplies all of its own requests.
  static PreviewPlan bounded(std::string_view code,std::istream* in,std::string_view mode="--bounded") {
    if(mode=="--offset") {
      // The controller gets the requested translation, never the fixture label.
      if(in && lateral_mode(code)) {
        static_assert(sizeof(double)==8 && std::numeric_limits<double>::is_iec559);
        PreviewPlan result{code,{},lift_frames,Chunk{},true,1.775};
        for(int j:{0,1}) (*result.start)[j]=read_stride_state(*in);
        auto& dx=result.correction_um;
        if(!in->read(reinterpret_cast<char*>(&dx),sizeof dx) || !std::isfinite(dx) || std::abs(dx)>25)
          throw std::runtime_error("Invalid lateral correction");
        require_end(*in);
        return result;
      }
      if(!in || (code!="seat" && code!="fixed" && code!="picker" && code!="arms"))
        throw std::runtime_error("Invalid alignment controller");
      auto result=code=="fixed"?bounded("fixed",in,"--fixed-speed"):bounded("seat",in,"--steer");
      result.code=code;
      result.frames=lift_frames;
      return result;
    }
    if(mode=="--retention") {
      if(!in || code!="lift") throw std::runtime_error("Expected a seated approach");
      PreviewPlan result{code,{},lift_frames,{},true};
      for(int frame=0;frame<handoff_frames;frame+=4) result.crossed.push_back(read_chunk(*in));
      require_end(*in);
      require_closed(result.crossed.back());
      return result;
    }
    if(mode=="--measured") {
      if(!in || code!="measured") throw std::runtime_error("Invalid measured start");
      PreviewPlan result{code,{},handoff_frames,{},true,training_rate};
      result.training_stride=read_training_stride(*in);
      require_end(*in);
      return result;
    }
    if(mode=="--cross" || mode=="--receiver") {
      const bool receiver=mode=="--receiver";
      const bool both=code==(receiver?"recorded":"both");
      const bool arms=code=="arms" || both;
      const bool clips=code==(receiver?"clip":"clips") || both;
      if(!in || (!arms && !clips && code!=(receiver?"fixed":"base")))
        throw std::runtime_error("Invalid tape comparison");
      PreviewPlan result{code,{},receiver?lift_frames:handoff_frames,{},true};
      // Each tape contains all four applied chunks. Select before interpolation
      // so a later replan cannot overwrite an earlier chunk's preview.
      for(int frame=0;frame<handoff_frames;frame+=4) result.crossed.push_back(read_chunk(*in));
      for(int c=0;c<handoff_frames/4;++c) {
        auto& chunk=result.crossed[c];
        const auto live=read_chunk(*in);
        if(receiver && c==handoff_frames/4-1) {
          require_closed(chunk);
          require_closed(live);
        }
        for(int i=0;i<16;++i) for(int j=0;j<14;++j) {
          // A receiver swap is identifiable only with the same opening
          // arm pair and the same picker clip, including every preview.
          if(receiver && (j==6 || (c==0 && i<2 && j!=13)) && chunk[i][j]!=live[i][j])
            throw std::runtime_error("Changed opening arm pair or picker clip");
          if(receiver && j==6) continue;
          if(j%7==6?clips:arms) chunk[i][j]=live[i][j];
        }
      }
      require_end(*in);
      return result;
    }
    const bool full=mode=="--replan-full",fixed=mode=="--fixed-speed";
    const bool saved=mode=="--replan" || full,live=mode=="--steer";
    if(!saved && !live && !fixed && mode!="--bounded") throw std::runtime_error("Unknown handoff mode");
    PreviewPlan result{code,{},saved && !full?replan_frames:handoff_frames,{},saved || live || fixed};
    if(!saved && !fixed && code=="script" && !in) return result;
    if(fixed) {
      if(code=="fixed" || code=="dense") result.fixed_speed=1.775;
      else if(code=="slow") result.fixed_speed=1.70;
      else if(code=="fast") result.fixed_speed=1.85;
      else throw std::runtime_error("Unknown fixed speed");
    }
    const bool candidate=code=="axis" || code=="tube" || code=="reach" || code=="seat";
    const bool control=full ? code=="edge" || code=="cap" || code=="joint" :
                       code=="tangent" || code=="fresh" || code=="carry" || code=="raw";
    if(!in || (saved && !candidate && !control) || (live && !candidate) ||
       (mode=="--bounded" && code!="original" && code!="tangent"))
      throw std::runtime_error("Invalid bounded handoff");
    auto& prefix=result.start.emplace();
    for(int i=0;i<2;++i) {
      if(!in->read(reinterpret_cast<char*>(prefix[i].data()),sizeof(State)))
        throw std::runtime_error("Missing handoff prefix");
      for(float x:prefix[i]) if(!std::isfinite(x)) throw std::runtime_error("Invalid handoff prefix");
    }
    require_end(*in);
    return result;
  }

  // The measured controller always uses the same reset observation.
  Chunk fixed_targets(int frame,const State& initial) const {
    if(!training_stride) return fixed_targets(frame);
    return fixed_targets(frame,initial,*training_stride,fixed_speed);
  }

  // Only the arm angles in the scripted pair enter this control.
  Chunk fixed_targets(int frame) const {
    if(!start || frame>=frames) throw std::runtime_error("Missing fixed-speed start");
    std::array<double,14> stride{};
    for(int j=0;j<14;++j) if(j%7!=6) stride[j]=double((*start)[1][j])-(*start)[0][j];
    return fixed_targets(frame,(*start)[0],stride,fixed_speed);
  }

  // Evaluate at absolute knot indices so overlapping previews agree exactly.
  static Chunk fixed_targets(int frame,const State& measured,const std::array<double,14>& stride,double speed) {
    if(frame<0 || frame>=handoff_frames || frame%4 || (speed!=1.70 && speed!=1.775 && speed!=1.85))
      throw std::runtime_error("Invalid fixed-speed request");
    auto progress=[&](int k) {
      return k<=0?0.:std::min(seat_depth,1+(k-1)*speed);
    };
    Chunk targets{};
    for(int i=0;i<16;++i) {
      const int k=frame+i;
      const double p=progress(k);
      const double u=std::min(1.,p/2.5);
      const double opening=progress(k-2)==seat_depth?0.:
                           progress(k-1)==seat_depth?135.:270*u*u*(3-2*u);
      for(int arm:{0,7}) {
        for(int j=arm;j<arm+6;++j) targets[i][j]=static_cast<float>(measured[j]+p*stride[j]);
        targets[i][arm+6]=static_cast<float>(opening/380);
      }
    }
    return targets;
  }

  void apply(int frame,Chunk& prediction,const Chunk* previous=nullptr) const {
    if(fixed_speed || !crossed.empty()) throw std::runtime_error("Unexpected prediction in a tape or speed control");
    if(code=="original" || code=="tangent" || (replan_test && code!="script")) {
      if(!start || frame<0 || frame>=frames || frame%4 || (frame && !previous))
        throw std::runtime_error("Missing handoff history");
      // Match the bounded opening on all four replay controls. After that,
      // independently disable carry (fresh) and the limiter (carry), or both (raw).
      if(frame && (code=="original" || code=="raw")) return;
      if(frame && code=="fresh") {
        limit_strides(prediction,true,*start,&(*previous)[3]);
        return;
      }
      // The preceding segment ended at knot 4 with a tangent set by
      // knots 3, 4 and 5. Keep that endpoint and its forward neighbour.
      // Neither clip uses this two-knot carry.
      for(int i=0;i<2;++i) for(int arm:{0,7}) {
        const auto& q=frame?(*previous)[4+i]:(*start)[i];
        std::copy_n(q.begin()+arm,6,prediction[i].begin()+arm);
      }
      constexpr float opening=280.f/380.f;
      if(code=="reach" || code=="seat" || code=="picker" || code=="arms") {
        seat_arms(prediction,*start,frame,previous,code!="reach");
        if(code=="picker" || code=="arms") {
          // The fixed openings depend only on the absolute knot index.
          // Keep the live arm targets, including the overlapping previews.
          const auto fixed=fixed_targets(frame,{}, {},1.775);
          for(int i=0;i<16;++i) {
            prediction[i][6]=fixed[i][6];
            if(code=="arms") prediction[i][13]=fixed[i][13];
          }
        }
        if(code=="reach") for(auto& q:prediction)
          for(int j:{6,13}) q[j]=std::min(q[j],opening);
      } else if(code=="axis" || code=="tube" || code=="edge" || code=="cap" || code=="joint") {
        steer_arms(prediction,*start,frame,code!="tube");
        // Replay the frame-12 right clip edge with identical arms and left clip.
        if(frame==12) {
          if(code=="edge" || code=="joint")
            for(int i=0;i<2;++i) prediction[i][13]=(*previous)[4+i][13];
          if(code=="cap" || code=="joint")
            for(auto& q:prediction) q[13]=std::min(q[13],opening);
        }
      } else if(code!="original" && !(frame && code=="carry")) limit_strides(prediction,true,*start);
      return;
    }
    if(frame==0 && start) replace_arms(*start,prediction);
  }

  // Keep the whole learned prediction, replacing only the selected arm
  // angles. In particular, preserve both clip channels at every knot.
  Chunk targets(std::istream& in) const {
    if(!cached()) throw std::runtime_error("Expected a cached preview mask");
    const auto script=read_chunk(in);
    auto learned=read_chunk(in);
    require_end(in);
    replace_arms(script,learned);
    return learned;
  }

 private:
  // The last chunk starts at target 12. Closure must be complete at
  // target 13, with an unbroken hold through the last preview at 18.
  static void require_closed(const Chunk& last) {
    if(last[3][6]!=0 || last[3][13]!=0)
      throw std::runtime_error("Expected both clips closed before lift");
    for(int j=1;j<=6;++j) if(last[j]!=last[3])
      throw std::runtime_error("Approach still moving at lift splice");
  }

  static void require_end(std::istream& in) {
    if(in.peek()!=std::char_traits<char>::eof() || !in.eof() || in.bad())
      throw std::runtime_error("Unexpected preview data");
  }

  void replace_arms(const Chunk& script,Chunk& learned) const {
    for(int k=0;k<3;++k) if(code[k]=='0')
      for(int j=0;j<14;++j) if(j%7!=6) learned[k][j]=script[k][j];
  }
};

inline std::string preview_stop(const mjModel* m,const mjData* d,int joint) {
  if(joint<0) return "none";
  const auto* name=mj_id2name(m,mjOBJ_JOINT,joint);
  constexpr std::string_view suffix="_slide";
  if(!name || !std::string_view(name).ends_with(suffix))
    throw std::runtime_error("Unknown stopped slide");
  const auto q=d->qpos[m->jnt_qposadr[joint]];
  const auto* range=m->jnt_range+2*joint;
  const auto id=std::string(name).substr(0,std::string_view(name).size()-suffix.size());
  if(q<=range[0]) return id+" lower";
  if(q>=range[1]) return id+" upper";
  throw std::runtime_error("Stopped slide inside travel bounds");
}

inline void test_bounded_handoff() {
  Chunk prefix{};
  prefix[1][0]=1;
  prefix[1][7]=-2;
  const std::string bytes(reinterpret_cast<const char*>(&prefix),2*sizeof(State));
  std::istringstream a(bytes),b(bytes);
  const auto tangent=PreviewPlan::bounded("tangent",&a);
  const auto original=PreviewPlan::bounded("original",&b);
  const auto script=PreviewPlan::bounded("script",nullptr);
  Chunk previous{};
  for(int frame:{0,4,8,12}) {
    Chunk raw{};
    for(int i=0;i<16;++i) {
      raw[i][0]=100;
      raw[i][7]=-100;
      raw[i][6]=(frame+i)/32.f;
      raw[i][13]=1-raw[i][6];
    }
    auto unchanged=raw,control=raw,applied=raw;
    const auto* last=frame?&previous:nullptr;
    script.apply(frame,unchanged,last);
    original.apply(frame,control,last);
    tangent.apply(frame,applied,last);
    auto expected=raw;
    if(!frame) for(int i=0;i<2;++i) for(int j=0;j<14;++j)
      if(j%7!=6) expected[i][j]=prefix[i][j];
    if(unchanged!=raw || control!=expected) throw std::runtime_error("Changed control");
    if(!frame) {
      limit_strides(expected,true);
      if(applied!=expected) throw std::runtime_error("Changed first bounded chunk");
    } else {
      auto alternate=raw;
      alternate[2][0]=-100;
      tangent.apply(frame,alternate,last);
      if(alternate[0]!=applied[0] || alternate[1]!=applied[1] ||
         alternate[2][0]!=applied[1][0]+.5f)
        throw std::runtime_error("Ignored fresh prediction or lost replan boundary");
    }
    for(int i=0;i<16;++i) {
      // Always saturating, the correction adds half the ORIGINAL stride.
      const float x=frame+i?1+1.5f*(frame+i-1):0;
      if(applied[i][0]!=x || applied[i][7]!=-2*x ||
         applied[i][6]!=raw[i][6] || applied[i][13]!=raw[i][13])
        throw std::runtime_error("Changed stride or clip at replan");
    }
    previous=applied;
  }
}

inline void test_replans() {
  test_seat_arms();
  Chunk prefix{},raw{};
  prefix[1][0]=1;
  prefix[1][7]=-2;
  for(auto& row:raw) row[0]=row[7]=100;
  const std::string bytes(reinterpret_cast<const char*>(&prefix),2*sizeof(State));
  auto plan=[&](std::string_view code,std::string_view mode="--replan") {
    std::istringstream in(bytes);
    return PreviewPlan::bounded(code,&in,mode);
  };
  auto first=raw;
  plan("tangent","--bounded").apply(0,first);
  for(std::string_view code:{"axis","edge","cap","joint"}) {
    auto clip=raw;
    for(auto& q:clip) q[13]=1;
    first[4][13]=.5f;
    first[5][13]=.25f;
    plan(code,"--replan-full").apply(12,clip,&first);
    const bool carry=code=="edge" || code=="joint";
    const float upper=(code=="cap" || code=="joint")?280.f/380.f:1;
    if(clip[0][13]!=(carry?.5f:upper) || clip[1][13]!=(carry?.25f:upper) || clip[2][13]!=upper)
      throw std::runtime_error("Changed right clip control");
  }
  first[4][13]=first[5][13]=0;
  for(std::string_view code:{"tangent","fresh","carry","raw"}) {
    auto control=plan(code);
    auto initial=raw;
    control.apply(0,initial);
    if(initial!=first || !control.replan_test || control.frames!=12)
      throw std::runtime_error("Changed replan opening");
    auto next=raw;
    for(auto& row:next) { row[0]=-100; row[6]=.5f; }
    control.apply(4,next,&initial);
    const bool carry=code=="tangent" || code=="carry";
    const bool limited=code=="tangent" || code=="fresh";
    if(next[0][0]!=(carry?5.5f:limited?4.5f:-100.f) ||
       next[1][0]!=(carry?7.f:limited?5.f:-100.f) ||
       next[2][0]!=(limited?(carry?7.5f:5.5f):-100.f) || next[0][6]!=.5f)
      throw std::runtime_error("Coupled stride and carry");
  }
  for(std::string_view code:{"axis","tube"}) {
    auto live=plan(code,"--steer"),saved=plan(code);
    Chunk previous{};
    for(int frame:{0,4,8,12}) {
      auto targets=raw;
      for(auto& row:targets) { row[6]=frame/16.f; row[13]=1-row[6]; }
      const auto* last=frame?&previous:nullptr;
      auto replay=targets;
      live.apply(frame,targets,last);
      if(frame<12) {
        saved.apply(frame,replay,last);
        if(replay!=targets) throw std::runtime_error("Changed saved steering");
      }
      for(int i=0;i<16;++i) {
        const int k=frame+i;
        const double left=k<2?k:code=="axis"?1+1.1*(k-1):k+.125;
        const double right=k<2?-2*k:code=="axis"?-2-1.8*(k-1):-2*k+.25;
        if(std::abs(targets[i][0]-left)>2e-5 || std::abs(targets[i][7]-right)>2e-5 ||
           targets[i][6]!=frame/16.f || targets[i][13]!=1-frame/16.f)
          throw std::runtime_error("Steering drift or stale clip");
      }
      previous=targets;
    }
  }
  // A lateral request, then an axial one. The second step must be limited
  // before projecting onto the line's tube. The other arm stays stationary.
  prefix[1][7]=0;
  auto tube=prefix;
  tube[2][0]=2; tube[2][1]=100; tube[2][7]=100;
  tube[3][0]=100; tube[3][1]=.125f;
  auto axis=tube;
  steer_arms(axis,prefix,0,true);
  steer_arms(tube,prefix,0,false);
  if(axis[2][0]!=2 || axis[2][1]!=0 || axis[2][7]!=0 || tube[2][7]!=0 ||
     tube[2][1]!=.125f || tube[3][1]!=float(.125/std::sqrt(17.)))
    throw std::runtime_error("Unexpected lateral correction");
}

inline void test_fixed_speed() {
  Chunk prefix{};
  prefix[0][0]=3;
  prefix[1][0]=4;
  prefix[1][7]=-2;
  auto plan=[&](std::string_view code,float clip) {
    prefix[0][6]=prefix[1][13]=clip;
    prefix[0][13]=prefix[1][6]=1-clip;
    std::istringstream in(std::string(reinterpret_cast<const char*>(&prefix),2*sizeof(State)));
    return PreviewPlan::bounded(code,&in,"--fixed-speed");
  };
  for(std::string_view code:{"slow","fixed","fast","dense"}) {
    const auto control=plan(code,0),other=plan(code,1);
    const double speed=code=="slow"?1.70:code=="fast"?1.85:1.775;
    if(control.fixed_speed!=speed || !control.replan_test || control.frames!=16)
      throw std::runtime_error("Invalid speed control");
    Chunk previous{};
    for(int frame:{0,4,8,12}) {
      const auto targets=control.fixed_targets(frame);
      if(targets!=other.fixed_targets(frame) ||
         (frame && !std::equal(targets.begin(),targets.begin()+12,previous.begin()+4)))
        throw std::runtime_error("Scripted clip dependence or changed fixed preview");
      for(int i=0;i<16;++i) {
        const int k=frame+i;
        const double p=k==0?0:k>=11?17.73:1+(k-1)*speed;
        const double opening=k==0 || k>=13?0:k==1?95.04:k==12?135:270;
        if(targets[i][0]!=float(3+p) || targets[i][7]!=float(-2*p) ||
           targets[i][6]!=float(opening/380) || targets[i][13]!=targets[i][6])
          throw std::runtime_error("Unexpected fixed-speed approach or closure");
      }
      previous=targets;
    }
  }
}

inline void test_offset_clips() {
  Chunk prefix{};
  prefix[1][0]=1;
  prefix[1][7]=-2;
  auto plan=[&](std::string_view code) {
    std::istringstream in(std::string(reinterpret_cast<const char*>(&prefix),2*sizeof(State)));
    return PreviewPlan::bounded(code,&in,"--offset");
  };
  const auto seat=plan("seat"),picker=plan("picker"),arms=plan("arms"),fixed=plan("fixed");
  Chunk last_seat{},last_picker{},last_arms{};
  for(int frame:{0,4,8,12}) {
    Chunk expected{};
    for(auto& q:expected) {
      q[0]=frame?-100.f:100.f;
      q[7]=100.f;
      q[6]=.99f;
      q[13]=.1f;
    }
    auto actual=expected,arms_only=expected;
    seat.apply(frame,expected,frame?&last_seat:nullptr);
    picker.apply(frame,actual,frame?&last_picker:nullptr);
    arms.apply(frame,arms_only,frame?&last_arms:nullptr);
    last_seat=expected;
    last_picker=actual;
    last_arms=arms_only;
    const auto baseline=fixed.fixed_targets(frame);
    for(int j:{0,6,7,13}) if(!frame && expected[2][j]==baseline[2][j])
      throw std::runtime_error("Indistinguishable picker test inputs");
    for(int i=0;i<16;++i) expected[i][6]=baseline[i][6];
    if(std::memcmp(&actual,&expected,sizeof actual))
      throw std::runtime_error("Picker control changed a live channel or missed a clip preview");
    for(int i=0;i<16;++i) expected[i][13]=baseline[i][13];
    if(std::memcmp(&arms_only,&expected,sizeof arms_only))
      throw std::runtime_error("Arms control changed a live arm or missed a fixed clip preview");
  }
}

inline void test_crossed_tapes() {
  std::string bytes;
  for(int k=0;k<8;++k) {
    Chunk chunk{};
    for(int i=0;i<16;++i) for(int j=0;j<14;++j) chunk[i][j]=1000*k+14*i+j;
    bytes.append(reinterpret_cast<const char*>(&chunk),sizeof chunk);
  }
  for(std::string_view code:{"base","arms","clips","both"}) {
    std::istringstream in(bytes);
    const auto plan=PreviewPlan::bounded(code,&in,"--cross");
    if(plan.frames!=16 || !plan.replan_test || plan.crossed.size()!=4 || plan.fixed_speed || plan.start)
      throw std::runtime_error("Wrong tape comparison horizon");
    for(int k=0;k<4;++k) for(int i=0;i<16;++i) for(int j=0;j<14;++j) {
      const bool clip=j==6 || j==13;
      const bool live=code=="both" || code==(clip?"clips":"arms");
      if(plan.crossed[k][i][j]!=1000*k+14*i+j+(live?4000:0))
        throw std::runtime_error("Changed crossed target or preview");
    }
  }
  auto reject=[](std::string_view code,const std::string& data) {
    std::istringstream in(data);
    try { PreviewPlan::bounded(code,&in,"--cross"); }
    catch(const std::runtime_error&) { return; }
    throw std::runtime_error("Accepted malformed tape comparison");
  };
  for(auto code:{"","script","fixed","seat","arm","111"}) reject(code,bytes);
  reject("both",bytes+"x");
  reject("base",bytes.substr(0,bytes.size()-1));
  reject("clips",bytes.substr(0,3*sizeof(Chunk)));
  // Both inputs must be finite even when one is entirely discarded.
  const float bad=std::numeric_limits<float>::quiet_NaN();
  for(std::string_view code:{"base","both"}) {
    auto corrupt=bytes;
    const auto end=(code=="base"?8:4)*sizeof(Chunk);
    corrupt.replace(end-sizeof bad,sizeof bad,reinterpret_cast<const char*>(&bad),sizeof bad);
    reject(code,corrupt);
  }
}

inline void test_isolation() {
  Stride stride{};
  stride[0]=1;
  stride[1]=-.5;
  stride[7]=-2;
  std::array<Chunk,4> source{};
  for(int c:{0,1}) {
    source[c]=PreviewPlan::fixed_targets(4*c,{},stride,1.775);
    auto& live=source[2+c];
    live=PreviewPlan::fixed_targets(4*c,{},stride,1.85);
    for(int i=0;i<16;++i) {
      live[i][6]=.25f+c*.125f;
      live[i][13]=.50f-c*.125f;
      // The second reply retains the two carried knots but changes the
      // rest of its trajectory. Never copy the first reply over it.
      if(c && i>=2 && i<=6) live[i][0]-=.075f;
    }
  }
  auto bytes=[&] { return std::string(reinterpret_cast<const char*>(source.data()),sizeof source); };
  struct Case { const char* code; bool arms,left,right; double rate=0; };
  constexpr Case cases[]={{"fixed",false,false,false},{"live",true,true,true},
      {"arms",true,false,false},{"clips",false,true,true},
      {"left",true,false,true},{"right",true,true,false},
      {"slow",true,true,true,1.70},{"middle",true,true,true,1.775}};
  for(const auto& test:cases) for(int factor:{16,32}) {
    std::istringstream in(bytes());
    const auto plan=PreviewPlan::isolate(test.code,in,factor);
    if(plan.frames!=8 || !plan.replan_test || plan.offset_test() || plan.crossed.size()!=2 ||
       !plan.record(factor==16?421487:842973))
      throw std::runtime_error("Wrong B1 horizon or matched solve");
    for(int c:{0,1}) for(int i=0;i<16;++i) for(int j=0;j<14;++j) {
      const bool live=j==6?test.left:j==13?test.right:test.arms;
      const int k=4*c+i;
      const double expected=source[c+(live?2:0)][i][j],actual=plan.crossed[c][i][j];
      if(test.rate && j<6 && k>=2 && k<=10) {
        if(std::abs(actual-expected-(test.rate-1.85)*stride[j])>2e-6)
          throw std::runtime_error("Changed later B1 speeds");
      } else if(actual!=expected) throw std::runtime_error("Changed an unrelated B1 channel");
    }
    for(int i:{0,1}) for(int j=0;j<6;++j)
      if(plan.crossed[0][4+i][j]!=plan.crossed[1][i][j])
        throw std::runtime_error("Lost B1 preview");
  }
  auto reject=[](std::string_view code,const std::string& raw,int factor=16) {
    std::istringstream in(raw);
    try { PreviewPlan::isolate(code,in,factor); }
    catch(const std::runtime_error&) { return; }
    throw std::runtime_error("Accepted malformed B1 intervention");
  };
  reject("seat",bytes());
  reject("live",bytes(),8);
  reject("arms",bytes().substr(1));
  reject("clips",bytes()+"x");
  source[2][2][0]=2.70f;
  reject("slow",bytes());
  source[3][1][7]+=1;
  reject("fixed",bytes());
}

inline void test_preview() {
  test_bounded_handoff();
  test_replans();
  test_fixed_speed();
  test_offset_clips();
  test_crossed_tapes();
  test_isolation();
  Chunk script{},learned{};
  for(int k=0;k<16;++k) for(int j=0;j<14;++j) {
    script[k][j]=1+14*k+j;
    learned[k][j]=-script[k][j];
  }
  std::string bytes(reinterpret_cast<const char*>(&script),sizeof script);
  bytes.append(reinterpret_cast<const char*>(&learned),sizeof learned);
  for(std::string_view code:{"000","001","010","011","100","101","110","111"}) {
    const auto plan=PreviewPlan::parse(code,std::nullopt);
    if(plan.cached()!=(code!="111")) throw std::runtime_error("Wrong preview input mode");
    std::istringstream in(bytes);
    const auto chunk=plan.cached()?plan.targets(in):learned;
    for(int k=0;k<16;++k) for(int j=0;j<14;++j) {
      const bool replace=k<3 && code[k]=='0' && j!=6 && j!=13;
      if(chunk[k][j]!=(replace?script:learned)[k][j])
        throw std::runtime_error("Changed clip, tail or wrong arm target");
    }
  }
  const auto ref=PreviewPlan::parse("script","85328,412,1");
  if(ref.cached() || !ref.record(412) || !ref.record(85328) || !ref.record(1) || ref.record(2))
    throw std::runtime_error("Missing reference solve");
  auto reject=[](auto f) {
    try { f(); }
    catch(const std::runtime_error&) { return; }
    throw std::runtime_error("Accepted malformed preview");
  };
  const auto rows=bytes.substr(0,2*sizeof(State));
  reject([&] { std::istringstream in(rows); PreviewPlan::bounded("right",&in,"--offset"); });
  for(auto code:{"picker","arms"})
    reject([&] { std::istringstream in(rows); PreviewPlan::bounded(code,&in,"--steer"); });
  const std::string pairs(10*sizeof(State),'\0');
  reject([] { PreviewPlan::bounded("measured",nullptr,"--measured"); });
  reject([&] { std::istringstream in(pairs); PreviewPlan::bounded("fixed",&in,"--measured"); });
  reject([&] { std::istringstream in(pairs); PreviewPlan::bounded("measured",&in,"--measured").apply(0,learned); });
  for(const auto& bad:{pairs.substr(1),pairs+"x",rows,bytes})
    reject([&] { std::istringstream in(bad); PreviewPlan::bounded("measured",&in,"--measured"); });
  for(int j:{0,6,13}) {
    std::string bad=pairs;
    const float value=j?.25f:std::numeric_limits<float>::infinity();
    bad.replace(9*sizeof(State)+j*sizeof(float),sizeof value,reinterpret_cast<const char*>(&value),sizeof value);
    reject([&] { std::istringstream in(bad); PreviewPlan::bounded("measured",&in,"--measured"); });
  }
  reject([] { PreviewPlan::bounded("base",nullptr,"--cross"); });
  reject([&] {
    std::istringstream in(bytes+bytes+bytes+bytes);
    PreviewPlan::bounded("base",&in,"--cross").apply(0,learned);
  });
  for(auto code:{"seat","axis","script","original",""})
    reject([&] { std::istringstream in(rows); PreviewPlan::bounded(code,&in,"--fixed-speed"); });
  reject([] { PreviewPlan::bounded("fixed",nullptr,"--fixed-speed"); });
  reject([&] { std::istringstream in(rows); PreviewPlan::bounded("fixed",&in,"--steer"); });
  reject([&] { std::istringstream in(bytes); PreviewPlan::bounded("fixed",&in,"--fixed-speed"); });
  reject([&] { std::istringstream in(rows); PreviewPlan::bounded("fixed",&in,"--fixed-speed").apply(0,learned); });
  reject([&] { std::istringstream in(rows); PreviewPlan::bounded("fixed",&in,"--fixed-speed").fixed_targets(3); });
  for(auto code:{"tangent","fresh","carry","raw","original"})
    reject([&] { std::istringstream in(rows); PreviewPlan::bounded(code,&in,"--steer"); });
  for(auto code:{"axis","tube","raw","fresh","carry"})
    reject([&] { std::istringstream in(rows); PreviewPlan::bounded(code,&in); });
  reject([&] { std::istringstream in(rows); PreviewPlan::bounded("original",&in,"--replan"); });
  reject([] { PreviewPlan::bounded("script",nullptr,"--replan"); });
  reject([] { PreviewPlan::bounded("tube",nullptr,"--steer"); });
  if(PreviewPlan::bounded("script",nullptr,"--steer").frames!=16)
    throw std::runtime_error("Unexpected script horizon");
  for(const auto& bad:{rows.substr(1),rows+"x",bytes})
    reject([&] { std::istringstream in(bad); PreviewPlan::bounded("tangent",&in); });
  for(auto code:{"script","001","111"})
    reject([&] { std::istringstream in(rows); PreviewPlan::bounded(code,&in); });
  reject([] { PreviewPlan::bounded("original",nullptr); });
  reject([&] { std::istringstream in(rows); PreviewPlan::bounded("tangent",&in).apply(4,learned); });
  for(auto code:{"","00","0001","0x1","script"})
    reject([&] { PreviewPlan::parse(code,std::nullopt); });
  reject([] { PreviewPlan::parse("111","1"); });
  for(auto counts:{"","0","-1","85329","1.5","1,",",1","1,1","1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17"})
    reject([&] { PreviewPlan::parse("script",counts); });
  const auto mixed=PreviewPlan::parse("001",std::nullopt);
  for(const auto& invalid:{bytes+"x",bytes.substr(1)})
    reject([&] { std::istringstream in(invalid); mixed.targets(in); });

  // The first prediction must match the earlier single-interval swap.
  // Each replan must be untouched even if it differs from the first one.
  std::istringstream pair(bytes),prefix(bytes.substr(0,sizeof script));
  const auto handoff=PreviewPlan::handoff(prefix);
  const auto control=PreviewPlan::parse("111",std::nullopt,1);
  const auto reference=PreviewPlan::parse("script","1,85328,90662,165328",1);
  const auto fine=PreviewPlan::parse("script","85328,106664,405328",4);
  if(handoff.frames!=16 || handoff.cached() || control.frames!=16 || reference.frames!=16 ||
     !reference.record(165328) || fine.frames!=16 || !fine.record(405328))
    throw std::runtime_error("Wrong handoff horizon");
  for(int frame:{0,4,8,12}) {
    auto prediction=learned;
    prediction[0][0]-=frame;
    const auto original=prediction;
    control.apply(frame,prediction);
    if(prediction!=original) throw std::runtime_error("Changed model control");
    handoff.apply(frame,prediction);
    if(prediction!=(frame?original:mixed.targets(pair)))
      throw std::runtime_error("Unexpected handoff targets");
  }
  for(auto code:{"000","001","011","script"})
    reject([&] { PreviewPlan::parse(code,std::nullopt,1); });
  for(auto counts:{"165329","1,2,3,4,5","1,1"})
    reject([&] { PreviewPlan::parse("script",counts,1); });
  reject([] { PreviewPlan::parse("script","405329",4); });
  reject([] { PreviewPlan::parse("111",std::nullopt,2); });
  for(const auto& invalid:{bytes,bytes.substr(1,sizeof script-1)})
    reject([&] { std::istringstream in(invalid); PreviewPlan::handoff(in); });
}
}
