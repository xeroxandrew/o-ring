#pragma once
#include "handoff_guards.h"
#include "slides.h"
#include <algorithm>
#include <charconv>
#include <optional>
#include <vector>

namespace oring::policy {

// Each bit selects the source of one entire arm target. The script is
// also run separately with its own grippers to measure reference poses.
struct PreviewPlan {
  std::string_view code;
  std::vector<int> stops;
  int frames=0;
  std::optional<Chunk> start;

  // One-interval swaps use saved predictions. For the longer handoff
  // the model must see its own observations again at frames 4, 8 and 12.
  static constexpr int handoff_frames=16;
  bool enabled() const { return frames!=0; }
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

  // The live controller gets just two rows of the verified handoff.
  // The separate script client supplies all of its own requests.
  static PreviewPlan bounded(std::string_view code,std::istream* in) {
    PreviewPlan result{code,{},handoff_frames,{}};
    if(code=="script" && !in) return result;
    if((code!="original" && code!="tangent") || !in)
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

  void apply(int frame,Chunk& prediction,const Chunk* previous=nullptr) const {
    if(code=="original" || code=="tangent") {
      if(!start || frame<0 || frame>=handoff_frames || frame%4 || (frame && !previous))
        throw std::runtime_error("Missing handoff history");
      if(frame && code=="original") return;
      // The preceding segment ended at knot 4 with a tangent set by
      // knots 3, 4 and 5. Keep that endpoint and its forward neighbour.
      // Both clips take the new prediction immediately.
      for(int i=0;i<2;++i) for(int arm:{0,7}) {
        const auto& q=frame?(*previous)[4+i]:(*start)[i];
        std::copy_n(q.begin()+arm,6,prediction[i].begin()+arm);
      }
      if(code=="tangent") limit_strides(prediction,true,*start);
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

inline void test_preview() {
  test_bounded_handoff();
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
