#pragma once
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

  bool enabled() const { return !code.empty(); }
  bool mixed() const { return enabled() && code!="script" && code!="111"; }

  static PreviewPlan parse(std::string_view code,std::optional<std::string_view> counts) {
    PreviewPlan result{code,{}};
    if(code!="script") {
      if(counts || code.size()!=3 || code.find_first_not_of("01")!=std::string_view::npos)
        throw std::runtime_error("Invalid arm preview mask");
      return result;
    }
    if(!counts) throw std::runtime_error("Missing reference solves");
    // Up to eight masks for each of two adapters, all in frame zero.
    auto remaining=*counts;
    while(true) {
      const auto split=remaining.find(',');
      const auto token=remaining.substr(0,split);
      int step=0;
      const auto [end,error]=std::from_chars(token.data(),token.data()+token.size(),step);
      if(error!=std::errc{} || end!=token.data()+token.size() || step<1 || step>85328 ||
         result.stops.size()==16 || result.record(step))
        throw std::runtime_error("Invalid reference solve");
      result.stops.push_back(step);
      if(split==std::string_view::npos) return result;
      remaining.remove_prefix(split+1);
    }
  }

  bool record(int step) const {
    return std::find(stops.begin(),stops.end(),step)!=stops.end();
  }

  // Keep the whole learned prediction, replacing only the selected arm
  // angles. In particular, preserve both clip channels at every knot.
  Chunk targets(std::istream& in) const {
    if(!mixed()) throw std::runtime_error("Expected a mixed preview mask");
    const auto script=read_chunk(in);
    auto learned=read_chunk(in);
    if(in.peek()!=std::char_traits<char>::eof() || !in.eof() || in.bad())
      throw std::runtime_error("Unexpected preview data");
    for(int k=0;k<3;++k) if(code[k]=='0')
      for(int j=0;j<14;++j) if(j%7!=6) learned[k][j]=script[k][j];
    return learned;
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

inline void test_preview() {
  Chunk script{},learned{};
  for(int k=0;k<16;++k) for(int j=0;j<14;++j) {
    script[k][j]=1+14*k+j;
    learned[k][j]=-script[k][j];
  }
  std::string bytes(reinterpret_cast<const char*>(&script),sizeof script);
  bytes.append(reinterpret_cast<const char*>(&learned),sizeof learned);
  for(std::string_view code:{"000","001","010","011","100","101","110","111"}) {
    const auto plan=PreviewPlan::parse(code,std::nullopt);
    if(plan.mixed()!=(code!="111")) throw std::runtime_error("Wrong preview input mode");
    std::istringstream in(bytes);
    const auto chunk=plan.mixed()?plan.targets(in):learned;
    for(int k=0;k<16;++k) for(int j=0;j<14;++j) {
      const bool replace=k<3 && code[k]=='0' && j!=6 && j!=13;
      if(chunk[k][j]!=(replace?script:learned)[k][j])
        throw std::runtime_error("Changed clip, tail or wrong arm target");
    }
  }
  const auto ref=PreviewPlan::parse("script","85328,412,1");
  if(ref.mixed() || !ref.record(412) || !ref.record(85328) || !ref.record(1) || ref.record(2))
    throw std::runtime_error("Missing reference solve");
  auto reject=[](auto f) {
    try { f(); }
    catch(const std::runtime_error&) { return; }
    throw std::runtime_error("Accepted malformed preview");
  };
  for(auto code:{"","00","0001","0x1","script"})
    reject([&] { PreviewPlan::parse(code,std::nullopt); });
  reject([] { PreviewPlan::parse("111","1"); });
  for(auto counts:{"","0","-1","85329","1.5","1,",",1","1,1","1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17"})
    reject([&] { PreviewPlan::parse("script",counts); });
  const auto mixed=PreviewPlan::parse("001",std::nullopt);
  for(const auto& invalid:{bytes+"x",bytes.substr(1)})
    reject([&] { std::istringstream in(invalid); mixed.targets(in); });
}
}
