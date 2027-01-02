#pragma once
#include <algorithm>
#include <array>
#include <charconv>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>

namespace oring::policy {

// A script follows the original preview through the entire command
// containing the later stop. Keep both exact stop solves for comparison.
struct PathPlan {
  bool enabled=false;
  int frames=0;
  std::array<int,2> stops{};

  static PathPlan script(std::string_view frames,std::string_view first,std::string_view second) {
    auto count=[](std::string_view s) {
      int value=0;
      const auto [end,error]=std::from_chars(s.data(),s.data()+s.size(),value);
      if(error!=std::errc{} || end!=s.data()+s.size() || value<=0)
        throw std::runtime_error("Expected a positive path count");
      return value;
    };
    return {true,count(frames),{count(first),count(second)}};
  }

  bool ends_in(int begin,int end) const {
    const int stop=std::max(stops[0],stops[1]);
    return begin<stop && stop<=end;
  }

  // step is the zero-based solve index. The first sample therefore has
  // time zero and completed count one. Keep both sides of each frame edge.
  bool record(int frame,int step,int begin,int end,bool stopped,int subdivisions=1) const {
    const int period=frame==0?32*std::max(16,subdivisions):(frame<4?32:160)*subdivisions;
    return stopped || (step-begin)%period==0 || step+1==end ||
           step+1==stops[0] || step+1==stops[1];
  }
};

inline void path_header(std::ostream& out) {
  out<<std::setprecision(17)<<"step,t_s";
  for(auto side:{"left_","right_"})
    for(auto name:{"x_m","y_m","z_m","qw","qx","qy","qz",
                   "tip_x_m","tip_y_m","tip_z_m","heel_x_m","heel_y_m","heel_z_m",
                   "tip_min_m","shaft_min_m","allowance_m","margin_m","tip_n","heel_n"})
      out<<','<<side<<name;
  out<<'\n';
}

inline void test_paths() {
  std::ostringstream out;
  path_header(out);
  const auto header=out.str();
  if(!header.starts_with("step,t_s,left_x_m,") || !header.ends_with(",right_heel_n\n") ||
     std::count(header.begin(),header.end(),',')!=39)
    throw std::runtime_error("Incorrect tool path columns");
  for(auto invalid:{"0","-1","32.5","1x","2147483648",""}) {
    try { PathPlan::script("1",invalid,"1"); }
    catch(const std::runtime_error&) { continue; }
    throw std::runtime_error("Accepted a malformed path count");
  }
  const auto p=PathPlan::script("2","85349","100");
  if(!p.ends_in(85328,90662) || p.ends_in(0,85328) || p.ends_in(85349,90662) ||
     !p.record(0,0,0,85328,false) || !p.record(0,99,0,85328,false) ||
     p.record(0,100,0,85328,false) || !p.record(0,512,0,85328,false) ||
     !p.record(0,85327,0,85328,false) || !p.record(1,85328,85328,90662,false) ||
     !p.record(1,85348,85328,90662,false) || !p.record(1,85360,85328,90662,false) ||
     p.record(4,32,0,5333,false) || !p.record(4,160,0,5333,false) ||
     !p.record(4,42,0,5333,true) || !PathPlan::script("1","1","1").ends_in(0,1))
    throw std::runtime_error("Incorrect tool path sample grid");
  const PathPlan fine{true};
  if(fine.record(0,512,0,170656,false,32) || !fine.record(0,1024,0,170656,false,32))
    throw std::runtime_error("Changed refined frame-zero path cadence");
  if(!fine.record(0,512,0,85328,false,4) || fine.record(1,85360,85328,106664,false,4) ||
     !fine.record(1,85456,85328,106664,false,4) || !fine.record(1,106663,85328,106664,false,4) ||
     fine.record(4,160,0,21332,false,4) || !fine.record(4,640,0,21332,false,4) ||
     !fine.record(4,161,0,21332,true,4))
    throw std::runtime_error("Incorrect refined handoff sample grid");
}
}
