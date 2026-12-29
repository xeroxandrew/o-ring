#pragma once
#include "blade.h"
#include <map>
#include <ostream>
#include <tuple>

namespace oring::extraction {
inline bool shallow_sweep(std::string_view name) {
  return name=="depth" || name=="refine" || name=="threshold" || name=="damping";
}

inline std::string_view recorded_case(std::string_view name) {
  if (name=="depth") return "out_raised";
  if (name=="refine") return "raised";
  if (name=="threshold") return "in_raised";
  if (name=="damping") return "z50";
  return "nominal";
}

inline size_t shallow_count(std::string_view name) {
  if (name=="depth") return 2*21+3;
  if (name=="refine") return 1+2*21;
  if (name=="threshold") return 1+12+3;
  if (name=="damping") return 5*(4+2);
  throw std::runtime_error("Unknown shallow sweep");
}

// Validate the worker's schedule by physical input. Together with unique
// keys and the expected count this checks the entire grid, in any order.
inline bool shallow_case(std::string_view name,std::string_view mode,int n,double dt) {
  const auto p=setting(mode);
  if (n!=96 && n!=192) return false;
  if (name=="damping") {
    if (n!=96) return false;
    if (mode.starts_with("out_z")) return dt==50e-6 || dt==12.5e-6;
    return mode.starts_with("z") &&
           (dt==50e-6 || dt==25e-6 || dt==12.5e-6 || dt==6.25e-6);
  }
  if (mode.find('z')!=std::string_view::npos || p.depth > -35 || p.depth < -50) return false;
  if (name=="depth") return dt==50e-6 || (n==192 && dt==25e-6 && p.depth==-50);
  if (n!=96) return false;
  if (dt==50e-6) return mode==recorded_case(name);
  if (name=="refine") return dt==25e-6 || dt==12.5e-6;
  return name=="threshold" && dt==6.25e-6 &&
         (std::fmod(p.depth,5)==0 || p.depth==(p.radial>0 ? -37.5 : -42.5));
}

// Do not interpolate a crossing or use numerical failures as slip data.
struct DepthRange {
  double last_pass=-1,first_fail=-1;
  int samples=0;
  bool valid=true;

  void add(double above,bool clean,bool held) {
    ++samples;
    if (!clean) valid=false;
    else if (held) last_pass=std::max(last_pass,above);
    else if (first_fail<0 || above<first_fail) first_fail=above;
  }
  bool bracketed() const { return valid && last_pass>=0 && first_fail>last_pass; }
};

using Grid=std::tuple<double,int,double>;  // radial error, nodes, timestep
inline void write_brackets(std::ostream& out,const std::map<Grid,DepthRange>& ranges) {
  out<<",\"brackets\":[";
  bool first=true;
  for (const auto& [grid,b]:ranges) {
    if (b.samples<2) continue;
    const auto [radial,n,dt]=grid;
    if (!first) out<<',';
    first=false;
    out<<"{\"radial_um\":"<<radial<<",\"nodes\":"<<n<<",\"dt_s\":"<<dt
       <<",\"samples\":"<<b.samples<<",\"bracketed\":"<<b.bracketed();
    if (b.bracketed()) out<<",\"last_pass_um\":"<<b.last_pass<<",\"first_fail_um\":"<<b.first_fail;
    out<<'}';
  }
  out<<']';
}

inline void test_shallow() {
  DepthRange b;
  b.add(45,true,false);
  b.add(40,true,true);
  b.add(42.5,true,true);
  if (!b.bracketed() || b.first_fail!=45 || b.last_pass!=42.5)
    throw std::runtime_error("Incorrect shallow limit");
  auto failed=b;
  failed.add(37.5,false,false);
  b.add(47.5,true,true);
  if (failed.bracketed() || b.bracketed() ||
      shallow_case("threshold","in_up37p5",96,6.25e-6) ||
      !shallow_case("threshold","out_up37p5",96,6.25e-6) ||
      !shallow_case("depth","in_raised",192,25e-6) ||
      shallow_case("refine","raised",192,25e-6) ||
      shallow_case("damping","raised",96,50e-6))
    throw std::runtime_error("Shallow sweep accepted invalid data");
}
}  // namespace oring::extraction
