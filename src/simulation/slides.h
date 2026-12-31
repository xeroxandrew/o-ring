#pragma once
#include "../robotics/policy.h"
#include <iomanip>
#include <sstream>
#include <string_view>

namespace oring::policy {

enum class SlideMode { off, live, mixed };

inline Chunk read_chunk(std::istream& in) {
  Chunk actions;
  if(!in.read(reinterpret_cast<char*>(&actions),sizeof actions))
    throw std::runtime_error("Incomplete action chunk");
  for(const auto& row:actions)
    for(float x:row) if(!std::isfinite(x)) throw std::runtime_error("Nonfinite target");
  return actions;
}

// Choose both arms, left clip and right clip independently. Mix before
// interpolation so the preview uses the same sources as the executed knots.
inline Chunk slide_targets(std::istream& in,std::string_view mask) {
  if(mask.size()!=3 || mask.find_first_not_of("01")!=std::string_view::npos)
    throw std::runtime_error("Invalid slide mask");
  auto mixed=read_chunk(in);
  const auto continued=read_chunk(in);
  if(in.peek()!=std::char_traits<char>::eof() || !in.eof() || in.bad())
    throw std::runtime_error("Unexpected slide data");
  for(int i=0;i<16;++i)
    for(int j=0;j<14;++j)
      if(mask[j==6?1:j==13?2:0]=='1') mixed[i][j]=continued[i][j];
  return mixed;
}

inline void test_slide_targets() {
  Chunk first{},second{};
  for(int i=0;i<16;++i) for(int j=0;j<14;++j) {
    first[i][j]=1+i*14+j;
    second[i][j]=-first[i][j];
  }
  std::string raw(reinterpret_cast<const char*>(&first),sizeof first);
  raw.append(reinterpret_cast<const char*>(&second),sizeof second);
  for(std::string mask:{"000","001","010","011","100","101","110","111"}) {
    std::istringstream in(raw);
    auto expected=mask[0]=='1'?second:first;
    for(int i=0;i<16;++i) {
      expected[i][6]=(mask[1]=='1'?second:first)[i][6];
      expected[i][13]=(mask[2]=='1'?second:first)[i][13];
    }
    if(slide_targets(in,mask)!=expected) throw std::runtime_error("Incorrect slide source");
  }
  auto reject=[](const std::string& bytes,std::string_view mask) {
    std::istringstream in(bytes);
    try { slide_targets(in,mask); }
    catch(const std::runtime_error&) { return; }
    throw std::runtime_error("Accepted malformed slide input");
  };
  for(auto mask:{"00","0000","102"}) reject(raw,mask);
  reject(raw+"x","111");
  reject(raw.substr(1),"000");
  // Reject nonfinite input even in an unused source beyond the preview.
  const float bad=std::numeric_limits<float>::quiet_NaN();
  raw.replace(raw.size()-sizeof bad,sizeof bad,reinterpret_cast<const char*>(&bad),sizeof bad);
  reject(raw,"000");
}

class SlideTrace {
  struct Axis {
    int joint,q,v,motor;
    double lower,upper,minimum,maximum,min_time=0,max_time=0;
  };
  static constexpr const char* names[]={"left_outer","left_inner","right_outer","right_inner"};
  std::array<Axis,4> axes{};
  std::ostringstream rows;

 public:
  SlideTrace(const mjModel* m,const mjData* d) {
    rows<<std::setprecision(17)
        <<"step,time_s,left_ref,right_ref,left_tip_n,left_heel_n,right_tip_n,right_heel_n";
    for(int i=0;i<4;++i) {
      const std::string id=names[i],name=id+"_slide";
      const int j=mj_name2id(m,mjOBJ_JOINT,name.c_str());
      const int a=mj_name2id(m,mjOBJ_ACTUATOR,(name+"_open").c_str());
      if(j<0 || a<0 || !m->jnt_limited[j]) throw std::runtime_error("Missing bounded slide");
      const int q=m->jnt_qposadr[j],v=m->jnt_dofadr[j];
      axes[i]={j,q,v,a,m->jnt_range[2*j],m->jnt_range[2*j+1],d->qpos[q],d->qpos[q]};
      rows<<','<<id<<"_m,"<<id<<"_m_s,"<<id<<"_n";
    }
    rows<<'\n';
  }

  // Positions and velocities are post-step. The references and forces
  // belong to the solve just completed. Reset has no force sample.
  void sample(const mjData* d,int step,double t,const Joints& drive,
              const std::array<double,4>& loads,bool record) {
    for(auto& a:axes) {
      const double q=d->qpos[a.q];
      if(q<a.minimum) { a.minimum=q; a.min_time=t; }
      if(q>a.maximum) { a.maximum=q; a.max_time=t; }
    }
    if(!record) return;
    const auto ref=drive.applied();
    rows<<step<<','<<t<<','<<ref[6]<<','<<ref[13];
    for(double n:loads) rows<<','<<n;
    for(const auto& a:axes)
      rows<<','<<d->qpos[a.q]<<','<<d->qvel[a.v]<<','<<(step?d->actuator_force[a.motor]:0);
    rows<<'\n';
  }

  std::string trace() const { return rows.str(); }

  std::string extrema(const mjData* d,int stopped_slide) const {
    std::ostringstream out;
    out<<std::setprecision(17)<<"slide,lower_m,upper_m,min_m,min_s,max_m,max_s,limit\n";
    for(int i=0;i<4;++i) {
      const auto& a=axes[i];
      const char* limit=a.joint!=stopped_slide?"none":d->qpos[a.q]<=a.lower?"lower":"upper";
      out<<names[i]<<','<<a.lower<<','<<a.upper<<','<<a.minimum<<','<<a.min_time
         <<','<<a.maximum<<','<<a.max_time<<','<<limit<<'\n';
    }
    return out.str();
  }
};
}
