// The inference process sees only three unannotated images and the joint state.
// Stop on a measured fault, then replay the same actions from a clean reset.
#include "../robotics/policy.h"
#include "../rendering/policy.h"
#include "../physics/policy.h"
#include <bit>
#include <cstdint>
#include <iostream>
#include <optional>

namespace fs=std::filesystem;
using namespace oring::policy;
namespace {
static_assert(sizeof(Chunk)==16*14*4 && std::endian::native==std::endian::little);

Chunk request(int frame,const State& q,const Cameras& views) {
  const uint32_t index=frame;
  std::cout.write(reinterpret_cast<const char*>(&index),sizeof index);
  std::cout.write(reinterpret_cast<const char*>(q.data()),sizeof q);
  for (auto& im:views.images) {
    if (im.size()!=640*360*3) throw std::runtime_error("Wrong camera shape");
    std::cout.write(reinterpret_cast<const char*>(im.data()),im.size());
  }
  Chunk actions;
  std::cout.flush();
  if (!std::cin.read(reinterpret_cast<char*>(&actions),sizeof actions))
    throw std::runtime_error("Incomplete action chunk");
  for (const auto& row:actions)
    for (float x:row) if (!std::isfinite(x)) throw std::runtime_error("Nonfinite target");
  return actions;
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

struct Result { std::string trace,metrics,pair; bool operator==(const Result&) const = default; };
Result run(mjModel* m,mjData* d,Cameras* cam,const fs::path& frames,const std::string& plate,
           const std::string& task,int window,int seed,std::vector<Chunk>& tape) {
  const bool probe=task=="guard_base" || task=="guard_half" || task=="guard_quarter";
  const bool prefix=task=="guard_prefix";
  const bool ring=task=="ring" || task=="hold" || probe || prefix;
  const int length=probe?1:prefix?19:task=="hold"?15:task=="mock"?45:ring?150:90;
  mj_resetData(m,d);
  std::optional<Extraction> seal;
  std::optional<Block> block;
  if(ring) seal.emplace(m,d,plate,task=="guard_half"?2:task=="guard_quarter"?4:1);
  else block.emplace(m,d);
  const double dt=m->opt.timestep;
  Joints drive(m,ring);
  drive.reset(d);
  const auto initial=drive.read(d);
  std::ostringstream trace,row;
  trace<<std::setprecision(17);
  row<<std::setprecision(17);
  std::string stop;
  int step=0,frame=0,bounds=0,slew=0;
  double moved[2]{},finger[2]{};
  for(;frame<length && stop.empty();++frame) {
    if(step!=tick(frame,dt)) throw std::runtime_error("Policy timing drift");
    mj_step1(m,d);
    const auto state=drive.read(d);
    if(cam) {
      cam->capture(d);
      cam->save(frames/(std::to_string(frame)+".ppm"),
                task+"   "+plate+"   seed "+std::to_string(seed)+"   window "+std::to_string(window)+
                "   "+std::to_string(frame)+" / "+std::to_string(length));
      if(frame%window==0) {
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
    const int last=tick(frame+1,dt);
    bool limited=false;
    for(;step<last && stop.empty();) {
      if(step!=tick(frame,dt)) mj_step1(m,d);
      drive.command(d,target,dt);
      limited|=drive.limited;
      if(ring) seal->prepare(d);
      mj_step2(m,d);
      if(ring) {
        seal->sample(d,step*dt);
        stop=seal->stop;
      } else {
        block->sample(m,d);
        stop=block->stop;
      }
      for(const auto& w:d->warning) if(w.number) stop="invalid_warning";
      ++step;
    }
    const auto after=drive.read(d);
    for(int i:{0,1}) {
      const int j=i*7;
      moved[i]=(i?-1:1)*(after[j]-initial[j]);
      finger[i]=(i?1:-1)*(after[j+6]-initial[j+6]);
    }
    bounds+=limited;
    slew+=drive.slewed;
    trace<<frame<<','<<tick(frame,dt)*dt<<','<<step*dt<<','<<limited<<','<<drive.slewed;
    for(auto v:{state,target,drive.applied(),after})
      for(float x:v) trace<<','<<x;
    trace<<'\n';
  }
  const std::string pair=ring?seal->stop_pair(d):"none";
  if(ring) {
    mj_fwdPosition(m,d);
    seal->finish(d);
  }
  bool success=false;
  if(stop.empty()) {
    if(task=="hold") success=seal->hits==128 && !seal->engaged;
    else if(task=="mock") success=moved[0]>.015 && moved[1]>.01 && finger[0]>.2 && finger[1]>.1;
    else if(task=="ring") success=seal->deposited;
    else if(probe || prefix) success=false;  // a replay prefix cannot qualify
    else if(task=="reach" || task=="demo_reach") success=block->reached;
    else if(task=="block" || task=="demo_block") success=block->lift;
    else if(task=="both" || task=="demo_both") success=block->coordinated;
    else throw std::runtime_error("Unknown task");
    stop=success?"success":"horizon";
  }
  if(cam && (task=="ring" || probe || prefix)) {
    // Freeze the terminal state for the viewer without advancing physics.
    cam->capture(d);
    cam->save(frames/(std::to_string(frame)+".ppm"),
              plate+"   seed "+std::to_string(seed)+"   window "+std::to_string(window)+
              "   "+stop+"   "+std::to_string(step*dt*1000)+" ms");
  }
  row<<task<<','<<frame<<','<<step<<','<<step*dt<<','<<dt<<','<<stop<<','<<success<<','
     <<bounds<<','<<slew<<','<<moved[0]<<','<<moved[1]<<','<<finger[0]<<','<<finger[1]<<','
     <<(block?block->nearest:0)<<','<<(block?block->highest:0)<<','<<(block && block->touched)<<','
     <<(ring && seal->engaged)<<','<<(ring && seal->lifted)<<','<<(ring && seal->retained)<<','
     <<(ring && seal->captured)<<','<<(ring && seal->cleared)<<','<<(ring && seal->arrived)<<','
     <<(ring && seal->released)<<','<<(ring && seal->deposited)<<','<<(ring?seal->hits:0)<<','
     <<(ring?seal->peak_n:0)<<','<<(ring?seal->overlap:0)<<','<<(ring?seal->gap:0);
  return {trace.str(),row.str(),pair};
}
}

int main(int argc,char** argv) try {
  if(argc==2 && std::string_view(argv[1])=="--test") {
    test_policy(); test_score(); return 0;
  }
  if(argc!=8) throw std::runtime_error("Expected scene work frames plate task window seed");
  const std::string plate=argv[4],task=argv[5];
  const int window=std::stoi(argv[6]),seed=std::stoi(argv[7]);
  if((plate!="A" && plate!="B") || (window!=16 && window!=4) || seed<0)
    throw std::runtime_error("Invalid policy run");
  char error[1024]{};
  std::unique_ptr<mjModel,decltype(&mj_deleteModel)> model(
      mj_loadXML(argv[1],nullptr,error,sizeof(error)),mj_deleteModel);
  if(!model || *error) throw std::runtime_error(*error ? error:"Missing scene");
  auto* m=model.get();
  std::unique_ptr<mjData,decltype(&mj_deleteData)> d(mj_makeData(m),mj_deleteData);
  if(!d) throw std::runtime_error("Missing policy state");
  Cameras cam(m);
  std::vector<Chunk> tape;
  auto sample=run(m,d.get(),&cam,argv[3],plate,task,window,seed,tape);
  if(sample!=run(m,d.get(),nullptr,argv[3],plate,task,window,seed,tape))
    throw std::runtime_error("Policy replay mismatch");
  const fs::path dir=argv[2];
  std::ofstream trace(dir/"states.csv"),out(dir/"result.csv"),pair(dir/"pair.txt");
  if(!(trace<<sample.trace) || !(out<<sample.metrics<<'\n') || !(pair<<sample.pair))
    throw std::runtime_error("Policy output");
  return 0;
} catch(const std::exception& e) {
  std::cerr<<e.what()<<'\n';
  return 1;
}
