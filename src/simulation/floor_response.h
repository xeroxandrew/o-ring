#pragma once
#include <mujoco/mujoco.h>
#include <cmath>
#include <initializer_list>
#include <memory>
#include <stdexcept>

namespace oring::policy {

// Use the longest step of this replay. MuJoCo clamps positive contact
// time constants below two steps, which would confound a timestep sweep.
inline void configure_floor(mjModel* m,int tau_us,double dt) {
  const double tau=tau_us*1e-6;
  if((tau_us!=300 && tau_us!=75 && tau_us!=26 && tau_us!=13) ||
     !(dt>0 && tau>=2*dt))
    throw std::runtime_error("Unsupported or underresolved floor response");
  const int plate=mj_name2id(m,mjOBJ_BODY,"plate");
  const int floor=mj_name2id(m,mjOBJ_GEOM,"groove_floor");
  if(plate<=0 || floor<0 || m->geom_bodyid[floor]!=plate || m->geom_type[floor]!=mjGEOM_BOX)
    throw std::runtime_error("Missing groove floor");
  auto* ref=m->geom_solref+mjNREF*floor;
  const bool original=m->geom_priority[floor]==0 && std::abs(ref[0]-.0003)<1e-15;
  const bool replay=tau_us!=300 && m->geom_priority[floor]==1 && ref[0]==tau;
  if(ref[1]!=1 || (!original && !replay))
    throw std::runtime_error("Unexpected initial floor response");
  if(tau_us==300) return;
  // Give only the floor precedence over the ring, as in the peel check.
  // The walls, pad patches, friction and damping ratio stay unchanged.
  m->geom_priority[floor]=1;
  ref[0]=tau;
}

inline void test_floor_response() {
  constexpr auto xml=R"(<mujoco><worldbody><body name="plate">
    <geom name="island" type="cylinder" size=".01225 .00135" solref=".0003 1"/>
    <geom name="groove_floor" type="box" size=".030 .023 .00265"
          friction=".45 .0001 .00001" solref=".0003 1" solimp=".95 .95 .001"/>
  </body></worldbody></mujoco>)";
  for(int tau:{300,75,26,13}) {
    char error[1024]{};
    std::unique_ptr<mjSpec,decltype(&mj_deleteSpec)> spec(
        mj_parseXMLString(xml,nullptr,error,sizeof(error)),mj_deleteSpec);
    if(!spec) throw std::runtime_error(error);
    std::unique_ptr<mjModel,decltype(&mj_deleteModel)> model(mj_compile(spec.get(),nullptr),mj_deleteModel);
    auto* m=model.get();
    if(!m) throw std::runtime_error("Invalid floor test fixture");
    auto reject=[&](int value,double dt) {
      try { configure_floor(m,value,dt); }
      catch(const std::runtime_error&) { return; }
      throw std::runtime_error("Accepted invalid floor response");
    };
    reject(25,6.25e-6);
    reject(13,12.5e-6);
    reject(tau,0);
    configure_floor(m,tau,6.25e-6);
    configure_floor(m,tau,6.25e-6);
    if(tau!=300) reject(300,6.25e-6);
    const int f=mj_name2id(m,mjOBJ_GEOM,"groove_floor"),w=mj_name2id(m,mjOBJ_GEOM,"island");
    if(f<0 || w<0 || m->geom_priority[f]!=(tau!=300) || m->geom_priority[w]!=0 ||
       std::abs(m->geom_solref[mjNREF*f]-tau*1e-6)>1e-15 || m->geom_solref[mjNREF*f+1]!=1 ||
       m->geom_solimp[mjNIMP*f]!=.95 || m->geom_friction[3*f]!=.45 || m->geom_solref[mjNREF*w]!=.0003)
      throw std::runtime_error("Changed the wrong floor contact property");
  }
}

}  // namespace oring::policy
