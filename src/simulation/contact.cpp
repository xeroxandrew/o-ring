// Press the assembled picker into the seated ring, slide along the groove and withdraw.
#include "../robotics/contact.h"
#include "../rendering/contact.h"

#include <iostream>
#include <memory>
#include <span>
#include <string_view>

namespace fs = std::filesystem;
namespace {
constexpr double load_threshold = 1e-7;  // N

// Limit the nominal elastic overlap to 2 um under 8 mN. In the
// elliptic cone the damping term also acts on slip velocity.
constexpr double stiffness = .008 / 2e-6;
constexpr double time_constant = .0003, damping_ratio = 1;
constexpr double tau = time_constant*damping_ratio;

double tip_impedance(double mass) {
  const double impedance = 1 - mass/(stiffness*tau*tau);
  if (!(impedance > 0 && impedance < 1)) throw std::runtime_error("Invalid patch mass");
  return impedance;
}

void split_compliance(std::span<mjContact*> contacts) {
  double deepest = 0, sum = 0;
  for (auto* c : contacts) {
    deepest = std::min(deepest,c->dist);
    sum += c->dist;
  }
  const double ratio = sum/deepest;
  for (auto* c : contacts) {
    const double impedance = 1 - (1-c->solimp[0])*ratio;
    if (!(impedance > 0 && impedance < 1)) throw std::runtime_error("Invalid shared stiffness");
    c->solimp[0] = c->solimp[1] = impedance;
    // Damping acts on velocity even as the shallower penetration
    // vanishes. Give each contact its share of the patch damping by
    // depth. Keep tau = time constant * damping ratio unchanged.
    const double fraction = std::max(1e-6,c->dist/deepest);
    c->solref[0] = time_constant/fraction;
    c->solref[1] = damping_ratio*fraction;
  }
}

void test_compliance() {
  for (int n : {48,96,192}) {
    const double mass = .001/n;
    for (int count : {1,2,6,10}) {
      std::vector<mjContact> patches(count);
      std::vector<mjContact*> contacts;
      for (int i = 0; i<count; ++i) {
        auto& c = patches[i];
        c.dist = -2e-6 * (i+1) / count;
        c.solimp[0] = tip_impedance(mass);
        contacts.push_back(&c);
      }
      split_compliance(contacts);
      auto force = [mass](const mjContact& c) {
        if (c.solimp[0] != c.solimp[1]) throw std::runtime_error("Nonuniform patch impedance");
        return -c.dist*mass / ((1-c.solimp[0])*tau*tau);
      };
      auto damping = [mass](const mjContact& c) {
        if (std::abs(c.solref[0]*c.solref[1]-tau) > 1e-12)
          throw std::runtime_error("Patch time scale changed");
        return 2*mass/((1-c.solimp[0])*c.solref[0]);
      };
      double total = 0, viscous = 0;
      for (const auto& c : patches) {
        total += force(c);
        viscous += damping(c);
      }
      if (std::abs(total-.008) > 1e-12)
        throw std::runtime_error("Static stiffness changed at a vertex");
      if (std::abs(viscous/(2*stiffness*tau*damping_ratio)-1) > 2e-6)
        throw std::runtime_error("Damping changed at a vertex");
    }
  }
}

// One short working end can span several capsules on the same crown.
// Share its compliance so the elastic sum is k * max(depth), continuous
// when any candidate leaves the patch.
// Preserve each contact, its velocity, friction cone and reaction on the rod.
void share_tip(const mjModel* m, mjData* d, int tool, const double* tip, double reach,
               std::vector<mjContact*>& contacts) {
  contacts.clear();
  for (int i=0; i<d->ncon; ++i) {
    auto& c = d->contact[i];
    const int side = c.flex[0]==0 ? 0 : (c.flex[1]==0 ? 1 : -1);
    if (side<0 || c.dist>=0 || c.efc_address<0) continue;
    const int geom = c.geom[1-side];
    if (geom<0 || m->geom_bodyid[geom]!=tool) continue;
    if (mju_dist3(tip,c.pos)>reach || std::abs(c.frame[2])<.9)
      throw std::runtime_error("Contact outside the working end or the crown");
    contacts.push_back(&c);
  }
  if (contacts.size()>1) split_compliance(contacts);
}

struct Load {
  double normal = 0, tangent = 0, overlap = 0;
  double strongest = 0;
  int element = -1;
  int patches = 0;
  bool strike = false;
};

Load measure(const mjModel* m, const mjData* d, int tool, int plate, bool smooth) {
  Load load;
  for (int i = 0; i < d->ncon; ++i) {
    const auto& c = d->contact[i];
    if (c.efc_address < 0) continue;
    if (!std::isfinite(c.dist)) throw std::runtime_error("Invalid contact");
    load.overlap = std::max(load.overlap, -c.dist);
    const int rigid = c.flex[0] == 0 ? 1 : (c.flex[1] == 0 ? 0 : -1);
    if (rigid < 0) {
      load.strike = true;  // Any rigid contact is unintended, including tool on plate.
      continue;
    }
    if (c.geom[rigid] < 0) throw std::runtime_error("Unexpected ring self-contact");
    const int body = m->geom_bodyid[c.geom[rigid]];
    if (body == plate) continue;
    if (body != tool) {
      load.strike = true;
      continue;
    }
    mjtNum f[6]{};
    mj_contactForce(m, d, i, f);
    const double drag = std::hypot(f[1], f[2]);
    if (!std::isfinite(f[0]) || !std::isfinite(drag) || f[0] < -1e-10 ||
        (smooth ? c.dim != 1 : (c.dim != 3 || std::abs(c.friction[0]-.70) > 1e-8)) ||
        drag > (smooth ? 0. : .70)*f[0] + 1e-8)
      throw std::runtime_error("Unexpected contact dimension, friction or force");
    // Sum magnitudes at the active patches. This is not a wrist wrench.
    load.normal += f[0];
    load.tangent += drag;
    load.patches += f[0] > load_threshold;
    if (f[0] > load.strongest) {
      load.strongest = f[0];
      load.element = c.elem[1-rigid];
    }
  }
  return load;
}

struct Trial {
  std::string plate, tool, mode;
  int mount, base;
  double top, pitch;
};

struct Sample {
  std::string row, trace;
  bool valid;
  int transfers, shared;
};

Sample simulate(const mjModel* m, mjData* d, const Trial& run, const fs::path& frames,
                oring::ContactViews* views) {
  mj_resetData(m,d);
  oring::ContactDrive arm(m,d,run.top,run.pitch,run.mode=="clear");
  const int nodes = m->flex_vertnum[0];
  const double dt = m->opt.timestep;
  auto ticks = [dt](double t){return int(std::lround(t/dt));};
  const int steps = ticks(.32);
  // Both generated meshes start on +X or half an edge past it. Track
  // the material at the initial -X bearing even when it bisects an edge.
  const int anchor = nodes/2;
  const bool half = std::abs(d->flexvert_xpos[3*anchor+1])>1e-9;
  if (half != (run.mode=="half")) throw std::runtime_error("Wrong mesh alignment");
  double peak = 0, overlap = 0, strain = 0, tracking = 0, deflection = 0;
  double hold = 0, slide = 0, drag = 0, slip = 0;
  int hits = 0, contact = 0, after = 0, max_patches = 0;
  int hold_missed = 0, slide_missed = 0;
  int previous = -1, transfers = 0, shared = 0;
  double first_gap_ms = -1, last_load_ms = -1;
  std::ostringstream trace;
  trace << std::setprecision(17)
        << "time_s,normal_n,tangent_n,tip_y_m,ring_y_m,deflection_m,overlap_m,tracking_m\n";
  std::vector<double> baseline(nodes/2);
  std::vector<mjContact*> contacts;
  // One cap diameter beyond the end of the straight probe or 2 mm hook.
  const double reach = (run.tool=="hook" ? .002 : 0) + .00032;
  for (int k=0; k<=steps; ++k) {
    const double t = k*dt;
    if (std::abs(d->time-t)>1e-9) throw std::runtime_error("Unexpected reset");
    if (k < steps) {
      arm.command(d);
      // The discrete solver regularizes the detected contacts in step 2.
      mj_step1(m,d);
      share_tip(m,d,run.mount,arm.point(d).data(),reach,contacts);
      mj_step2(m,d);
      arm.check(d);
    } else {
      mj_forward(m,d);
    }
    for (const auto& w : d->warning)
      if (w.number) throw std::runtime_error("Solver warning during stroke");

    // Position-dependent fields and contact forces after mj_step refer to
    // the input time. Sample the endpoint separately with mj_forward.
    const auto load = measure(m,d,run.mount,run.base,run.mode=="smooth");
    const auto tip = arm.point(d);
    const double error = arm.error(d,t);
    if (!std::isfinite(error)) throw std::runtime_error("Nonfinite tracking error");
    tracking = std::max(error,tracking);
    overlap = std::max(overlap,load.overlap);
    const bool active = load.normal > load_threshold;
    max_patches = std::max(max_patches,load.patches);
    if (active) last_load_ms = t*1000;
    hits += load.strike;
    if (k < steps) contact += active;
    if (k >= ticks(.30)) after += active;
    deflection = 0;
    for (int i=0; i<nodes; ++i) {
      const auto* p = d->flexvert_xpos + 3*i;
      const double e = d->flexedge_length[i]/m->flexedge_length0[i]-1;
      if (!std::isfinite(e)) throw std::runtime_error("Invalid strain");
      strain = std::max(strain,std::abs(e));
      if (i >= nodes/2) continue;
      const double span = mju_dist3(p,p+3*(nodes/2));
      if (!std::isfinite(span)) throw std::runtime_error("Invalid diameter");
      if (!k) baseline[i]=span;
      deflection = std::max(deflection,std::abs(span-baseline[i]));
    }
    peak = std::max(peak,deflection);
    const auto* marker = d->flexvert_xpos + 3*anchor+1;
    const double y = half ? .5*(marker[-3]+marker[0]) : *marker;
    if (k == ticks(.14)) slip = y-tip[1];
    if (k == ticks(.20)) slip += tip[1]-y;
    const bool missed = run.mode!="clear" && !active;
    if (missed && first_gap_ms<0 && k >= ticks(.12) && k < ticks(.20)) first_gap_ms = t*1000;
    if (k >= ticks(.12) && k < ticks(.14)) {
      hold_missed += missed;
      hold += load.normal;
    }
    if (k >= ticks(.14) && k < ticks(.20)) {
      // Track which adjacent segment carries the largest normal load.
      // Recontact after a gap is a separate event, not a transfer.
      if (active && previous >= 0 && previous != load.element) ++transfers;
      previous = active ? load.element : -1;
      shared += load.patches > 1;
      slide_missed += missed;
      slide += load.normal;
      drag += load.tangent;
    }
    if (k % ticks(.001) == 0)
      trace << t << ',' << load.normal << ',' << load.tangent << ',' << tip[1] << ',' << y
            << ',' << deflection << ',' << load.overlap << ',' << error << '\n';
    if (views && k < steps && k % ticks(.01) == 0)
      views->save(m,d,frames/(std::to_string(k/ticks(.01))+".ppm"),run.plate,run.tool,t,
                  load.normal,load.tangent,deflection,load.overlap);
  }
  hold /= ticks(.02);
  slide /= ticks(.06);
  drag /= ticks(.06);
  const bool expected = run.mode=="clear" ? contact==0 :
      (!hold_missed && !slide_missed && hold>1e-4 && slide>1e-4 &&
       (run.mode=="smooth" ? drag<1e-8 : drag>1e-5));
  const bool valid = expected && !after && !hits && overlap<5e-6 && strain<.05 && tracking<.00015;
  std::ostringstream row;
  row << std::setprecision(15) << run.plate << ',' << run.tool << ',' << run.mode << ','
      << nodes << ',' << dt << ',' << run.pitch << ',' << contact*dt*1000 << ',' << hits
      << ',' << hold << ',' << slide << ',' << drag << ',' << slip << ',' << peak << ','
      << deflection << ',' << overlap << ',' << strain << ',' << tracking << ','
      << first_gap_ms << ',' << hold_missed << ',' << slide_missed << ',' << last_load_ms << ','
      << after << ',' << max_patches << ',' << valid << '\n';
  return {row.str(),trace.str(),valid,transfers,shared};
}

void write(const fs::path& path, const std::string& data, bool append=false) {
  std::ofstream out;
  out.exceptions(std::ios::failbit | std::ios::badbit);
  out.open(path,append ? std::ios::app : std::ios::trunc);
  out << data;
  out.close();
}
} // namespace

int main(int argc,char** argv) try {
  if (argc==2 && std::string_view(argv[1])=="--test") {
    test_compliance();
    return 0;
  }
  if (argc!=6 && argc!=7) throw std::runtime_error("Usage: oring_contact scene.xml output A|B hook|probe case [frames]");
  const fs::path root(argv[2]);
  const std::string plate(argv[3]), tool(argv[4]), mode(argv[5]);
  const bool record = argc == 7;
  if ((plate!="A" && plate!="B") || (tool!="hook" && tool!="probe") ||
      (mode!="nominal" && mode!="clear" && mode!="smooth" && mode!="angle" && mode!="half"))
    throw std::runtime_error("Invalid development case");
  char error[2048]{};
  std::unique_ptr<mjModel,decltype(&mj_deleteModel)> model(
      mj_loadXML(argv[1],nullptr,error,sizeof(error)),mj_deleteModel);
  auto* m=model.get();
  if (!m || *error) throw std::runtime_error(*error ? error : "Station not loaded");
  const int mount = mj_name2id(m,mjOBJ_BODY,"left_tool");
  const int base = mj_name2id(m,mjOBJ_BODY,"plate");
  const int floor = mj_name2id(m,mjOBJ_GEOM,"groove_floor");
  if (mount<0 || base<0 || floor<0 || m->nflex!=1 || m->nu!=14 ||
      m->flex_vertnum[0]!=m->flex_edgenum[0] || m->flex_vertnum[0]%2 ||
      m->opt.timestep<.000025 || m->opt.timestep>.0001)
    throw std::runtime_error("Invalid loaded station");
  const double top = m->geom_pos[3*floor+2] + m->geom_size[3*floor+2] + 2*m->flex_radius[0];
  if (std::abs(top-(plate=="A"?.00883:.00833))>1e-9 ||
      m->body_geomnum[mount]!=(tool=="hook"?5:3))
    throw std::runtime_error("Mismatched plate or tool");
  // A point tool sees a node mass proportional to edge length. For constant
  // impedance, keep m_node / ((1-d) tau^2) fixed as the grid changes.
  // The supporting floor is distributed across the loop and stays unchanged.
  if (m->opt.cone != mjCONE_ELLIPTIC) throw std::runtime_error("Expected elliptic contact");
  const double impedance = tip_impedance(m->body_mass[m->flex_vertbodyid[0]]);
  for (int i=0; i<m->ngeom; ++i) {
    if (m->geom_bodyid[i]!=mount) continue;
    m->geom_priority[i]=1;
    m->geom_condim[i]=mode=="smooth" ? 1 : 3;
    m->geom_friction[3*i]=.70;
    m->geom_solref[mjNREF*i] = time_constant;
    m->geom_solref[mjNREF*i+1] = damping_ratio;
    mju_copy(m->geom_solimp+mjNIMP*i,m->flex_solimp,mjNIMP);
    m->geom_solimp[mjNIMP*i] = m->geom_solimp[mjNIMP*i+1] = impedance;
  }
  const Trial trial{plate,tool,mode,mount,base,top,mode=="angle"?50.:45.};
  std::unique_ptr<mjData,decltype(&mj_deleteData)> data(mj_makeData(m),mj_deleteData);
  if (!data) throw std::runtime_error("No state");
  std::unique_ptr<oring::ContactViews> views;
  const fs::path frames(record?argv[6]:"");
  if (record) {
    fs::create_directory(frames);
    views = std::make_unique<oring::ContactViews>(m);
  }
  const auto result=simulate(m,data.get(),trial,frames,views.get());
  if (record) {
    const auto replay=simulate(m,data.get(),trial,frames,nullptr);
    if (replay.trace!=result.trace || replay.row!=result.row ||
        replay.transfers!=result.transfers || replay.shared!=result.shared)
      throw std::runtime_error("Stroke changed after reset");
    write(root/"trajectory.csv",result.trace);
    std::ostringstream summary;
    summary << "{\"plate\":\"" << plate << "\",\"tool\":\"" << tool
            << "\",\"mujoco_version\":\"" << mj_versionString() << "\",\"duration_s\":0.32"
            << ",\"timestep_s\":" << m->opt.timestep << ",\"replay_identical\":true"
            << ",\"slide_transfers\":" << result.transfers << ",\"slide_shared_steps\":" << result.shared
            << ",\"screen_passed\":" << (result.valid?"true":"false") << "}\n";
    write(root/"summary.json",summary.str());
  }
  const auto csv=root/"contact.csv";
  if (!fs::exists(csv))
    write(csv,"plate,tool,case,nodes,dt_s,pitch_deg,contact_ms,plate_steps,hold_n,slide_n,drag_n,"
              "slip_m,peak_deflection_m,residual_m,overlap_m,peak_strain,tracking_m,first_gap_ms,"
              "hold_missed_steps,slide_missed_steps,last_load_ms,after_steps,max_patches,valid\n");
  write(csv,result.row,true);
  return 0;
} catch (const std::exception& e) {
  std::cerr << "Contact test failed: " << e.what() << '\n';
  return 2;
}
