// Generate a standalone MJCF fixture or the asset and worldbody sections for the station.
#include "variation.h"
#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <numbers>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>

namespace {
using std::numbers::pi;

// SI units. The nominal ring rests on the floor of the annular groove.
constexpr double half_x = .030, half_y = .023, top = .008;
constexpr double inner = .01225, outer = .01625, nominal_radius = .01426, section = .001765;
// Hold the nominal 1 g mass and cross-section constant across variants.
constexpr double mass = .001;

void rim(std::ostream& out, double depth) {
  // Split at the four corners so each convex prism ends on a single plate edge.
  const double corner = std::atan2(half_y, half_x);
  std::array<double, 129> angle{};
  for (int i = 0; i < 13; ++i) angle[i] = corner * i / 13;
  for (int i = 0; i <= 19; ++i) angle[13+i] = corner + (pi/2 - corner) * i / 19;
  for (int i = 33; i < 64; ++i) angle[i] = pi - angle[64-i];
  for (int i = 64; i <= 128; ++i) angle[i] = pi + angle[i-64];

  // Balance the inward chord and outward vertex errors at the groove wall.
  const double wall = 2 * outer / (1 + std::cos(corner / 26));
  for (int i = 0; i < 128; ++i) {
    out << "    <mesh name=\"rim_" << i << "\" vertex=\"";
    for (double z : {0.0, depth}) {
      for (double a : {angle[i], angle[i+1]}) {
        const double x = std::cos(a), y = std::sin(a);
        const double edge = 1 / std::max(std::abs(x)/half_x, std::abs(y)/half_y);
        for (double r : {wall, edge}) out << r*x << ' ' << r*y << ' ' << z << ' ';
      }
    }
    out << "\"/>\n";
  }
}

void ring(std::ostream& out, int n, double z, bool half,
          const oring::variation::Spec& spec, const std::string& contact) {
  // Approximate axial compliance by matching the static extension to F L / EA.
  const double radius = nominal_radius + spec.radius_delta_um * 1e-6;
  const double length = 2 * radius * std::sin(pi / n);
  const double stiffness = spec.young_pa * pi * (section * section) / length;
  constexpr double timeconst = .00025;
  const double d = 1 - (mass / (2*n)) / (timeconst * timeconst * stiffness);
  out << R"(    <flexcomp name="ring" type="direct" dim="1" point=")";
  for (int i = 0; i < n; ++i) {
    const double a = 2 * pi * (i + (half ? .5 : 0)) / n;
    out << radius * std::cos(a) << ' ' << radius * std::sin(a) << ' ' << z << ' ';
  }
  out << "\" element=\"";
  for (int i = 0; i < n; ++i) out << i << ' ' << (i+1)%n << ' ';
  // Adjacent capsules overlap. These calibration trials use an unfolded loop.
  out << "\" radius=\"" << section << "\" mass=\"" << mass << "\" rgba=\".055 .068 .075 1\">\n"
      << "      <contact selfcollide=\"none\" " << contact << "/>\n"
      << "      <edge equality=\"true\" solref=\"" << timeconst << " 1\" solimp=\""
      << std::setprecision(17) << d << ' ' << d << " .001\"/>\n"
      << "      <elasticity young=\"" << spec.young_pa << "\" poisson=\".45\" damping=\".0002\"/>\n"
      << "    </flexcomp>\n";
}

std::string fixture(std::string_view plate, int n, double dt, std::string_view mode = {}) {
  if (plate != "A" && plate != "B") throw std::invalid_argument("Expected development plate A or B");
  if (n != 48 && n != 96 && n != 144 && n != 192) throw std::invalid_argument("Expected 48, 96, 144 or 192 nodes");
  if (dt != .0001 && dt != .00005 && dt != .000025 && dt != .0000125 &&
      dt != .00000625 && dt != .000003125)
    throw std::invalid_argument("Expected timestep of 100, 50, 25, 12.5, 6.25 or 3.125 microseconds");
  const bool half = mode == "half";
  const auto* variation = oring::variation::find(mode);
  if (!mode.empty() && !half && (!variation || n != 96 || dt != .000025))
    throw std::invalid_argument("Expected a known stress case at 96 nodes and 25 microseconds");
  const auto& spec = variation ? *variation : oring::variation::nominal;
  std::ostringstream properties;
  properties << "friction=\"" << spec.friction
             << R"( 0.0001 0.00001" solref="0.0003 1" solimp="0.95 0.95 0.001")";
  const auto contact = properties.str();
  const double depth = plate == "A" ? .00270 : .00320;
  const double floor = top - depth;
  std::ostringstream out;
  out << std::setprecision(13) << "<mujoco model=\"seal_" << plate << "\">\n"
      << "  <option integrator=\"discrete\" solver=\"Newton\" cone=\"elliptic\" timestep=\"" << dt << "\"/>\n"
      << "  <asset>\n"
      << R"(    <material name="aluminum" rgba=".64 .68 .72 1" specular=".42" shininess=".32"/>)" << '\n';
  rim(out, depth);
  out << "  </asset>\n  <worldbody>\n    <body name=\"plate\">\n";
  const std::string surface = std::string("\" material=\"aluminum\" ") + contact + "/>\n";
  out << R"(      <geom name="groove_floor" type="box" size=")" << half_x << ' ' << half_y << ' '
      << floor/2 << "\" pos=\"0 0 " << floor/2 << surface
      << R"(      <geom name="island" type="cylinder" size=")" << inner << ' ' << depth/2
      << "\" pos=\"0 0 " << floor + depth/2 << surface;
  for (int i = 0; i < 128; ++i)
    out << "      <geom name=\"rim_" << i << "\" type=\"mesh\" mesh=\"rim_" << i
        << "\" pos=\"0 0 " << floor << surface;
  out << "    </body>\n";
  ring(out, n, floor + section, half, spec, contact);
  out << "  </worldbody>\n</mujoco>\n";
  return out.str();
}

template <typename T>
T number(std::string_view s) {
  T value{};
  const auto [end, error] = std::from_chars(s.data(), s.data() + s.size(), value);
  if (error != std::errc{} || end != s.data() + s.size()) throw std::invalid_argument("Invalid number");
  return value;
}

// Check the coordinates as serialized, including rounding at mesh boundaries.
std::istringstream values(const std::string& xml, const std::string& prefix) {
  const auto start = xml.find(prefix);
  if (start == std::string::npos) throw std::runtime_error("Missing " + prefix);
  const auto begin = start + prefix.size();
  return std::istringstream(xml.substr(begin, xml.find('"', begin) - begin));
}

void check_rim(const std::string& xml, double depth) {
  struct Point { double x, y, z; };
  std::array<std::array<Point, 8>, 128> sectors{};
  int count = 0;
  for (auto p = xml.find("<mesh "); p != std::string::npos; p = xml.find("<mesh ", p+1)) ++count;
  if (count != 128) throw std::runtime_error("Incorrect sector count");
  for (int i = 0; i < 128; ++i) {
    const auto name = "rim_" + std::to_string(i);
    auto vertices = values(xml, "<mesh name=\"" + name + "\" vertex=\"");
    for (auto& p : sectors[i]) {
      if (!(vertices >> p.x >> p.y >> p.z)) throw std::runtime_error("Incomplete prism");
    }
    if (xml.find("<geom name=\"" + name + "\" type=\"mesh\" mesh=\"" + name + "\"") == std::string::npos)
      throw std::runtime_error("Missing rim geometry");
  }
  for (int i = 0; i < 128; ++i) {
    const auto& s = sectors[i];
    const auto& t = sectors[(i+1)%128];
    for (int j = 0; j < 4; ++j) {
      if (s[j].z != 0 || s[j+4].z != depth || s[j].x != s[j+4].x || s[j].y != s[j+4].y)
        throw std::runtime_error("Incorrect prism height");
      if (j < 2 && std::hypot(s[j+2].x - t[j].x, s[j+2].y - t[j].y) > 1e-12)
        throw std::runtime_error("Gap in plate");
    }
    for (auto p : {s[1], s[3]})
      if (std::abs(std::max(std::abs(p.x)/.030, std::abs(p.y)/.023) - 1) > 1e-12)
        throw std::runtime_error("Incorrect plate outline");
    const Point mid{(s[0].x+s[2].x)/2, (s[0].y+s[2].y)/2, 0};
    for (auto p : {s[0], mid, s[2]})
      if (std::abs(std::hypot(p.x, p.y) - .01625) >= 2.7e-6)
        throw std::runtime_error("Groove wall error");
  }
}

void check_ring(std::string_view plate, int n, double dt, std::string_view mode) {
  const auto xml = fixture(plate, n, dt, mode);
  const bool half = mode == "half";
  const auto* variation = oring::variation::find(mode);
  const auto& spec = variation ? *variation : oring::variation::nominal;
  const double radius = nominal_radius + spec.radius_delta_um * 1e-6;
  double timestep;
  if (!(values(xml, "timestep=\"") >> timestep) || timestep != dt)
    throw std::runtime_error("Incorrect timestep");
  if (xml.find("<pin") != std::string::npos || xml.find("selfcollide=\"none\"") == std::string::npos ||
      xml.find("radius=\"0.001765\" mass=\"0.001\"") == std::string::npos ||
      radius * std::cos(pi/n) - section <= inner || radius + section >= outer - 2.7e-6)
    throw std::runtime_error("Incorrect ring dimensions, clearance or constraints");
  auto points = values(xml, "point=\""), edges = values(xml, "element=\"");
  for (int i = 0; i < n; ++i) {
    double x, y, z;
    int a, b;
    const double angle = (2*i + int(half)) * pi / n;
    if (!(points >> x >> y >> z) || !(edges >> a >> b) || a != i || b != (i+1)%n ||
        std::hypot(x - radius*std::cos(angle), y - radius*std::sin(angle)) > 1e-12 ||
        std::abs(z + section - .008 - (plate == "A" ? .00083 : .00033)) > 1e-12)
      throw std::runtime_error("Incorrect ring topology, phase or exposure");
  }
  std::string extra;
  if (points >> extra || edges >> extra) throw std::runtime_error("Duplicate seam");

  // Both sides of the groove contact must carry the same sliding friction.
  int surfaces = 0;
  constexpr std::string_view key = "friction=\"";
  for (auto p = xml.find(key); p != std::string::npos; p = xml.find(key,p+1)) {
    double mu, torsion, rolling;
    const auto begin = p + key.size();
    std::istringstream friction(xml.substr(begin, xml.find('"', begin) - begin));
    if (!(friction >> mu >> torsion >> rolling) || mu != spec.friction ||
        torsion != .0001 || rolling != .00001)
      throw std::runtime_error("Incorrect groove or ring friction");
    ++surfaces;
  }
  if (surfaces != 131) throw std::runtime_error("Missing groove or ring surface");
  double young, d, upper;
  if (!(values(xml, "<elasticity young=\"") >> young) || young != spec.young_pa ||
      !(values(xml, "<edge equality=\"true\" solref=\"0.00025 1\" solimp=\"") >> d >> upper) ||
      d != upper || !(d > 0 && d < 1))
    throw std::runtime_error("Invalid axial material");
  const double k = mass/(2*n*(1-d)*.00025*.00025);
  const double area = pi * section * section;
  if (std::abs(k * 2 * radius * std::sin(pi/n) / area - young) > 1e-6*young)
    throw std::runtime_error("Axial compliance differs from the chosen modulus");
}

void test() {
  std::array<int, 5> totals{};
  int index = 0;
  for (const auto& spec : oring::variation::cases) {
    if (spec.mode != "stress" + std::to_string(++index) || oring::variation::find(spec.mode) != &spec ||
        std::abs(spec.radius_delta_um) != 4 || std::abs(spec.young_pa-3e6) != 90000 ||
        (spec.friction != .43 && spec.friction != .47) ||
        std::abs(spec.base_delta_um) != 4 || std::abs(spec.jaw_delta_um) != 2)
      throw std::runtime_error("Invalid stress design");
    totals[0] += spec.radius_delta_um;
    totals[1] += spec.young_pa > 3e6 ? 1 : -1;
    totals[2] += spec.friction > .45 ? 1 : -1;
    totals[3] += spec.base_delta_um;
    totals[4] += spec.jaw_delta_um;
  }
  if (index != 4 || totals != std::array<int, 5>{} || oring::variation::find("half"))
    throw std::runtime_error("Unbalanced stress design");
  for (std::string_view plate : {"A", "B"}) {
    check_rim(fixture(plate, 48, .0001), plate == "A" ? .0027 : .0032);
    for (int n : {48, 96, 144, 192})
      for (double dt : {.0001, .00005, .000025, .0000125, .00000625, .000003125})
        for (auto mode : {"", "half"}) check_ring(plate, n, dt, mode);
    for (const auto& spec : oring::variation::cases)
      check_ring(plate, 96, .000025, spec.mode);
  }
  auto reject = [](auto generate) {
    try { generate(); } catch (const std::invalid_argument&) { return; }
    throw std::runtime_error("Unsupported fixture accepted");
  };
  reject([] { fixture("C", 48, .0001); });
  reject([] { fixture("A", 0, .0001); });
  reject([] { fixture("B", 48, 100); });
  reject([] { fixture("C", 96, .000025, "stress1"); });
  reject([] { fixture("A", 192, .000025, "stress2"); });
  reject([] { fixture("B", 96, .00005, "stress3"); });
  reject([] { fixture("A", 96, .000025, "stress5"); });
  reject([] { number<int>("48.0"); });
}
}  // namespace

int main(int argc, char** argv) try {
  if (argc == 2 && std::string_view(argv[1]) == "--test") {
    test();
    return 0;
  }
  if (argc != 5 && !(argc == 6 && *argv[5]))
    throw std::invalid_argument("Usage: oring_fixture A|B <nodes> <dt_s> <output.xml> [half|stress1|stress2|stress3|stress4]");
  const auto xml = fixture(argv[1], number<int>(argv[2]), number<double>(argv[3]), argc == 6 ? argv[5] : "");
  std::ofstream out;
  out.exceptions(std::ios::failbit | std::ios::badbit);
  out.open(argv[4]);
  out << xml;
  out.close();
  return 0;
} catch (const std::exception& e) {
  std::cerr << "Fixture failed: " << e.what() << '\n';
  return 1;
}
