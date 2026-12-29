#include <algorithm>
#include <charconv>
#include <cmath>
#include <compare>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace {

using Grid = std::pair<double, double>;  // nodes, seconds
constexpr Grid center{96, 50e-6}, finer_mesh{192, 50e-6}, finer_time{96, 25e-6};

struct Trial {
  Grid grid;
  std::string name;
  double load = 0, drive = 0;
  auto operator<=>(const Trial&) const = default;
};

std::set<Trial> sweep() {
  std::set<Trial> trials;
  for (Grid grid : {center, finer_mesh, finer_time, Grid{48, 50e-6}, Grid{96, 100e-6}}) {
    trials.insert({grid, "nominal"});
    for (double load : {.004, .012}) trials.insert({grid, "squeeze", load});
    trials.insert({grid, "friction", .45, .18});
    for (double mu : {.45, .20, 0.}) trials.insert({grid, "friction", mu, .80});
  }
  for (auto name : {"clear", "smooth", "angle", "half"}) trials.insert({center, name});
  return trials;
}

std::vector<std::string> split(const std::string& line) {
  std::vector<std::string> fields;
  std::size_t start = 0;
  for (;;) {
    auto end = line.find(',', start);
    fields.push_back(line.substr(start, end - start));
    if (end == std::string::npos) return fields;
    start = end + 1;
  }
}

double number(const std::string& field) {
  double value;
  const char* end = field.data() + field.size();
  auto [ptr, error] = std::from_chars(field.data(), end, value);
  if (error != std::errc{} || ptr != end || !std::isfinite(value))
    throw std::runtime_error("Invalid numeric field");
  return value;
}

using Metrics = std::map<std::string, double>;
struct Review {
  std::string plate, tool;
  int failed = 0;
  std::set<Trial> missing = sweep();
  std::map<Trial, Metrics> rows;

  void read(const std::filesystem::path& path, const std::string& header) {
    std::ifstream input(path);
    std::string line;
    if (!std::getline(input, line) || line != header)
      throw std::runtime_error("Missing file or unexpected header in " + path.filename().string());
    const auto labels = split(header);
    const bool contact = labels[1] == "tool";
    while (std::getline(input, line)) {
      const auto fields = split(line);
      if (fields.size() != labels.size() || (fields.back() != "0" && fields.back() != "1"))
        throw std::runtime_error("Malformed row in " + path.filename().string());
      if (plate.empty()) plate = fields[0];
      if ((plate != "A" && plate != "B") || fields[0] != plate)
        throw std::runtime_error("Unexpected plate");
      if (contact) {
        if (tool.empty()) tool = fields[1];
        if ((tool != "hook" && tool != "probe") || fields[1] != tool)
          throw std::runtime_error("Unexpected tool");
      }
      Metrics values;
      for (std::size_t i = contact ? 3 : 1; i < labels.size(); ++i) {
        double x = number(fields[i]);
        if ((labels[i].ends_with("_steps") || labels[i] == "max_patches") &&
            (x < 0 || std::floor(x) != x))
          throw std::runtime_error("Invalid count");
        values.emplace(labels[i], x);
      }
      const Grid grid{values.at("nodes"), values.at("dt_s")};
      Trial trial{grid, fields[2]};
      if (values.contains("mu")) trial = {grid, "friction", values.at("mu"), values.at("drive_g")};
      if (values.contains("force_n")) trial = {grid, "squeeze", values.at("force_n")};
      if (!missing.erase(trial)) throw std::runtime_error("Duplicate or unexpected trial");
      if (contact) {
        const bool missed = values.at("hold_missed_steps") || values.at("slide_missed_steps");
        const double gap = values.at("first_gap_ms"), last = values.at("last_load_ms");
        if ((missed ? gap < 120 || gap >= 200 : gap != -1) ||
            (last != -1 && (last < 0 || last > 320)) ||
            (last >= 300) != (values.at("after_steps") > 0) ||
            (fields.back() == "1" && (missed || last >= 300)))
          throw std::runtime_error("Inconsistent contact diagnostics");
      }
      failed += fields.back() == "0";
      rows.emplace(trial, std::move(values));
    }
    if (input.bad()) throw std::runtime_error("Could not read " + path.filename().string());
  }
};

using Change = std::optional<double>;

bool converged(Change value) {
  return value && *value < .1;
}

// Relative to the refined run, or the unshifted run for the half-step trial.
Change change(const Review& run, const Trial& trial, Grid reference) {
  Change worst = 0;
  auto compare = [&](double x, double ref) {
    if (!worst || ref == 0) return worst.reset();
    const double difference = std::abs((x - ref) / ref);
    if (!std::isfinite(difference)) return worst.reset();
    *worst = std::max(*worst, difference);
  };
  for (auto metric : {"hold_n", "slide_n", "drag_n", "peak_deflection_m"})
    compare(run.rows.at(trial).at(metric), run.rows.at({reference, "nominal"}).at(metric));
  if (trial.name == "nominal") {
    for (double load : {.004, .012})
      compare(run.rows.at({trial.grid, "squeeze", load}).at("hold_reduction_m"),
              run.rows.at({reference, "squeeze", load}).at("hold_reduction_m"));
  }
  return worst;
}

void test() {
  if (converged(.1) || converged(std::nullopt) || !converged(.099))
    throw std::runtime_error("Expected a defined change strictly below 10 percent");
  Review r;
  const Trial base{center, "nominal"}, half{center, "half"}, fine{finer_mesh, "nominal"};
  for (auto trial : {base, half, fine})
    r.rows[trial] = {{"hold_n", 1}, {"slide_n", 1}, {"drag_n", 1}, {"peak_deflection_m", 1}};
  for (auto grid : {center, finer_mesh})
    for (double load : {.004, .012}) r.rows[{grid, "squeeze", load}]["hold_reduction_m"] = 1;
  r.rows[{finer_mesh, "squeeze", .012}]["hold_reduction_m"] = 2;
  r.rows[half]["drag_n"] = .75;
  if (r.missing.size() != 39 || change(r, base, finer_mesh) != .5 || change(r, half, center) != .25)
    throw std::runtime_error("Incorrect refinement comparison");
  r.rows[fine]["slide_n"] = 0;
  if (change(r, base, finer_mesh)) throw std::runtime_error("Accepted zero reference");
}

}  // namespace

int main(int argc, char** argv) try {
  if (argc != 2) throw std::runtime_error("Usage: oring_review <run_dir> | --test");
  const std::filesystem::path dir = argv[1];
  if (dir == "--test") {
    test();
    return 0;
  }
  Review run;
  run.read(dir / "contact.csv", "plate,tool,case,nodes,dt_s,pitch_deg,contact_ms,plate_steps,"
           "hold_n,slide_n,drag_n,slip_m,peak_deflection_m,residual_m,overlap_m,peak_strain,tracking_m,"
           "first_gap_ms,hold_missed_steps,slide_missed_steps,last_load_ms,after_steps,max_patches,valid");
  run.read(dir / "squeeze.csv", "plate,nodes,dt_s,force_n,peak_reduction_m,hold_reduction_m,hold_span_m,"
           "residual_reduction_m,peak_strain,wall_steps,floor_penetration_m,wall_penetration_m,valid");
  run.read(dir / "friction.csv", "plate,nodes,dt_s,mu,drive_g,travel_m,end_speed_m_s,residual_speed_m_s,"
           "resistance_g,peak_penetration_m,valid");
  if (!run.missing.empty()) throw std::runtime_error("Incomplete sweep");
  const auto mesh = change(run, {center, "nominal"}, finer_mesh);
  const auto time = change(run, {center, "nominal"}, finer_time);
  const auto phase = change(run, {center, "half"}, center);
  const bool passed = !run.failed && converged(mesh) && converged(time) && converged(phase);
  std::cout << std::boolalpha << std::setprecision(17)
            << "{\"passed\":" << passed << ",\"failed_rows\":" << run.failed;
  auto emit = [](const char* key, Change value) {
    std::cout << ",\"" << key << "\":";
    if (value) std::cout << *value;
    else std::cout << "null";
  };
  emit("mesh_change", mesh);
  emit("time_change", time);
  emit("phase_change", phase);
  std::cout << "}\n";
  return 0;
} catch (const std::exception& e) {
  std::cerr << "Review failed: " << e.what() << '\n';
  return 2;
}
