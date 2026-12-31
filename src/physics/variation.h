#pragma once
#include <string_view>

namespace oring::variation {
struct Spec {
  std::string_view mode;
  int radius_delta_um;
  double young_pa, friction;
  int base_delta_um, jaw_delta_um;
};

inline constexpr Spec nominal{"", 0, 3e6, .45, 0, 0};

// Fixed before simulation. Each level occurs twice on each plate. Base
// tracks opposite friction and jaw tracks opposite radius, so these four
// mixed trials cannot isolate the influence of any single parameter.
inline constexpr Spec cases[]{
    {"stress1", +4, 3090000, .47, -4, -2},
    {"stress2", +4, 2910000, .43, +4, -2},
    {"stress3", -4, 3090000, .43, +4, +2},
    {"stress4", -4, 2910000, .47, -4, +2}};

inline constexpr const Spec* find(std::string_view mode) {
  for (const auto& spec : cases) if (mode == spec.mode) return &spec;
  return nullptr;
}
}  // namespace oring::variation
