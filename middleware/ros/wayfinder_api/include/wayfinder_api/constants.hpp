#pragma once

#include "wayfinder_api/typedefs.hpp"

namespace spatial_atlas::wayfinder_api {

inline constexpr TimeoutDuration kDefaultWaitForServiceTimeout{0.5};
inline constexpr TimeoutDuration kDefaultWaitForResponseTimeout{30.0};

}  // namespace spatial_atlas::wayfinder_api
