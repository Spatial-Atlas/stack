#pragma once

#include <algorithm>
#include <cctype>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

#include <slam/data_structures/typedefs.hpp>

namespace spatial_atlas::wayfinder_api::parsing_utils {

/**
 * @brief Parses a 3D vector from command-line tokens.
 *
 * Supported forms include:
 * - `x,y,z`
 * - `x y z`
 * - `[x, y, z]`
 * - Any shell-split equivalent token sequence produced from the above.
 *
 * Internally, tokens are joined, commas are treated as separators, optional
 * brackets are removed, and exactly three floating-point values are parsed.
 *
 * @param values Raw command-line token sequence associated with one vector argument.
 * @return Parsed vector on success; `std::nullopt` on parse failure or malformed input.
 */
inline std::optional<spatial_atlas::slam::Vector3> parseVector3Argument(const std::vector<std::string>& values) {
  if (values.empty()) {
    return std::nullopt;
  }

  // Join all tokens as-is so we can tolerate shell-split inputs like:
  // --t_enu_map [0.0, 0.0,-90.0]
  std::string normalized;
  for (std::size_t index = 0; index < values.size(); ++index) {
    if (index != 0U) {
      normalized.push_back(' ');
    }
    normalized += values[index];
  }

  // Normalize punctuation to whitespace and strip optional brackets.
  std::replace(normalized.begin(), normalized.end(), ',', ' ');
  std::erase_if(normalized, [](const unsigned char character) { return character == '[' || character == ']'; });
  if (normalized.empty()) {
    return std::nullopt;
  }

  // Parse vector coordinates
  std::istringstream stream(normalized);
  float x{0.0F};
  float y{0.0F};
  float z{0.0F};
  if (!(stream >> x >> y >> z)) {
    return std::nullopt;
  }
  std::string trailingToken;
  if (stream >> trailingToken) {
    return std::nullopt;
  }
  return spatial_atlas::slam::Vector3{x, y, z};
}

}  // namespace spatial_atlas::wayfinder_api::parsing_utils
