#pragma once

#include <istream>
#include <limits>
#include <string>
#include "flex.hpp"

// The untagged initial winding tensions in archived inputs remain optional.
// Named arrays can follow in either order. Reject malformed or partial arrays.
static inline float probe_value(const std::string &token) {
  try {
    size_t pos = 0;
    float value = std::stof(token, &pos);
    if (pos == token.size()) return value;
  } catch (const std::exception &) {
  }
  return std::numeric_limits<float>::quiet_NaN();
}

static inline bool read_probe_settings(std::istream &input, size_t count, FlexConfig &config) {
  size_t initial = 0;
  bool tagged = false;
  std::string token;
  while (input >> token) {
    if (token == "L3" || token == "RETURN") {
      tagged = true;
      auto &values = token == "L3" ? config.structuralCompliance : config.effectorReevingLengths;
      for (size_t j = 0; j < count; ++j) {
        if (!(input >> token)) return false;
        values[j] = probe_value(token);
      }
    } else if (!tagged && initial < count) {
      config.initialStorageTension[initial++] = probe_value(token);
    } else {
      return false;
    }
  }
  return true;
}
