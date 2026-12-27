#pragma once
#include "flex.hpp"
#include <istream>
#include <string>

// Parse one B1 route payload (carrying_before count (drop_N ratio carrying_after)* per axis).
inline bool parseSheavePayload(std::istream &input, FlexConfig &config, size_t axes) {
  if (axes > config.sheaveRoutes.size()) return false;
  for (size_t i = 0; i < axes; ++i) {
    auto &route = config.sheaveRoutes[i];
    int carrying, count;
    if (!(input >> carrying >> count) || (carrying != 0 && carrying != 1) || count < 0)
      return false;
    route.carryingBefore = carrying != 0;
    route.contacts.clear();
    for (int j = 0; j < count; ++j) {
      hp_sheave_contact wheel{};
      if (!(input >> wheel.requested_drop >> wheel.grip_ratio >> wheel.carrying_after))
        return false;
      route.contacts.push_back(wheel);
    }
  }
  return true;
}

// Optional B1 suffix of one CFG record, after the legacy fields.
inline bool readSheaveSnapshot(std::istream &input, FlexConfig &config, size_t axes) {
  std::string tag;
  if (!(input >> tag)) return true;
  if (tag != "B1" || !parseSheavePayload(input, config, axes)) return false;
  return !(input >> tag);
}
