#pragma once
#include "flex.hpp"
#include "sheave_snapshot.hpp"
#include <cmath>
#include <istream>
#include <string>

// Parse one S5 spool-history payload:
//   <flattening> <strained> (<home_tension_N> <enc_mm> <rest_mm> <omr_init> <count> (<geom_mm> <deficit_mm>)*)*axes
inline bool parseSpoolPayload(std::istream &input, FlexConfig &config, size_t axes) {
  if (axes > static_cast<size_t>(HP_PHYSICS_MAX_AXES)) return false;
  float flattening = 0.0F;
  int strained = 0;
  if (!(input >> flattening >> strained) || !std::isfinite(flattening) || flattening < 0.0F
      || (strained != 0 && strained != 1)) {
    return false;
  }
  config.spoolFlattening = flattening;
  config.strainedSpoolStorage = strained != 0;
  config.hasPhysicsState = true;
  const bool spoolHistoryAllowed = config.flexEnabled
      && (flattening > 0.0F || config.strainedSpoolStorage)
      && std::fabs(config.spoolBuildupFactor) <= 1e-12F
      && config.springKPerUnitLength > 0.0F;
  const uint32_t flags = spoolHistoryAllowed
      ? static_cast<uint32_t>(HP_PHYSICS_FLAG_SPOOL_HISTORY)
      : 0u;
  hp_physics_state_init_home(&config.physicsState, static_cast<uint16_t>(axes), flags, nullptr, 1u);
  for (size_t i = 0; i < axes; ++i) {
    float tHome = 0.0F;
    double encMm = 0.0, restMm = 0.0, omrInit = 0.0;
    int count = 0;
    if (!(input >> tHome >> encMm >> restMm >> omrInit >> count)
        || !std::isfinite(tHome) || !std::isfinite(encMm) || !std::isfinite(restMm)
        || !std::isfinite(omrInit) || omrInit < 0.0 || omrInit > HP_SPOOL_MAX_OMR
        || count < 0 || count > static_cast<int>(HP_SPOOL_MAX_COILS)) {
      return false;
    }
    config.homeTension[i] = tHome;
    auto &sp = config.physicsState.spool[i];
    hp_spool_axis_init(&sp, omrInit, (sp.flags & HP_SPOOL_FLAG_ACTIVE) ? 1 : 0);
    sp.enc_mm = encMm;
    sp.rest_mm = restMm;
    sp.count = static_cast<uint16_t>(count);
    for (int c = 0; c < count; ++c) {
      double g = 0.0, d = 0.0;
      if (!(input >> g >> d) || !std::isfinite(g) || !std::isfinite(d) || g < 0.0 || d < 0.0
          || (g == 0.0 && d > 0.0) || d > g * HP_SPOOL_MAX_OMR + 1e-9) {
        return false;
      }
      hp_spool_store_coil(&sp.coils[c], g, d);
    }
  }
  return true;
}

// Parse one L3 structural compliance payload: <c_0> ... <c_{axes-1}> in mm/N.
inline bool parseStructuralCompliancePayload(std::istream &input, FlexConfig &config, size_t axes) {
  if (axes > static_cast<size_t>(HP_PHYSICS_MAX_AXES)) return false;
  for (size_t i = 0; i < axes; ++i) {
    float c = 0.0F;
    if (!(input >> c) || !std::isfinite(c) || c < 0.0F) {
      return false;
    }
    config.structuralCompliance[i] = c;
  }
  return true;
}

// Parse optional B1, S5, and/or L3 physics snapshots in any order.
inline bool readPhysicsSnapshots(std::istream &input, FlexConfig &config, size_t axes) {
  bool seenB1 = false;
  bool seenS5 = false;
  bool seenL3 = false;
  std::string tag;
  while (input >> tag) {
    if (tag == "B1") {
      if (seenB1 || !parseSheavePayload(input, config, axes)) return false;
      seenB1 = true;
    } else if (tag == "S5") {
      if (seenS5 || !parseSpoolPayload(input, config, axes)) return false;
      seenS5 = true;
    } else if (tag == "L3") {
      if (seenL3 || !parseStructuralCompliancePayload(input, config, axes)) return false;
      seenL3 = true;
    } else {
      return false;
    }
  }
  return true;
}
