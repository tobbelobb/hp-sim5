#pragma once
#include <flex.hpp>

using CableValues = std::array<float, HANGPRINTER_MAX_ANCHORS>;

// The dataset stores motor angles in degrees. Keep fractional steps until a
// command is issued so pose estimation can use the full encoder resolution.
inline CableValues motorDegreesToSteps(const CableValues &degrees, float stepsPerDegree,
                                      size_t count) {
  CableValues steps{};
  for (size_t i = 0; i < count; ++i)
    steps[i] = degrees[i] * stepsPerDegree;
  return steps;
}

inline CableValues motorStepsToRelativePayouts(const Flex &flex, const CableValues &steps,
                                              size_t count) {
  CableValues payouts{};
  for (size_t i = 0; i < count; ++i)
    payouts[i] = flex.MotorStepsToRelativePayout(steps[i], i);
  return payouts;
}
