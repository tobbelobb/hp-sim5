#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <stdexcept>

#include <flex.hpp>
#include <util.hpp>

void Flex::Recalc() {
  float const origin[3] = { 0.0F, 0.0F, 0.0F };
  for (size_t i = 0; i < numAnchors; ++i) {
    float exit[3];
    distancesOrigin[i] = LineLength(origin, i, exit);
  }

  float attachmentRadiusSq = 0.0F;
  for (size_t i = 0; i < numAnchors; ++i) attachmentRadiusSq += fsquare(norm(attachments[i]));
  invAttachmentRadius = attachmentRadiusSq > 1e-9F ? std::sqrt(numAnchors / attachmentRadiusSq) : 0.0F;

  float stepsPerUnitTimesRTmp[HANGPRINTER_MAX_ANCHORS] = {0.0F};
  for (size_t i = 0; i < numAnchors; ++i) {
    stepsPerUnitTimesRTmp[i] =
        ((float)(mechanicalAdvantage[i]) * fullStepsPerMotorRev[i] * microsteps * spoolGearTeeth[i]) / (2.0F * Pi * motorGearTeeth[i]);

    k2[i] = -(float)(mechanicalAdvantage[i] * linesPerSpool[i]) * spoolBuildupFactor;
    stepsPerMmAtOrigin[i] = stepsPerUnitTimesRTmp[i] / spoolRadii[i];
    k0[i] = std::abs(k2[i]) <= 1e-9F ? 0.0F : 2.0F * stepsPerUnitTimesRTmp[i] / k2[i];
    homeFlex[i] = hp_total_span_extension(
      homeTension[i], SpringK(distancesOrigin[i] * mechanicalAdvantage[i] + guyWireLengths[i]),
      mechanicalAdvantage[i], linesPerAxis[i], structuralCompliance[i]);
  }
  if (!hasCustomPhysicsState) {
    defaultPhysicsState = MakeHomePhysicsState();
  }
}

double Flex::InitialStorageOmrForAxis(size_t i) const noexcept {
  if ((spoolFlattening <= 0.0F && !strainedSpoolStorage)
      || std::fabs(spoolBuildupFactor) > 1e-12F
      || springKPerUnitLength <= 0.0F) {
    return 0.0;
  }
  return hp_spool_axis_omr(initialStorageTension[i], mechanicalAdvantage[i], linesPerAxis[i],
                           spoolRadii[i], spoolFlattening,
                           strainedSpoolStorage ? 1 : 0, springKPerUnitLength);
}

hp_physics_state Flex::MakeHomePhysicsState() const noexcept {
  hp_physics_state st{};
  double omr0[HANGPRINTER_MAX_ANCHORS] = {};
  for (size_t i = 0; i < numAnchors && i < HANGPRINTER_MAX_ANCHORS; ++i) {
    omr0[i] = InitialStorageOmrForAxis(i);
  }
  uint32_t flags = IsSpoolHistoryTracked() ? (uint32_t)HP_PHYSICS_FLAG_SPOOL_HISTORY : 0u;
  hp_physics_state_init_home(&st, static_cast<uint16_t>(numAnchors), flags, omr0, 1u);
  return st;
}

// Line length from the anchor (a swivel pulley's entry point) to the mover,
// and where the line leaves the anchor towards it
float Flex::LineLength(const float pos[3], size_t i, float exit[3]) const noexcept {
  if (!(pulleyRadii[i] > 0.0F)) {
    std::copy_n(anchors[i], 3, exit);
    return hyp3(pos, anchors[i]);
  }
  double const entry[3] = { anchors[i][0], anchors[i][1], anchors[i][2] };
  double const axis[3] = { swivelAxes[i][0], swivelAxes[i][1], swivelAxes[i][2] };
  double const p[3] = { pos[0], pos[1], pos[2] };
  double out[3];
  double const length = hp_swivel_length(entry, axis, pulleyRadii[i], p, out);
  for (int j = 0; j < 3; ++j) exit[j] = (float)out[j];
  return (float)length;
}

// How much of the free span's sideways curvature the turning fork takes away,
// across the wheel plane with the given normal (see hp_swivel_turn)
float Flex::LineTurn(const float pos[3], size_t i, const float exit[3], float normal[3]) const noexcept {
  std::fill_n(normal, 3, 0.0F);
  if (!(pulleyRadii[i] > 0.0F)) return 0.0F;
  double const entry[3] = { anchors[i][0], anchors[i][1], anchors[i][2] };
  double const axis[3] = { swivelAxes[i][0], swivelAxes[i][1], swivelAxes[i][2] };
  double const p[3] = { pos[0], pos[1], pos[2] };
  double const e[3] = { exit[0], exit[1], exit[2] };
  double n[3];
  double const k = hp_swivel_turn(entry, axis, pulleyRadii[i], p, e, n);
  for (int j = 0; j < 3; ++j) normal[j] = (float)n[j];
  return (float)k;
}

void Flex::LineExits(const float pos[3], float exits[HANGPRINTER_MAX_ANCHORS][3]) const noexcept {
  for (size_t i = 0; i < numAnchors; ++i) LineLength(pos, i, exits[i]);
}

float Flex::SpringK(float const springLength) const noexcept {
  return springKPerUnitLength / springLength;
}

void Flex::StaticForces(float const machinePos[3], float F[HANGPRINTER_MAX_ANCHORS]) const noexcept {
  StaticForcesConfig cfg{};
  cfg.ignoreGravity = ignoreGravity;
  cfg.ignorePretension = ignorePretension;
  cfg.massKg = moverWeight_kg;
  cfg.g = gravity;
  cfg.lambda = lambdaReg;
  cfg.tol = tol;
  cfg.maxItersTarget = maxItersTarget;
  cfg.Tmin = minPlannedForce.data();
  cfg.Tmax = maxPlannedForce.data();

  StaticForcesResult result{};
  result.tensions = F;

  if (useTikhonov) StaticForcesTikhonov(machinePos, cfg, result);
  else StaticForcesQp(machinePos, cfg, result);
}

void Flex::ApplyConfig(FlexConfig const &cfg, size_t numAnchorsOverride) {
  if (!std::isfinite(cfg.spoolFlattening) || cfg.spoolFlattening < 0.0F || (cfg.spoolBuildupFactor != 0.0F && (cfg.spoolFlattening != 0.0F || cfg.strainedSpoolStorage))) {
    throw std::invalid_argument("Spool flattening must be >= 0 and cannot be combined with buildup, nor can strained storage");
  }
  size_t const provided = cfg.providedAnchors == 0 ? numAnchorsOverride : cfg.providedAnchors;
  auto clampIdx = [&](size_t i) {
    if (provided == 0) {
      return static_cast<size_t>(0);
    }
    return i < provided ? i : provided - 1;
  };
  for (size_t i{0}; i < numAnchorsOverride; ++i) {
    size_t const idx = clampIdx(i);
    if (!std::isfinite(cfg.initialStorageTension[idx]) || cfg.initialStorageTension[idx] < 0.0F) {
      throw std::invalid_argument("Initial storage tension must be finite and >= 0");
    }
    if (!std::isfinite(cfg.structuralCompliance[idx]) || cfg.structuralCompliance[idx] < 0.0F) {
      throw std::invalid_argument("Structural compliance must be finite and >= 0");
    }
    const auto &route = cfg.sheaveRoutes[idx];
    if (!route.contacts.empty()) {
      if (!hp_valid_sheave_route({route.carryingBefore, route.contacts.size(), route.contacts.data()},
                                 cfg.mechanicalAdvantage[idx]) || !(cfg.linesPerAxis[idx] > 0)
          || !std::isfinite(cfg.linesPerAxis[idx]) || !(cfg.springKPerUnitLength > 0))
        throw std::invalid_argument("Sheave route requires matching reeving, parallel ropes and EA");
    }
  }
  numAnchors = numAnchorsOverride;
  flexEnabled = cfg.flexEnabled;
  useTikhonov = cfg.useTikhonov;
  spoolFlattening = cfg.spoolFlattening;
  strainedSpoolStorage = cfg.strainedSpoolStorage;
  spoolBuildupFactor = cfg.spoolBuildupFactor;
  springKPerUnitLength = cfg.springKPerUnitLength;
  moverWeight_kg = cfg.moverWeightKg;
  ignoreGravity = cfg.ignoreGravity;
  ignorePretension = cfg.ignorePretension;
  gravity = cfg.ignoreGravity ? 0.0F : cfg.gravity;
  lambdaReg = cfg.lambdaReg;
  tol = cfg.tol;
  maxItersTarget = cfg.maxItersTarget;

  for (size_t i{0}; i < numAnchorsOverride; ++i) {
    size_t const idx = clampIdx(i);
    sheaveRoutes[i] = cfg.sheaveRoutes[idx];
    spoolRadii[i] = cfg.spoolRadii[idx];
    spoolRadiiSq[i] = spoolRadii[i] * spoolRadii[i];
    mechanicalAdvantage[i] = cfg.mechanicalAdvantage[idx];
    linesPerSpool[i] = cfg.linesPerSpool[idx];
    minPlannedForce[i] = cfg.minPlannedForce[idx];
    maxPlannedForce[i] = cfg.maxPlannedForce[idx];
    fullStepsPerMotorRev[i] = cfg.stepsPerRevolution;
    spoolGearTeeth[i] = cfg.spoolGearTeeth;
    motorGearTeeth[i] = cfg.motorGearTeeth;
    guyWireLengths[i] = cfg.guyWireLengths[idx];
    linesPerAxis[i] = cfg.linesPerAxis[idx];
    std::copy_n(cfg.attachments[idx].data(), 3, attachments[i]);
    pulleyRadii[i] = cfg.pulleyRadii[idx];
    homeTension[i] = cfg.homeTension[idx];
    initialStorageTension[i] = cfg.initialStorageTension[idx];
    structuralCompliance[i] = cfg.structuralCompliance[idx];
    float const axisLength = norm(cfg.swivelAxes[idx].data());
    for (int j = 0; j < 3; ++j) swivelAxes[i][j] = axisLength > 0.0F ? cfg.swivelAxes[idx][j] / axisLength : 0.0F;
  }

  hasCustomPhysicsState = false;
  Recalc();
  if (cfg.hasPhysicsState) {
    if (cfg.physicsState.num_axes != numAnchorsOverride) {
      throw std::invalid_argument("Physics state axis count mismatch");
    }
    for (size_t i = 0; i < numAnchorsOverride; ++i) {
      const auto &sp = cfg.physicsState.spool[i];
      if (!std::isfinite(sp.enc_mm) || !std::isfinite(sp.rest_mm)
          || !std::isfinite(sp.rho_init) || !std::isfinite(sp.omr_init)
          || sp.count > HP_SPOOL_MAX_COILS) {
        throw std::invalid_argument("Invalid spool history state");
      }
      for (uint16_t c = 0; c < sp.count; ++c) {
        if (!std::isfinite((double)sp.coils[c].geom_mm)
            || !std::isfinite((double)sp.coils[c].deficit_mm)
            || sp.coils[c].geom_mm < 0 || sp.coils[c].deficit_mm < 0) {
          throw std::invalid_argument("Invalid spool coil entry");
        }
      }
    }
    hasCustomPhysicsState = true;
    defaultPhysicsState = cfg.physicsState;
    hp_physics_state_set_spool_active(&defaultPhysicsState, IsSpoolHistoryTracked() ? 1 : 0);
  }
}

void Flex::PrintPretension() const {
  float flex[HANGPRINTER_MAX_ANCHORS] = { 0.0F };
  float origin[3] = { 0.0F };
  PayoutCorrections(origin, flex);
  float F[HANGPRINTER_MAX_ANCHORS] = { 0.0F };
  StaticForces(origin, F);

  std::cerr << "PrintPretension(): Pretension flex at Origin:\n[ ";
  for (size_t i{0}; i < numAnchors; ++i) {
    if (i != 0) {
      std::cerr << ", ";
    }
    std::cerr << flex[i];
  }
  std::cerr << " ]\n";
  std::cerr << "PrintPretension(): Pretension Forces at Origin:\n[ ";
  for (size_t i{0}; i < numAnchors; ++i) {
    if (i != 0) {
      std::cerr << ", ";
    }
    std::cerr << F[i];
  }
  std::cerr << " ]\n";
}


std::array<float, HANGPRINTER_MAX_ANCHORS>
Flex::CartesianToMotorSteps(const float machinePos[3], ssize_t motorPos[], bool /*print*/,
                            const hp_physics_state *state) const noexcept {
  return EvaluateMotorCommand(machinePos, motorPos, nullptr, state);
}

std::array<float, HANGPRINTER_MAX_ANCHORS>
Flex::EvaluateMotorCommand(const float machinePos[3], ssize_t motorPos[],
                           LineTransformTraces *trace,
                           const hp_physics_state *state) const noexcept {
  std::array<float, HANGPRINTER_MAX_ANCHORS> corrections{};
  float routedLengths[HANGPRINTER_MAX_ANCHORS];
  RoutedLengths(machinePos, routedLengths);
  if (trace) *trace = {};
  PayoutCorrections(machinePos, routedLengths, corrections.data(), trace, state);
  for (size_t i = 0; i < numAnchors; ++i)
  {
    const float payout = hp_relative_payout(routedLengths[i], distancesOrigin[i], corrections[i]);
    motorPos[i] = lrintf(RelativePayoutToMotorSteps(payout, i));
    if (trace) {
      auto &line = (*trace)[i];
      line.routedLengthMm = routedLengths[i];
      line.requestedPayoutMm = payout;
      line.roundingErrorMm = MotorStepsToRelativePayout(motorPos[i], i) - payout;
    }
  }
  return corrections;
}

float Flex::MotorStepsToRelativePayout(const float motorPos, size_t axis) const noexcept {
  if (std::abs(k2[axis]) <= 1e-9F) return motorPos / stepsPerMmAtOrigin[axis];
  const float deltaRadius = motorPos / k0[axis];
  return deltaRadius * (2.0F * spoolRadii[axis] + deltaRadius) / k2[axis];
}

float Flex::RelativePayoutToMotorSteps(float payout, size_t i) const noexcept
{
  if (std::abs(k2[i]) <= 1e-9F)
  {
    return payout * stepsPerMmAtOrigin[i];
  }
  const float radius = fastSqrtf(spoolRadiiSq[i] + payout * k2[i]);
  return payout * (k0[i] * k2[i]) / (radius + spoolRadii[i]);
}

void Flex::RoutedLengths(const float pos[3], float lengths[]) const noexcept
{
  for (size_t i = 0; i < numAnchors; ++i)
  {
    float exit[3];
    lengths[i] = LineLength(pos, i, exit);
  }
}

void Flex::AxisElasticAndSpoolOmr(float routedLength, float directionForce, size_t i,
                                   float &elastic, double &omr) const noexcept {
  const float springLength = routedLength * mechanicalAdvantage[i] + guyWireLengths[i];
  elastic = homeFlex[i] - hp_total_span_extension(directionForce, SpringK(springLength),
                                                  mechanicalAdvantage[i], linesPerAxis[i],
                                                  structuralCompliance[i]);
  float tension = directionForce / (mechanicalAdvantage[i] * linesPerAxis[i]);
  const auto &route = sheaveRoutes[i];
  if (!route.contacts.empty()) {
    const float proximal = hp_proximal_tension(directionForce / linesPerAxis[i],
        route.carryingBefore, route.contacts.data(), route.contacts.size());
    elastic -= (proximal - tension) * guyWireLengths[i]
               / (springKPerUnitLength * mechanicalAdvantage[i]);
    tension = proximal;
  }
  omr = IsSpoolHistoryTracked()
      ? hp_spool_one_minus_rho_strand((double)tension, spoolRadii[i], spoolFlattening,
                                      strainedSpoolStorage ? 1 : 0, springKPerUnitLength)
      : 0.0;
}

void Flex::PayoutCorrections(float const machinePos[3],
                         float corrections[HANGPRINTER_MAX_ANCHORS],
                         const hp_physics_state *state, double *outOmr) const noexcept {
  float routedLengths[HANGPRINTER_MAX_ANCHORS];
  RoutedLengths(machinePos, routedLengths);
  PayoutCorrections(machinePos, routedLengths, corrections, nullptr, state, outOmr);
}


void Flex::PayoutCorrections(float const machinePos[3], float const routedLengths[HANGPRINTER_MAX_ANCHORS],
                         float corrections[HANGPRINTER_MAX_ANCHORS], LineTransformTraces *trace,
                         const hp_physics_state *state, double *outOmr) const noexcept {
  if (!flexEnabled) {
    std::fill_n(corrections, numAnchors, 0.0F);
    if (outOmr) std::fill_n(outOmr, numAnchors, 0.0);
    return;
  }
  float directionForces[HANGPRINTER_MAX_ANCHORS] = { 0.0F };
  StaticForces(machinePos, directionForces);
  const hp_physics_state *st = state ? state : &defaultPhysicsState;
  const bool historyActive = IsSpoolHistoryActive();

  for (size_t i = 0; i < numAnchors; ++i) {
    float elastic = 0.0F;
    double omrNow = 0.0;
    AxisElasticAndSpoolOmr(routedLengths[i], directionForces[i], i, elastic, omrNow);
    corrections[i] = elastic;
    const float restPayout = hp_relative_payout(routedLengths[i], distancesOrigin[i], elastic);
    float storage = 0.0F;
    if (outOmr) outOmr[i] = omrNow;
    if (historyActive) {
      const double encTarget = hp_spool_preview_enc(&st->spool[i], (double)restPayout, omrNow);
      storage = (float)(encTarget - (double)restPayout);
    }
    if (trace) {
      (*trace)[i].elasticCorrectionMm = elastic;
      (*trace)[i].storageCorrectionMm = storage;
    }
    corrections[i] += storage;
  }
}

void Flex::RebasePhysicsStateToPose(const float machinePos[3], hp_physics_state &state) const noexcept {
  float routedLengths[HANGPRINTER_MAX_ANCHORS] = {};
  RoutedLengths(machinePos, routedLengths);
  if (flexEnabled) {
    float directionForces[HANGPRINTER_MAX_ANCHORS] = { 0.0F };
    StaticForces(machinePos, directionForces);
    double newRest[HANGPRINTER_MAX_ANCHORS] = {};
    for (size_t i = 0; i < numAnchors && i < HP_PHYSICS_MAX_AXES; ++i) {
      float elastic = 0.0F;
      double dummyOmr = 0.0;
      AxisElasticAndSpoolOmr(routedLengths[i], directionForces[i], i, elastic, dummyOmr);
      newRest[i] = (double)hp_relative_payout(routedLengths[i], distancesOrigin[i], elastic);
    }
    (void)hp_physics_state_rebase_rest(&state, newRest);
  } else {
    double newEnc[HANGPRINTER_MAX_ANCHORS] = {};
    for (size_t i = 0; i < numAnchors && i < HP_PHYSICS_MAX_AXES; ++i) {
      newEnc[i] = (double)hp_relative_payout(routedLengths[i], distancesOrigin[i], 0.0F);
    }
    (void)hp_physics_state_rebase_enc(&state, newEnc);
  }
}

void Flex::AdvancePhysicsStateToPose(const float machinePos[3], hp_physics_state &state,
                                     bool quantizeMotorSteps, ssize_t motorPos[],
                                     LineTransformTraces *trace) const noexcept {
  float routedLengths[HANGPRINTER_MAX_ANCHORS];
  RoutedLengths(machinePos, routedLengths);
  LineTransformTraces localTrace{};
  LineTransformTraces *activeTrace = trace ? trace : &localTrace;
  float corrections[HANGPRINTER_MAX_ANCHORS] = { 0.0F };
  double omrNow[HANGPRINTER_MAX_ANCHORS] = { 0.0 };
  *activeTrace = {};
  PayoutCorrections(machinePos, routedLengths, corrections, activeTrace, &state, omrNow);

  const bool historyTracked = IsSpoolHistoryTracked();
  if (!flexEnabled && historyTracked) {
    float directionForces[HANGPRINTER_MAX_ANCHORS] = { 0.0F };
    StaticForces(machinePos, directionForces);
    for (size_t i = 0; i < numAnchors && i < HP_PHYSICS_MAX_AXES; ++i) {
      float dummyElastic = 0.0F;
      AxisElasticAndSpoolOmr(routedLengths[i], directionForces[i], i, dummyElastic, omrNow[i]);
    }
  }
  hp_physics_state_set_spool_active(&state, historyTracked ? 1 : 0);

  for (size_t i = 0; i < numAnchors && i < HP_PHYSICS_MAX_AXES; ++i) {
    const float payout = hp_relative_payout(routedLengths[i], distancesOrigin[i], corrections[i]);
    const ssize_t steps = lrintf(RelativePayoutToMotorSteps(payout, i));
    if (motorPos) motorPos[i] = steps;
    (*activeTrace)[i].routedLengthMm = routedLengths[i];
    (*activeTrace)[i].requestedPayoutMm = payout;
    (*activeTrace)[i].roundingErrorMm = MotorStepsToRelativePayout(steps, i) - payout;

    if (!historyTracked || !flexEnabled || quantizeMotorSteps) {
      const double encMm = quantizeMotorSteps
          ? (double)MotorStepsToRelativePayout((float)steps, i)
          : (double)payout;
      const double prevEnc = state.spool[i].enc_mm;
      hp_spool_commit_enc(&state.spool[i], encMm, omrNow[i]);
      if (!historyTracked && (!std::isfinite(prevEnc) || std::fabs(encMm - prevEnc) > 0.0)) {
        hp_physics_state_set_uncertain(&state, 1);
      }
    } else {
      const double restTarget = (double)routedLengths[i] - (double)distancesOrigin[i]
          + (double)(*activeTrace)[i].elasticCorrectionMm;
      hp_spool_commit_rest(&state.spool[i], restTarget, omrNow[i]);
    }
  }
}

void Flex::AdvancePhysicsStateByMotorSteps(const ssize_t motorPos[], hp_physics_state &state,
                                           const float *poseHint) const noexcept {
  const bool historyTracked = IsSpoolHistoryTracked();
  float directionForces[HANGPRINTER_MAX_ANCHORS] = { 0.0F };
  if (historyTracked && poseHint != nullptr) {
    StaticForces(poseHint, directionForces);
  }
  hp_physics_state_set_spool_active(&state, historyTracked ? 1 : 0);

  for (size_t i = 0; i < numAnchors && i < HP_PHYSICS_MAX_AXES; ++i) {
    float dummyElastic = 0.0F;
    double omrNow = historyTracked ? state.spool[i].omr_init : 0.0;
    if (historyTracked && poseHint != nullptr) {
      AxisElasticAndSpoolOmr(distancesOrigin[i], directionForces[i], i, dummyElastic, omrNow);
    }
    const double encMm = (double)MotorStepsToRelativePayout((float)motorPos[i], i);
    const double prevEnc = state.spool[i].enc_mm;
    hp_spool_commit_enc(&state.spool[i], encMm, omrNow);
    if (historyTracked && poseHint == nullptr && (!std::isfinite(prevEnc) || std::fabs(encMm - prevEnc) > 0.0)) {
      hp_physics_state_set_uncertain(&state, 1);
    } else if (!historyTracked && (!std::isfinite(prevEnc) || std::fabs(encMm - prevEnc) > 0.0)) {
      hp_physics_state_set_uncertain(&state, 1);
    }
  }
}
