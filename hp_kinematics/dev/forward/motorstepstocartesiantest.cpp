#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <iostream>
#include <limits>
#include <sstream>
#include <string>
#include <vector>
#include <Matrix.h>
#include "encoder_transforms.hpp"
#include "sheave_snapshot.hpp"
#include "spool_snapshot.hpp"

static inline void Set3(float dest[3], float x, float y, float z) {
  dest[0] = x;
  dest[1] = y;
  dest[2] = z;
}

static inline void Copy3(const float src[3], float dest[3]) {
  dest[0] = src[0];
  dest[1] = src[1];
  dest[2] = src[2];
}

static inline void Zero3(float dest[3]) {
  dest[0] = 0.0F;
  dest[1] = 0.0F;
  dest[2] = 0.0F;
}

static float g_stepsPerDegree = 25.0F / 360.0F;

// Borrowed from hangprinter-flex-compensation
constexpr float fourAnchors[4][3] = {
    {16.4F, -1610.98F, -131.53F},
    {1314.22F, 1268.14F, -121.28F},
    {-1415.73F, 707.61F, -121.82F},
    {0.0F, 0.0F, 2299.83F}};

constexpr float fiveAnchors[5][3] = {
    //{16.4F, -1610.98F, -131.53F}, {1314.22F, 128.14F, -121.28F}, {-15.73F, 1415.61F, -121.82F}, {-1211.62F, 18.14F, -111.18F}, {10.0F, -10.0F, 2299.83F}};
    {0.0F, -2000.0F, -120.0F},
    {2000.0F, 0.0F, -120.0F},
    {0.0F, 2000.0F, -120.0F},
    {-2000.0F, 0.0F, -120.0F},
    {0.0F, 0.0F, 2000.0F}};

static float activeAnchors[HANGPRINTER_MAX_ANCHORS][3] = {
    {fiveAnchors[A_AXIS][0], fiveAnchors[A_AXIS][1], fiveAnchors[A_AXIS][2]},
    {fiveAnchors[B_AXIS][0], fiveAnchors[B_AXIS][1], fiveAnchors[B_AXIS][2]},
    {fiveAnchors[C_AXIS][0], fiveAnchors[C_AXIS][1], fiveAnchors[C_AXIS][2]},
    {fiveAnchors[D_AXIS][0], fiveAnchors[D_AXIS][1], fiveAnchors[D_AXIS][2]},
    {fiveAnchors[I_AXIS][0], fiveAnchors[I_AXIS][1], fiveAnchors[I_AXIS][2]},
    {0.0F, 0.0F, 0.0F},
    {0.0F, 0.0F, 0.0F},
    {0.0F, 0.0F, 0.0F}};
static size_t activeNumAnchors = 5;
static FlexConfig g_flexConfig{};
static bool g_hasConfig{false};
static bool g_useFlex{true};
static size_t g_configAnchors{0};
static bool parseConfigLine(const std::string &line) {
  std::istringstream iss(line);
  std::string tag;
  if (!(iss >> tag) || tag != "CFG") {
    return false;
  }

  size_t count = 0;
  float stepsPerRev = 25.0F;
  int useFlexInt = 1;
  int ignoreGravity = 0;
  int ignorePretension = 0;

  FlexConfig cfg{};
  if (!(iss >> count >> cfg.spoolBuildupFactor >> cfg.springKPerUnitLength >> cfg.moverWeightKg >> cfg.spoolGearTeeth >>
        cfg.motorGearTeeth >> stepsPerRev >> useFlexInt >> ignoreGravity >> ignorePretension >> cfg.lambdaReg >>
        cfg.tol >> cfg.maxItersTarget >> cfg.gravity)) {
    return false;
  }

  cfg.flexEnabled = useFlexInt != 0;
  g_useFlex = cfg.flexEnabled;
  cfg.ignoreGravity = ignoreGravity != 0;
  cfg.ignorePretension = ignorePretension != 0;
  cfg.stepsPerRevolution = stepsPerRev;
  cfg.providedAnchors = count;

  auto loadArray = [&](std::array<float, HANGPRINTER_MAX_ANCHORS> &dest, bool *hasExplicit) -> bool {
    size_t const limit = std::min(count, static_cast<size_t>(HANGPRINTER_MAX_ANCHORS));
    float last = 0.0F;
    bool explicitValues = true;
    for (size_t i{0}; i < limit; ++i) {
      float val = 0.0F;
      if (!(iss >> val)) {
        return false;
      }
      if (std::isnan(val)) {
        val = 0.0F;
        explicitValues = false;
      }
      dest[i] = val;
      last = val;
    }
    if (limit > 0) {
      for (size_t i{limit}; i < HANGPRINTER_MAX_ANCHORS; ++i) {
        dest[i] = last;
      }
    }
    if (hasExplicit) {
      *hasExplicit = explicitValues;
    }
    return true;
  };

  bool hasGuyWireLengths = true;
  if (!loadArray(cfg.spoolRadii, nullptr) || !loadArray(cfg.mechanicalAdvantage, nullptr) || !loadArray(cfg.linesPerSpool, nullptr) ||
      !loadArray(cfg.minPlannedForce, nullptr) || !loadArray(cfg.maxPlannedForce, nullptr) || !loadArray(cfg.guyWireLengths, &hasGuyWireLengths)) {
    return false;
  }

  // Optional trailing array keeps historical CFG records readable.
  for (size_t i = 0; i < count && i < HANGPRINTER_MAX_ANCHORS; ++i) {
    iss >> std::ws;
    if (iss.eof() || iss.peek() == 'B' || iss.peek() == 'S') break;
    if (!(iss >> cfg.linesPerAxis[i])) return false;
  }
  if (!readPhysicsSnapshots(iss, cfg, count)) return false;
  cfg.hasGuyWireLengths = hasGuyWireLengths && count > 0;

  g_configAnchors = count;
  g_flexConfig = cfg;
  g_hasConfig = true;
  g_stepsPerDegree = stepsPerRev / 360.0F;
  return true;
}

static void setActiveAnchors(const std::vector<std::array<float, 3>> &anchors) {
  for (size_t i{0}; i < HANGPRINTER_MAX_ANCHORS; ++i) {
    Zero3(activeAnchors[i]);
  }

  activeNumAnchors = std::min(anchors.size(), static_cast<size_t>(HANGPRINTER_MAX_ANCHORS));
  for (size_t i{0}; i < activeNumAnchors; ++i) {
    activeAnchors[i][0] = anchors[i][0];
    activeAnchors[i][1] = anchors[i][1];
    activeAnchors[i][2] = anchors[i][2];
  }
}

std::array<float, HANGPRINTER_MAX_ANCHORS> fiveLineLengthsOrigin = {
    sqrtf(fsquare(fiveAnchors[A_AXIS][0]) + fsquare(fiveAnchors[A_AXIS][1]) + fsquare(fiveAnchors[A_AXIS][2])),
    sqrtf(fsquare(fiveAnchors[B_AXIS][0]) + fsquare(fiveAnchors[B_AXIS][1]) + fsquare(fiveAnchors[B_AXIS][2])),
    sqrtf(fsquare(fiveAnchors[C_AXIS][0]) + fsquare(fiveAnchors[C_AXIS][1]) + fsquare(fiveAnchors[C_AXIS][2])),
    sqrtf(fsquare(fiveAnchors[D_AXIS][0]) + fsquare(fiveAnchors[D_AXIS][1]) + fsquare(fiveAnchors[D_AXIS][2])),
    sqrtf(fsquare(fiveAnchors[I_AXIS][0]) + fsquare(fiveAnchors[I_AXIS][1]) + fsquare(fiveAnchors[I_AXIS][2]))};

std::array<float, HANGPRINTER_MAX_ANCHORS> fourLineLengthsOrigin = {
    sqrtf(fsquare(fourAnchors[A_AXIS][0]) + fsquare(fourAnchors[A_AXIS][1]) + fsquare(fourAnchors[A_AXIS][2])),
    sqrtf(fsquare(fourAnchors[B_AXIS][0]) + fsquare(fourAnchors[B_AXIS][1]) + fsquare(fourAnchors[B_AXIS][2])),
    sqrtf(fsquare(fourAnchors[C_AXIS][0]) + fsquare(fourAnchors[C_AXIS][1]) + fsquare(fourAnchors[C_AXIS][2])),
    sqrtf(fsquare(fourAnchors[D_AXIS][0]) + fsquare(fourAnchors[D_AXIS][1]) + fsquare(fourAnchors[D_AXIS][2]))};

static std::array<std::array<float, 3>, HANGPRINTER_MAX_ANCHORS> anchorSet(size_t numAnchors) {
  std::array<std::array<float, 3>, HANGPRINTER_MAX_ANCHORS> anchors{};
  for (size_t i{0}; i < HANGPRINTER_MAX_ANCHORS; ++i) {
    anchors[i][0] = 0.0F;
    anchors[i][1] = 0.0F;
    anchors[i][2] = 0.0F;
  }
  size_t const limit = std::min(numAnchors, activeNumAnchors);
  for (size_t i = 0; i < limit; ++i) {
    anchors[i][0] = activeAnchors[i][0];
    anchors[i][1] = activeAnchors[i][1];
    anchors[i][2] = activeAnchors[i][2];
  }
  return anchors;
}

static std::array<float, HANGPRINTER_MAX_ANCHORS> originLengths(size_t numAnchors) {
  std::array<float, HANGPRINTER_MAX_ANCHORS> lengths{};
  lengths.fill(0.0F);
  size_t const limit = std::min(numAnchors, activeNumAnchors);
  for (size_t i = 0; i < limit; ++i) {
    lengths[i] = sqrtf(fsquare(activeAnchors[i][0]) + fsquare(activeAnchors[i][1]) + fsquare(activeAnchors[i][2]));
  }
  return lengths;
}

static Flex makeFlex(size_t numAnchors) {
  std::array<std::array<float, 3>, HANGPRINTER_MAX_ANCHORS> anchors{};
  for (size_t i{0}; i < HANGPRINTER_MAX_ANCHORS; ++i) {
    anchors[i][0] = 0.0F;
    anchors[i][1] = 0.0F;
    anchors[i][2] = 0.0F;
  }
  size_t const limit = std::min(numAnchors, activeNumAnchors);
  for (size_t i{0}; i < limit; ++i) {
    anchors[i][0] = activeAnchors[i][0];
    anchors[i][1] = activeAnchors[i][1];
    anchors[i][2] = activeAnchors[i][2];
  }
  Flex flex{anchors, numAnchors};
  if (g_hasConfig) {
    g_flexConfig.providedAnchors = g_configAnchors;
    flex.ApplyConfig(g_flexConfig, numAnchors);
  }
  flex.SetFlexEnabled(g_useFlex);
  return flex;
}

static float norm3(const float p[3]) {
  return sqrtf(fsquare(p[0]) + fsquare(p[1]) + fsquare(p[2]));
}

static float normSquared(const float p[3]) {
  return fsquare(p[0]) + fsquare(p[1]) + fsquare(p[2]);
}

struct LmResult {
  bool converged{false};
  size_t iterations{0};
  float cost{0.0F};
};

static float evaluateCost(const Flex &flex, const float pos[3],
                          const std::array<float, HANGPRINTER_MAX_ANCHORS> &targetSteps, size_t numAnchors,
                          std::array<float, HANGPRINTER_MAX_ANCHORS> &predicted,
                          std::array<float, HANGPRINTER_MAX_ANCHORS> &residual) {
  predicted.fill(0.0F);
  residual.fill(0.0F);
  ssize_t predictedSteps[HANGPRINTER_MAX_ANCHORS] = {0};
  flex.CartesianToMotorSteps(pos, predictedSteps);
  for (size_t i{0}; i < numAnchors; ++i) {
    predicted[i] = static_cast<float>(predictedSteps[i]);
  }
  float cost = 0.0F;
  for (size_t i = 0; i < numAnchors; ++i) {
    residual[i] = predicted[i] - targetSteps[i];
    cost += residual[i] * residual[i];
  }
  return 0.5F * cost;
}

static LmResult refineWithLevenbergMarquardt(float pos[3], const Flex &flex,
                                             const std::array<float, HANGPRINTER_MAX_ANCHORS> &targetSteps,
                                             size_t numAnchors) {
  constexpr float jacStep = 0.5F;
  constexpr float lambdaInit = 1e-2F;
  constexpr float lambdaUp = 6.0F;
  constexpr float lambdaDown = 0.45F;
  constexpr float gradTol = 5e-3F;
  constexpr float stepTolAbs = 5e-3F;
  constexpr float stepTolRel = 5e-5F;
  constexpr float costTolRel = 1e-6F;
  constexpr size_t maxIters = 40;
  constexpr float costAccept = 1e5F;
  constexpr float costConverged = 5e3F;

  std::array<float, HANGPRINTER_MAX_ANCHORS> predicted{};
  std::array<float, HANGPRINTER_MAX_ANCHORS> residual{};
  LmResult result{};

  float cost = evaluateCost(flex, pos, targetSteps, numAnchors, predicted, residual);
  result.cost = cost;
  float lambda = lambdaInit;

  for (size_t iter{0}; iter < maxIters; ++iter) {
    ++result.iterations;
    float J[HANGPRINTER_MAX_ANCHORS][3] = {{0.0F}};

    // Numerical Jacobian of the residuals wrt xyz
    for (size_t axis{0}; axis < 3; ++axis) {
      float shifted[3];
      Copy3(pos, shifted);
      shifted[axis] += jacStep;
      std::array<float, HANGPRINTER_MAX_ANCHORS> predShift{};
      std::array<float, HANGPRINTER_MAX_ANCHORS> resShift{};
      ssize_t predShiftSteps[HANGPRINTER_MAX_ANCHORS] = {0};
      flex.CartesianToMotorSteps(shifted, predShiftSteps);
      for (size_t i{0}; i < numAnchors; ++i) {
        predShift[i] = static_cast<float>(predShiftSteps[i]);
      }
      for (size_t i{0}; i < numAnchors; ++i) {
        J[i][axis] = (predShift[i] - predicted[i]) / jacStep;
      }
    }

    float g[3] = {0.0F, 0.0F, 0.0F};
    float H[3][3] = {{0.0F, 0.0F, 0.0F}, {0.0F, 0.0F, 0.0F}, {0.0F, 0.0F, 0.0F}};
    for (size_t i{0}; i < numAnchors; ++i) {
      g[0] += J[i][0] * residual[i];
      g[1] += J[i][1] * residual[i];
      g[2] += J[i][2] * residual[i];

      H[0][0] += J[i][0] * J[i][0];
      H[0][1] += J[i][0] * J[i][1];
      H[0][2] += J[i][0] * J[i][2];
      H[1][0] += J[i][1] * J[i][0];
      H[1][1] += J[i][1] * J[i][1];
      H[1][2] += J[i][1] * J[i][2];
      H[2][0] += J[i][2] * J[i][0];
      H[2][1] += J[i][2] * J[i][1];
      H[2][2] += J[i][2] * J[i][2];
    }

    FixedMatrix<float, 3, 4> system;
    for (size_t r{0}; r < 3; ++r) {
      for (size_t c{0}; c < 3; ++c) {
        system(r, c) = H[r][c];
      }
      system(r, r) += lambda;
    }
    system(0, 3) = -g[0];
    system(1, 3) = -g[1];
    system(2, 3) = -g[2];

    if (!system.GaussJordan(3, 4)) {
      lambda *= lambdaUp;
      continue;
    }

    float delta[3];
    Set3(delta, system(0, 3), system(1, 3), system(2, 3));
    float gradNorm = sqrtf(fsquare(g[0]) + fsquare(g[1]) + fsquare(g[2]));
    float stepNorm = norm3(delta);
    float relStep = stepNorm / std::max(1.0F, norm3(pos));
    if ((stepNorm < stepTolAbs || relStep < stepTolRel) && gradNorm < gradTol && cost < costConverged) {
      result.converged = true;
      break;
    }

    float candidate[3];
    Set3(candidate, pos[0] + delta[0], pos[1] + delta[1], pos[2] + delta[2]);
    std::array<float, HANGPRINTER_MAX_ANCHORS> predCandidate{};
    std::array<float, HANGPRINTER_MAX_ANCHORS> resCandidate{};
    float candidateCost = evaluateCost(flex, candidate, targetSteps, numAnchors, predCandidate, resCandidate);

    if (candidateCost < cost) {
      float improvement = cost - candidateCost;
      Copy3(candidate, pos);
      predicted = predCandidate;
      residual = resCandidate;
      cost = candidateCost;
      lambda = std::max(lambda * lambdaDown, 1e-6F);
      result.cost = cost;
      float scaledTol = costTolRel * std::max(1.0F, cost);
      stepNorm = norm3(delta);
      relStep = stepNorm / std::max(1.0F, norm3(pos));
      if (improvement < scaledTol && (stepNorm < stepTolAbs || relStep < stepTolRel) && cost < costConverged) {
        result.converged = true;
        break;
      }
    } else {
      lambda *= lambdaUp;
    }
  }

  if (!result.converged && cost < costAccept) {
    result.converged = true;
  }

  return result;
}



// Ordinary least squares estimate following Pott et al. (IROS 2015).
// We eliminate the ||r||^2 term by subtracting one equation from the rest,
// yielding a linear system in r that we solve via normal equations.
static bool pottLinearEstimate(const std::array<std::array<float, 3>, HANGPRINTER_MAX_ANCHORS> &anchors,
                               const float distances[HANGPRINTER_MAX_ANCHORS],
                               size_t numAnchors, float machinePos[3]) {
  if (numAnchors < 4) {
    return false;
  }

  const size_t ref = numAnchors - 1;  // matches eq. (22)/(25): subtract the last cable
  const float refNormSq = normSquared(anchors[ref].data());
  const float refLenSq = fsquare(distances[ref]);

  float ata[3][3] = {{0.0F, 0.0F, 0.0F}, {0.0F, 0.0F, 0.0F}, {0.0F, 0.0F, 0.0F}};
  float atb[3] = {0.0F, 0.0F, 0.0F};
  size_t rows{0};

  for (size_t i{0}; i < numAnchors; ++i) {
    if (i == ref) {
      continue;
    }
    const float row[3] = {
        2.0F * (anchors[ref][0] - anchors[i][0]),
        2.0F * (anchors[ref][1] - anchors[i][1]),
        2.0F * (anchors[ref][2] - anchors[i][2])};
    const float rhs = refNormSq - normSquared(anchors[i].data()) - refLenSq + fsquare(distances[i]);

    for (size_t r{0}; r < 3; ++r) {
      atb[r] += row[r] * rhs;
      for (size_t c{0}; c < 3; ++c) {
        ata[r][c] += row[r] * row[c];
      }
    }
    ++rows;
  }

  if (rows < 3) {
    return false;
  }

  FixedMatrix<float, 3, 4> system;
  for (size_t r{0}; r < 3; ++r) {
    for (size_t c{0}; c < 3; ++c) {
      system(r, c) = ata[r][c];
    }
    system(r, 3) = atb[r];
  }

  if (!system.GaussJordan(3, 4)) {
    return false;
  }

  Set3(machinePos, system(0, 3), system(1, 3), system(2, 3));
  return true;
}

void ForwardTransform(float distances[HANGPRINTER_MAX_ANCHORS], float machinePos[3], size_t numAnchors) {
  auto const anchors = anchorSet(numAnchors);
  if (!pottLinearEstimate(anchors, distances, numAnchors, machinePos)) {
    Zero3(machinePos);
  }
}


LmResult MotorStepsToCartesian(std::array<float, HANGPRINTER_MAX_ANCHORS> const motorPos, float machinePos[3], size_t numAnchors)
{
  Flex const flex = makeFlex(numAnchors);
  auto const origins = originLengths(numAnchors);
  auto const anchorsArr = anchorSet(numAnchors);

  const auto targetSteps = motorDegreesToSteps(motorPos, g_stepsPerDegree, numAnchors);
  const auto payouts = motorStepsToRelativePayouts(flex, targetSteps, numAnchors);
  float distances[HANGPRINTER_MAX_ANCHORS]{0.0F};

  for (size_t i{0}; i < numAnchors; ++i) {
    distances[i] = payouts[i] + origins[i];
  }

  // First pass: rigid assumption to get a decent seed
  ForwardTransform(distances, machinePos, numAnchors);

  // Second pass: invert the flex-aware motor model with a damped LSQ solve
  float minAnchorZ = anchorsArr[0][2];
  float maxAnchorZ = minAnchorZ;
  for (size_t i = 0; i < numAnchors; ++i) {
    minAnchorZ = std::min(minAnchorZ, anchorsArr[i][2]);
    maxAnchorZ = std::max(maxAnchorZ, anchorsArr[i][2]);
  }
  bool const coplanar = (maxAnchorZ - minAnchorZ) < 1e-3F;
  float const planeZ = 0.5F * (minAnchorZ + maxAnchorZ);

  std::vector<std::array<float, 3>> seeds;
  seeds.reserve(coplanar ? 2U : 1U);
  seeds.push_back({machinePos[0], machinePos[1], machinePos[2]});
  if (coplanar) {
    float mirror[3];
    Copy3(machinePos, mirror);
    mirror[2] = planeZ - std::abs(mirror[2] - planeZ);
    seeds.push_back({mirror[0], mirror[1], mirror[2]});
  }

  float bestPos[3];
  Copy3(machinePos, bestPos);
  LmResult bestLm{};
  float bestCost = std::numeric_limits<float>::infinity();
  float bestPlaneBias = std::numeric_limits<float>::infinity();
  for (const auto &seed : seeds) {
    float pos[3];
    Set3(pos, seed[0], seed[1], seed[2]);
    LmResult lm = refineWithLevenbergMarquardt(pos, flex, targetSteps, numAnchors);
    std::array<float, HANGPRINTER_MAX_ANCHORS> predicted{};
    std::array<float, HANGPRINTER_MAX_ANCHORS> residual{};
    float finalCost = evaluateCost(flex, pos, targetSteps, numAnchors, predicted, residual);
    lm.cost = finalCost;
    float const planeBias = coplanar ? std::abs(pos[2] - planeZ) : std::abs(pos[2]);
    bool better = finalCost < bestCost;
    if (!better && std::abs(finalCost - bestCost) < 1e-6F) {
      better = planeBias < bestPlaneBias;
    }
    if (better) {
      bestCost = finalCost;
      Copy3(pos, bestPos);
      bestLm = lm;
      bestPlaneBias = planeBias;
    }
  }

  Copy3(bestPos, machinePos);
  return bestLm;
}

LmResult MotorStepsToCartesianNoFlex(std::array<float, HANGPRINTER_MAX_ANCHORS> const motorPos, float machinePos[3], size_t const numAnchors)
{
  float distances[HANGPRINTER_MAX_ANCHORS]{0.0F};
  Flex const flex = makeFlex(numAnchors);
  auto const origins = originLengths(numAnchors);

  const auto targetSteps = motorDegreesToSteps(motorPos, g_stepsPerDegree, numAnchors);
  const auto payouts = motorStepsToRelativePayouts(flex, targetSteps, numAnchors);
  for (size_t i = 0; i < numAnchors; ++i) {
    distances[i] = payouts[i] + origins[i];
  }
  ForwardTransform(distances, machinePos, numAnchors);
  return LmResult{true, 0, 0.0F};
}

#ifndef RUN_DATASET_CLI
int main(){
  float machinePos[3] = {0.0F};
  size_t constexpr numAnchors = 5;
  std::vector<std::array<float, numAnchors>> motorPoss = {
       // No flex float
       //{  -369.97133086,   -375.66959393,    316.34560633,    321.94609589,   1077.75975713},
       //{ -5759.01057516,  12615.08424755,  12275.59850843,  -6281.97726753, -13229.98337407},
       //{ -2060.97219543,  15716.33224264,  15602.69034285,  -2227.35643322, -27381.62276038},
       //{  1442.4251883 ,  10668.27508761,   1463.3685043 , -10512.72933158,   1849.83037262},
       //{  3159.98245383,  11763.18458403,   3277.83725587,  -7486.81252308, -17322.05908512},
       //{  7291.94468887,  14266.33816963,   6743.79551879,  -1553.68867173, -36100.64439146},
       //{ 10090.57203732,  10675.889441  ,  -7542.39424108,  -8463.82172607,   6068.07267818},
       //{ 11669.77976994,  12405.8842912 ,  -5005.52677327,  -6115.64295821, -14676.39535396},
       //{ 16129.59499481,  16299.63450814,  -1127.9130486 ,  -1373.47262378, -29820.36571367},
       //{-10122.43960565,   1100.72500198,  10138.58559936,   1439.38883774,   3605.756548  },
       //{ -7527.74534992,   3176.81909782,  11551.45807825,   2977.18307984, -16695.41664699},
       //{ -2531.87450143,   7228.3147109 ,  14207.41418159,   5938.05560439, -33823.45808762},
       //{ -7398.16588201,  10779.40735575,  10135.92434965,  -8409.43737118,   3330.02537493},
       //{  2207.56498303,   2107.80296987,    860.35188277,    963.14232699, -17745.30959353},
       //{  6582.41640758,   5361.04628015,   5608.31555101,   6823.30727184, -40219.08056667},
       //{  9809.00939173,    977.4905076 ,  -9827.85176463,   1377.48954933,   4119.45515998},
       //{ 11655.94023884,   3460.42828979,  -7629.63832939,   2739.08083977, -16597.3181957 },
       //{ 13385.27733777,   6915.40099512,  -2118.11173865,   5637.00997696, -33863.99419124},
       //{ -8108.90080311,  -7342.20860536,  10353.26565632,   9859.27771014,   3267.94097714},
       //{ -6116.93384181,  -5267.96158535,  12609.82866003,  12052.1408033 , -14452.27937288},
       //{ -2290.52818859,  -1396.80907196,  15701.50047006,  15083.33018867, -28278.36387567},
       //{   734.77431785,  -9739.7352902 ,   1582.85973463,   9727.42550404,   3997.73874831},
       //{  2473.96096152,  -7017.4007458 ,   3574.18124601,  11142.58224923, -17338.278132  },
       //{  6168.36875155,  -2680.22457923,   7234.30238782,  14510.73989763, -33810.94743147},
       //{ 11178.91365375,  -7734.00545613,  -8529.47143446,  10680.97899928,   3344.9573659 },
       //{ 12148.6236308 ,  -6352.25541301,  -5979.22868207,  12390.52086778, -12429.90917227},
       //{ 14529.08862584,  -2070.20634574,   -749.1973495 ,  15459.74674515, -29542.51506619}
       // With flex max 120 target 20
       // This flex data is not completely perfect because it was generated by
       // auto-calibration-simulation-for-hangprinter, which has a slightly altered flex function,
       // given that it tries to predict flex in a dataset that was presumably collected while in torque mode,
       // which is different to planning flex compensation in a motion planner.
       // It should however, be very close, and we should see the flex based solution perform better
       // than the NoFlex solution.
       {  -369.47366890,   -375.18362935,    318.27641438,    323.88876891,   1076.68163402},
       { -5980.29607895,  12630.56774248,  12288.67350302,  -6506.18962476, -13348.06053879},
       { -2353.64278337,  15870.99892165,  15755.46225500,  -2522.71380922, -27477.49741579},
       {  1433.28912224,  10685.68516553,   1454.31086905, -10542.99803343,   1813.47411829},
       {  3112.53568603,  11779.51141393,   3231.55807349,  -7609.55533435, -17364.20990461},
       {  7221.24317502,  14331.47424095,   6657.95387927,  -1853.21287105, -36135.10874008},
       { 10106.78583366,  10693.29200030,  -7583.66231627,  -8505.26876850,   6010.84493879},
       { 11680.14400927,  12421.57492733,  -5209.71780789,  -6326.70127134, -14780.55685279},
       { 16309.54520647,  16482.81831770,  -1424.01387322,  -1674.11174073, -29909.99659944},
       {-10145.44532568,   1094.96136691,  10156.51947369,   1434.73615456,   3572.60726310},
       { -7640.99960502,   3134.81886277,  11567.99443696,   2933.32488052, -16735.05779004},
       { -2825.34894707,   7163.91339055,  14266.90144144,   5840.37464568, -33865.11200386},
       { -7448.08057312,  10796.70751776,  10151.74389637,  -8459.78905687,   3271.18757879},
       {  2211.41905092,   2111.20882241,    858.18022603,    961.42598207, -17727.66189890},
       {  6585.49993026,   5349.29768666,   5599.61645498,   6829.22955353, -40179.35611831},
       {  9827.26906637,    973.41612678,  -9847.89764725,   1374.65365736,   4088.32777321},
       { 11672.37320821,   3419.76976053,  -7745.30493425,   2691.62201517, -16638.39998295},
       { 13421.03929287,   6834.73758758,  -2414.14469240,   5523.60605573, -33907.52745615},
       { -8153.62357389,  -7386.54442994,  10370.98726659,   9875.86705528,   3214.03835550},
       { -6347.85480184,  -5493.48884529,  12625.31736324,  12063.42984255, -14568.06462464},
       { -2585.49492187,  -1676.70121477,  15851.52670557,  15223.11520330, -28367.04177068},
       {   730.23171944,  -9759.54189457,   1580.93148691,   9745.76583762,   3967.14372473},
       {  2429.55959648,  -7123.34974121,   3539.66195357,  11159.52316296, -17372.69974680},
       {  6079.30436810,  -2972.78187516,   7172.81870678,  14578.78537233, -33851.97153806},
       { 11195.81863308,  -7791.69855043,  -8587.42819506,  10696.72883673,   3279.60983059},
       { 12162.75651477,  -6552.47720614,  -6177.61954587,  12406.22670936, -12538.57963324},
       { 14653.37178962,  -2366.53557957,  -1021.48237225,  15599.48126071, -29623.47054342}
  };

  std::vector<std::array<float, 3>> expectedPoss = {
       {{  17.9255679F ,  -17.6352632F ,  -27.497151F   }},
       {{-523.885148F  , -501.061599F  ,  507.741532F   }},
       {{-538.35251F   , -530.255594F  ,  953.040004F   }},
       {{-545.189816F  ,   -0.55803779F,   26.4689901F  }},
       {{-520.999273F  ,   -3.27341154F,  537.019049F   }},
       {{-470.799477F  ,   16.5498517F , 1047.17018F    }},
       {{-505.362595F  ,  467.529134F  ,  -42.5453256F  }},
       {{-513.234032F  ,  464.122399F  ,  533.480869F   }},
       {{-538.29312F   ,  526.060302F  , 1030.39159F    }},
       {{   8.98405788F, -520.642383F  ,  -26.6148823F  }},
       {{  -5.52678502F, -514.840431F  ,  517.628213F   }},
       {{ -38.6000122F , -492.617793F  ,  991.936222F   }},
       {{-507.629503F  , -465.97604F   ,   31.7537695F  }},
       {{ -30.5601452F ,   35.9665477F ,  458.719776F   }},
       {{  43.2898928F ,   28.8400594F , 1046.72968F    }},
       {{  10.5874156F ,  504.407891F  ,  -44.2588518F  }},
       {{ -19.9804722F ,  520.41744F   ,  517.004705F   }},
       {{ -37.9958866F ,  454.266612F  ,  975.222737F   }},
       {{ 455.930483F  , -487.688259F  ,   26.0515823F  }},
       {{ 482.712486F  , -520.125685F  ,  535.481389F   }},
       {{ 495.517745F  , -539.35609F   ,  965.228753F   }},
       {{ 500.096373F  ,  -22.437457F  ,  -42.0139801F  }},
       {{ 490.657689F  ,  -30.4215669F ,  527.319817F   }},
       {{ 506.742907F  ,  -31.9689121F ,  998.360926F   }},
       {{ 490.590662F  ,  523.118645F  ,   41.4092948F  }},
       {{ 517.848381F  ,  501.639033F  ,  482.878157F   }},
       {{ 525.399857F  ,  459.863258F  ,  981.665044F   }}
  };

  std::vector<std::array<float, 3>> errsWithFlex{};
  std::vector<std::array<float, 3>> errsNoFlex{};
  for (size_t i{0}; i < motorPoss.size(); ++i) {
    std::array<float, numAnchors> const motorPos = motorPoss[i];
    MotorStepsToCartesian(motorPos, machinePos, numAnchors);
    errsWithFlex.push_back({expectedPoss[i][0] - machinePos[0], expectedPoss[i][1] - machinePos[1], expectedPoss[i][2] - machinePos[2]});
    MotorStepsToCartesianNoFlex(motorPos, machinePos, numAnchors);
    errsNoFlex.push_back({expectedPoss[i][0] - machinePos[0], expectedPoss[i][1] - machinePos[1], expectedPoss[i][2] - machinePos[2]});
    //std::cout << machinePos << '\n';
  }


  float totErr = 0.0F;
  float totErrNoFlex = 0.0F;
  for (size_t i{0}; i < motorPoss.size(); ++i) {
    totErr += std::abs(errsWithFlex[i][0]);
    totErr += std::abs(errsWithFlex[i][1]);
    totErr += std::abs(errsWithFlex[i][2]);
    totErrNoFlex += std::abs(errsNoFlex[i][0]);
    totErrNoFlex += std::abs(errsNoFlex[i][1]);
    totErrNoFlex += std::abs(errsNoFlex[i][2]);
    //std::cout << std::abs(errsWithFlex[i][0]) - std::abs(errsNoFlex[i][0])
    //          << ", "
    //          << std::abs(errsWithFlex[i][1]) - std::abs(errsNoFlex[i][1])
    //          << ", "
    //          << std::abs(errsWithFlex[i][2]) - std::abs(errsNoFlex[i][2])
    //          << "\n";
    std::cout << errsWithFlex[i] << '\n';
  }
  std::cout << "With flex: " << totErr/motorPoss.size() << '\n';
  std::cout << "No flex: " << totErrNoFlex/motorPoss.size() << '\n';
  return 0;
}
#else
int main() {
  std::ios::sync_with_stdio(false);
  std::string line;
  while (std::getline(std::cin, line)) {
    if (line.empty()) {
      continue;
    }
    if (line.rfind("CFG", 0) == 0) {
      if (!parseConfigLine(line)) { std::cerr << "Invalid CFG record\n"; return 1; }
      continue;
    }

    std::istringstream iss(line);
    size_t numAnchors = 0;
    int useFlexInt = 1;
    if (!(iss >> numAnchors >> useFlexInt)) {
      std::cout << "fail 0 0 0 0 0 0\n";
      continue;
    }
    if (numAnchors == 0 || numAnchors > HANGPRINTER_MAX_ANCHORS) {
      std::cout << "fail 0 0 0 0 0 0\n";
      continue;
    }

    std::array<float, HANGPRINTER_MAX_ANCHORS> motorPos{};
    motorPos.fill(0.0F);
    for (size_t i{0}; i < numAnchors; ++i) {
      if (!(iss >> motorPos[i])) {
        std::cout << "fail 0 0 0 0 0 0\n";
        continue;
      }
    }

    std::vector<std::array<float, 3>> anchors(numAnchors);
    for (size_t i{0}; i < numAnchors; ++i) {
      if (!(iss >> anchors[i][0] >> anchors[i][1] >> anchors[i][2])) {
        std::cout << "fail 0 0 0 0 0 0\n";
        continue;
      }
    }
    g_useFlex = useFlexInt != 0;
    setActiveAnchors(anchors);

    float machinePos[3] = {0.0F, 0.0F, 0.0F};
    auto const start = std::chrono::steady_clock::now();
    LmResult result = useFlexInt ? MotorStepsToCartesian(motorPos, machinePos, numAnchors)
                                 : MotorStepsToCartesianNoFlex(motorPos, machinePos, numAnchors);
    auto const end = std::chrono::steady_clock::now();
    double const ms = std::chrono::duration<double, std::milli>(end - start).count();

    std::cout << (result.converged ? "ok" : "fail") << ' ' << machinePos[0] << ' ' << machinePos[1] << ' ' << machinePos[2]
              << ' ' << result.iterations << ' ' << result.cost << ' ' << ms << '\n';
  }
  return 0;
}
#endif
