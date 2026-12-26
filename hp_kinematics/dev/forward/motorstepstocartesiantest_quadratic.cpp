#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <iostream>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

#include "encoder_transforms.hpp"
#include <util.hpp>
#include "sheave_snapshot.hpp"
#include "spool_snapshot.hpp"
#define HP_FORWARD_MAX_AXES HANGPRINTER_MAX_ANCHORS
#include "../../include/forward_solver.h"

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

// Driver for the portable translation-only quadratic and damped solvers.

static float g_stepsPerDegree = 25.0F / 360.0F;

// Borrowed from hangprinter-flex-compensation (cross shaped lower anchors + top anchor)
constexpr float fourAnchors[4][3] = {
    {16.4F, -1610.98F, -131.53F},
    {1314.22F, 1268.14F, -121.28F},
    {-1415.73F, 707.61F, -121.82F},
    {0.0F, 0.0F, 2299.83F},
};

constexpr float fiveAnchors[5][3] = {
    {0.0F, -2000.0F, -120.0F},
    {2000.0F, 0.0F, -120.0F},
    {0.0F, 2000.0F, -120.0F},
    {-2000.0F, 0.0F, -120.0F},
    {0.0F, 0.0F, 2000.0F},
};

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
static int g_anchorMode = HP_ANCHORS_NONE;
static size_t g_configAnchors{0};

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
  g_anchorMode = HP_ANCHORS_NONE;
  iss >> std::ws;
  if (!iss.eof() && iss.peek() != 'B' && iss.peek() != 'S' && !(iss >> g_anchorMode)) return false;
  if (!readPhysicsSnapshots(iss, cfg, count)) return false;
  cfg.hasGuyWireLengths = hasGuyWireLengths && count > 0;

  g_configAnchors = count;
  g_flexConfig = cfg;
  g_hasConfig = true;
  g_stepsPerDegree = stepsPerRev / 360.0F;
  return true;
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

hp_forward_result SolveHybrid(const Flex &flex, const float linePositions[], float initial[3],
                              float eta, float tol, size_t halleyIters, size_t maxIters,
                              size_t numAnchors) noexcept {
  hp_line_geometry lines[HANGPRINTER_MAX_ANCHORS];
  if (numAnchors != flex.numAnchors || numAnchors > HANGPRINTER_MAX_ANCHORS)
    return {{0, 0, 0}, INFINITY, 0, HP_FORWARD_INVALID};
  for (size_t i = 0; i < numAnchors; ++i)
    lines[i] = {flex.anchors[i], flex.swivelAxes[i], flex.pulleyRadii[i]};
  const hp_forward_corrections corrections = [](const void *context, const float pos[3], float *out) {
    static_cast<const Flex *>(context)->PayoutCorrections(pos, out);
  };
  const hp_forward_problem problem{numAnchors, g_anchorMode, lines, flex.distancesOrigin.data(),
                                   linePositions, flex.flexEnabled ? corrections : nullptr, &flex};
  const hp_forward_options options{eta, tol, halleyIters, maxIters, 0};
  hp_forward_workspace work;
  return hp_forward_solve(&problem, initial, &options, &work);
}

#ifndef RUN_DATASET_CLI
int main() {
  constexpr size_t numAnchors = 5;
  Flex const flex = makeFlex(numAnchors);

  // Dataset from motorstepstocartesiantest.cpp ("With flex max 120 target 20")
  std::vector<std::array<float, HANGPRINTER_MAX_ANCHORS>> motorPoss = {
      {-369.47366890F, -375.18362935F, 318.27641438F, 323.88876891F, 1076.68163402F},
      {-5980.29607895F, 12630.56774248F, 12288.67350302F, -6506.18962476F, -13348.06053879F},
      {-2353.64278337F, 15870.99892165F, 15755.46225500F, -2522.71380922F, -27477.49741579F},
      {1433.28912224F, 10685.68516553F, 1454.31086905F, -10542.99803343F, 1813.47411829F},
      {3112.53568603F, 11779.51141393F, 3231.55807349F, -7609.55533435F, -17364.20990461F},
      {7221.24317502F, 14331.47424095F, 6657.95387927F, -1853.21287105F, -36135.10874008F},
      {10106.78583366F, 10693.29200030F, -7583.66231627F, -8505.26876850F, 6010.84493879F},
      {11680.14400927F, 12421.57492733F, -5209.71780789F, -6326.70127134F, -14780.55685279F},
      {16309.54520647F, 16482.81831770F, -1424.01387322F, -1674.11174073F, -29909.99659944F},
      {-10145.44532568F, 1094.96136691F, 10156.51947369F, 1434.73615456F, 3572.60726310F},
      {-7640.99960502F, 3134.81886277F, 11567.99443696F, 2933.32488052F, -16735.05779004F},
      {-2825.34894707F, 7163.91339055F, 14266.90144144F, 5840.37464568F, -33865.11200386F},
      {-7448.08057312F, 10796.70751776F, 10151.74389637F, -8459.78905687F, 3271.18757879F},
      {2211.41905092F, 2111.20882241F, 858.18022603F, 961.42598207F, -17727.66189890F},
      {6585.49993026F, 5349.29768666F, 5599.61645498F, 6829.22955353F, -40179.35611831F},
      {9827.26906637F, 973.41612678F, -9847.89764725F, 1374.65365736F, 4088.32777321F},
      {11672.37320821F, 3419.76976053F, -7745.30493425F, 2691.62201517F, -16638.39998295F},
      {13421.03929287F, 6834.73758758F, -2414.14469240F, 5523.60605573F, -33907.52745615F},
      {-8153.62357389F, -7386.54442994F, 10370.98726659F, 9875.86705528F, 3214.03835550F},
      {-6347.85480184F, -5493.48884529F, 12625.31736324F, 12063.42984255F, -14568.06462464F},
      {-2585.49492187F, -1676.70121477F, 15851.52670557F, 15223.11520330F, -28367.04177068F},
      {730.23171944F, -9759.54189457F, 1580.93148691F, 9745.76583762F, 3967.14372473F},
      {2429.55959648F, -7123.34974121F, 3539.66195357F, 11159.52316296F, -17372.69974680F},
      {6079.30436810F, -2972.78187516F, 7172.81870678F, 14578.78537233F, -33851.97153806F},
      {11195.81863308F, -7791.69855043F, -8587.42819506F, 10696.72883673F, 3279.60983059F},
      {12162.75651477F, -6552.47720614F, -6177.61954587F, 12406.22670936F, -12538.57963324F},
      {14653.37178962F, -2366.53557957F, -1021.48237225F, 15599.48126071F, -29623.47054342F},
  };

  std::vector<std::array<float, 3>> expectedPoss = {
      {{17.9255679F, -17.6352632F, -27.497151F}},
      {{-523.885148F, -501.061599F, 507.741532F}},
      {{-538.35251F, -530.255594F, 953.040004F}},
      {{-545.189816F, -0.55803779F, 26.4689901F}},
      {{-520.999273F, -3.27341154F, 537.019049F}},
      {{-470.799477F, 16.5498517F, 1047.17018F}},
      {{-505.362595F, 467.529134F, -42.5453256F}},
      {{-513.234032F, 464.122399F, 533.480869F}},
      {{-538.29312F, 526.060302F, 1030.39159F}},
      {{8.98405788F, -520.642383F, -26.6148823F}},
      {{-5.52678502F, -514.840431F, 517.628213F}},
      {{-38.6000122F, -492.617793F, 991.936222F}},
      {{-507.629503F, -465.97604F, 31.7537695F}},
      {{-30.5601452F, 35.9665477F, 458.719776F}},
      {{43.2898928F, 28.8400594F, 1046.72968F}},
      {{10.5874156F, 504.407891F, -44.2588518F}},
      {{-19.9804722F, 520.41744F, 517.004705F}},
      {{-37.9958866F, 454.266612F, 975.222737F}},
      {{455.930483F, -487.688259F, 26.0515823F}},
      {{482.712486F, -520.125685F, 535.481389F}},
      {{495.517745F, -539.35609F, 965.228753F}},
      {{500.096373F, -22.437457F, -42.0139801F}},
      {{490.657689F, -30.4215669F, 527.319817F}},
      {{506.742907F, -31.9689121F, 998.360926F}},
      {{490.590662F, 523.118645F, 41.4092948F}},
      {{517.848381F, 501.639033F, 482.878157F}},
      {{525.399857F, 459.863258F, 981.665044F}},
  };

  float totalErrHalley = 0.0F;
  float totalErrHybrid = 0.0F;
  float totalErrLm = 0.0F;

  std::cout << "idx, halley_err(mm), hybrid_err(mm), lm_err(mm), halley_it, hybrid_it, lm_it\n";
  float seed[3] = {0.0F, 0.0F, 0.0F};
  for (size_t i = 0; i < motorPoss.size(); ++i) {
    const auto steps = motorDegreesToSteps(motorPoss[i], g_stepsPerDegree, numAnchors);
    const auto linePositions = motorStepsToRelativePayouts(flex, steps, numAnchors);

    hp_forward_result halley =
        SolveHybrid(flex, linePositions.data(), seed, 1e-3F, 1e-3F, 20, 20, numAnchors);
    hp_forward_result hybrid =
        SolveHybrid(flex, linePositions.data(), seed, 1e-3F, 1e-3F, 3, 30, numAnchors);
    hp_forward_result lm = SolveHybrid(flex, linePositions.data(), seed, 1e-3F, 1e-3F, 0, 30, numAnchors);

    float halleyErr[3] = { 0.0F };
    halleyErr[0] = expectedPoss[i][0] - halley.pos[0];
    halleyErr[1] = expectedPoss[i][1] - halley.pos[1];
    halleyErr[2] = expectedPoss[i][2] - halley.pos[2];
    float hybridErr[3] = { 0.0F };
    hybridErr[0] = expectedPoss[i][0] - hybrid.pos[0];
    hybridErr[1] = expectedPoss[i][1] - hybrid.pos[1];
    hybridErr[2] = expectedPoss[i][2] - hybrid.pos[2];
    float lmErr[3] = { 0.0F };
    lmErr[0] = expectedPoss[i][0] - lm.pos[0];
    lmErr[1] = expectedPoss[i][1] - lm.pos[1];
    lmErr[2] = expectedPoss[i][2] - lm.pos[2];
    float halleyNorm = norm(halleyErr);
    float hybridNorm = norm(hybridErr);
    float lmNorm = norm(lmErr);
    totalErrHalley += halleyNorm;
    totalErrHybrid += hybridNorm;
    totalErrLm += lmNorm;

    std::cout << i << ", " << halleyNorm << ", " << hybridNorm << ", " << lmNorm << ", " << halley.iterations << ", "
              << hybrid.iterations << ", " << lm.iterations << '\n';

    // Warm start from previous pose to mirror controller behaviour
    Copy3(halley.pos, seed);
  }

  const float n = static_cast<float>(motorPoss.size());
  std::cout << "Mean error (Halley): " << (totalErrHalley / n) << " mm\n";
  std::cout << "Mean error (Hybrid Halley->LM): " << (totalErrHybrid / n) << " mm\n";
  std::cout << "Mean error (LM baseline): " << (totalErrLm / n) << " mm\n";
  return 0;
}
#else
int main(int argc, char **argv) {
  const bool showPayouts = argc == 2 && std::string(argv[1]) == "--payouts";
  if (argc != 1 && !showPayouts) {
    std::cerr << "Usage: solver_quadratic [--payouts]\n";
    return 2;
  }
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
    for (size_t i = 0; i < numAnchors; ++i)
      iss >> motorPos[i];
    std::vector<std::array<float, 3>> anchors(numAnchors);
    for (auto &anchor : anchors)
      iss >> anchor[0] >> anchor[1] >> anchor[2];
    if (!iss) {
      std::cout << "fail 0 0 0 0 0 0\n";
      continue;
    }
    g_useFlex = useFlexInt != 0;
    setActiveAnchors(anchors);

    Flex const flex = makeFlex(numAnchors);
    const auto steps = motorDegreesToSteps(motorPos, g_stepsPerDegree, numAnchors);
    const auto linePositions = motorStepsToRelativePayouts(flex, steps, numAnchors);
    if (showPayouts) {
      std::cout.precision(std::numeric_limits<float>::max_digits10);
      for (size_t i = 0; i < numAnchors; ++i)
        std::cout << linePositions[i] << (i + 1 == numAnchors ? '\n' : ' ');
      continue;
    }

    float seed[3] = {0.0F, 0.0F, 0.0F};
    auto const start = std::chrono::steady_clock::now();
    hp_forward_result hybrid =
        SolveHybrid(flex, linePositions.data(), seed, 1e-3F, 1e-3F, 3, 30, numAnchors);
    auto const end = std::chrono::steady_clock::now();
    double const ms = std::chrono::duration<double, std::milli>(end - start).count();

    std::cout << (hybrid.status == HP_FORWARD_CONVERGED ? "ok" : "fail") << ' ' << hybrid.pos[0] << ' ' << hybrid.pos[1] << ' '
              << hybrid.pos[2] << ' ' << hybrid.iterations << ' ' << hybrid.cost << ' ' << ms << '\n';
  }
  return 0;
}
#endif
