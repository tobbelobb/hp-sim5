// Batched numerical probe. Python supplies independent reference cases.
#include <chrono>
#include <iostream>
#include <iomanip>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include "probe_settings.hpp"

namespace {
bool nextNonEmptyLine(std::string &line) {
  while (std::getline(std::cin, line)) {
    if (line.find_first_not_of(" \t\r\n") != std::string::npos) {
      return true;
    }
  }
  return false;
}

int runTrajectoryMode() {
  std::string line;
  while (nextNonEmptyLine(line)) {
    std::istringstream iss(line);
    size_t n = 0;
    int algorithm = 0, ignoreG = 0, ignoreP = 0;
    if (!(iss >> n >> algorithm >> ignoreG >> ignoreP)) {
      continue;
    }
    if (n < 1 || n > HANGPRINTER_MAX_ANCHORS) {
      std::cout << "invalid\n";
      continue;
    }
    FlexConfig c;
    int steps = 0;
    if (!(iss >> c.moverWeightKg >> c.lambdaReg >> c.spoolBuildupFactor >> c.spoolFlattening >> c.strainedSpoolStorage >> steps)) {
      continue;
    }
    std::vector<std::array<float, 3>> anchors(n);
    for (auto &a : anchors) for (auto &v : a) iss >> v;
    for (auto a : {&c.minPlannedForce, &c.maxPlannedForce, &c.mechanicalAdvantage,
                   &c.linesPerAxis, &c.guyWireLengths})
      for (int i = 0; i < (int)n; ++i) iss >> (*a)[i];
    for (int i = 0; i < (int)n; ++i) for (auto &v : c.attachments[i]) iss >> v;
    for (int i = 0; i < (int)n; ++i) iss >> c.pulleyRadii[i];
    for (int i = 0; i < (int)n; ++i) for (auto &v : c.swivelAxes[i]) iss >> v;
    for (int i = 0; i < (int)n; ++i) iss >> c.homeTension[i];
    if (!read_probe_settings(iss, n, c)) {
      std::cout << "invalid\n";
      continue;
    }
    c.ignoreGravity = ignoreG; c.ignorePretension = ignoreP;
    c.useTikhonov = algorithm; c.providedAnchors = n;
    c.spoolRadii.fill(75); c.linesPerSpool.fill(1);
    c.stepsPerRevolution = 3200;
    Flex f(anchors);
    try { f.ApplyConfig(c, n); } catch (std::invalid_argument const &) { std::cout << "invalid\n"; return 0; }
    hp_physics_state state = f.MakeHomePhysicsState();
    for (int s = 0; s < steps; ++s) {
      std::string cmdLine;
      if (!nextNonEmptyLine(cmdLine)) break;
      std::istringstream cmdIss(cmdLine);
      std::string op;
      cmdIss >> op;
      if (op == "RESET") {
        f.ResetPhysicsStateToHome(state);
        for (size_t i = 0; i < n; ++i) std::cout << state.spool[i].enc_mm << ' ' << state.spool[i].rest_mm << ' ' << state.spool[i].count << ' ';
        std::cout << '\n';
        continue;
      }
      if (op == "FLEX0" || op == "FLEX1") {
        f.SetFlexEnabled(op == "FLEX1");
        for (size_t i = 0; i < n; ++i) std::cout << state.spool[i].enc_mm << ' ' << state.spool[i].rest_mm << ' ' << state.spool[i].count << ' ';
        std::cout << '\n';
        continue;
      }
      float p[3];
      cmdIss >> p[0] >> p[1] >> p[2];
      ssize_t motors[HANGPRINTER_MAX_ANCHORS]{};
      LineTransformTraces trace{};
      if (op == "REBASE") {
        f.RebasePhysicsStateToPose(p, state);
        for (size_t i = 0; i < n; ++i) std::cout << state.spool[i].enc_mm << ' ' << state.spool[i].rest_mm << ' ' << state.spool[i].count << ' ';
        std::cout << '\n';
        continue;
      }
      if (op == "COMMIT" || op == "COMMIT_Q") {
        f.AdvancePhysicsStateToPose(p, state, op == "COMMIT_Q", motors, &trace);
      } else {
        f.EvaluateMotorCommand(p, motors, &trace, &state);
      }
      for (size_t i = 0; i < n; ++i) {
        std::cout << trace[i].elasticCorrectionMm << ' ' << trace[i].storageCorrectionMm << ' '
                  << f.MotorStepsToRelativePayout((float)motors[i], i) << ' '
                  << state.spool[i].enc_mm << ' ' << state.spool[i].rest_mm << ' ' << state.spool[i].count << ' ';
      }
      std::cout << '\n';
    }
  }
  return 0;
}
}

int main(int argc, char **argv) {
  std::cout << std::setprecision(10);
  if (argc == 2 && std::string_view(argv[1]) == "--trajectory") {
    return runTrajectoryMode();
  }
  const bool detailed = argc == 2 && std::string_view(argv[1]) == "--trace";
  const bool showTrace = detailed || (argc == 2 && std::string_view(argv[1]) == "--line-trace");
  if (detailed) {
    std::cout << "axis routed_mm spring_mm direction_N strand_N proximal_N span_correction_mm "
                 "rest_mm one_minus_rho storage_correction_mm payout_mm steps rounding_mm\n";
  }
  std::string line;
  while (nextNonEmptyLine(line)) {
    std::istringstream iss(line);
    int n = 0, algorithm = 0, ignoreG = 0, ignoreP = 0;
    if (!(iss >> n >> algorithm >> ignoreG >> ignoreP)) {
      continue;
    }
    if (n < 1 || n > HANGPRINTER_MAX_ANCHORS) {
      std::cout << "invalid\n";
      continue;
    }
    FlexConfig c;
    float p[3];
    if (!(iss >> c.moverWeightKg >> c.lambdaReg >> c.spoolBuildupFactor >> c.spoolFlattening >> c.strainedSpoolStorage)) {
      continue;
    }
    for (auto &v : p) iss >> v;
    std::vector<std::array<float, 3>> anchors(n);
    for (auto &a : anchors) for (auto &v : a) iss >> v;
    for (auto a : {&c.minPlannedForce, &c.maxPlannedForce, &c.mechanicalAdvantage,
                   &c.linesPerAxis, &c.guyWireLengths})
      for (int i=0; i<n; ++i) iss >> (*a)[i];
    for (int i=0; i<n; ++i) for (auto &v : c.attachments[i]) iss >> v;
    for (int i=0; i<n; ++i) iss >> c.pulleyRadii[i];
    for (int i=0; i<n; ++i) for (auto &v : c.swivelAxes[i]) iss >> v;
    for (int i=0; i<n; ++i) iss >> c.homeTension[i];
    if (!read_probe_settings(iss, n, c)) {
      std::cout << "invalid\n";
      continue;
    }
    c.ignoreGravity = ignoreG; c.ignorePretension = ignoreP;
    c.useTikhonov = algorithm; c.providedAnchors = n;
    c.spoolRadii.fill(75); c.linesPerSpool.fill(1);
    c.stepsPerRevolution = 3200;
    Flex f(anchors);
    try { f.ApplyConfig(c, n); } catch (std::invalid_argument const &) { std::cout << "invalid\n"; continue; }
    StaticForcesConfig s;
    s.ignoreGravity = ignoreG; s.ignorePretension = ignoreP;
    s.massKg = c.moverWeightKg; s.lambda = c.lambdaReg;
    s.Tmin = c.minPlannedForce.data(); s.Tmax = c.maxPlannedForce.data();
    float tensions[HANGPRINTER_MAX_ANCHORS]{};
    StaticForcesResult result; result.tensions = tensions;
    const auto start = std::chrono::steady_clock::now();
    if (algorithm) f.SolveStaticForcesTikhonov(p, s, result);
    else f.SolveStaticForcesQp(p, s, result);
    const double us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now()-start).count();
    ssize_t motors[HANGPRINTER_MAX_ANCHORS]{};
    LineTransformTraces trace;
    auto flex = f.EvaluateMotorCommand(p, motors, showTrace ? &trace : nullptr);
    if (showTrace) {
      for (int i = 0; i < n; ++i) {
        const auto &line = trace[i];
        if (detailed) {
          const auto &r = line.prediction;
          std::cout << i << ' ' << line.routedLengthMm << ' ' << r.spring_length_mm << ' '
                    << line.directionForceN << ' ' << r.strand_n << ' ' << r.proximal_n << ' '
                    << r.span_correction_mm << ' ' << r.rest_payout_mm << ' ' << r.winding_omr << ' '
                    << r.storage_correction_mm << ' ' << line.requestedPayoutMm << ' ' << motors[i]
                    << ' ' << line.roundingErrorMm << '\n';
          continue;
        }
        std::cout << line.routedLengthMm << ' ' << line.elasticCorrectionMm << ' '
                  << line.storageCorrectionMm << ' ' << line.requestedPayoutMm << ' '
                  << line.roundingErrorMm << '\n';
      }
      continue;
    }
    for (int i=0; i<n; ++i) std::cout << tensions[i] << ' ';
    for (int i=0; i<n; ++i) std::cout << flex[i] << ' ';
    for (int i=0; i<n; ++i) std::cout << f.MotorStepsToRelativePayout(motors[i], i) << ' ';
    std::cout << us << '\n';
  }
}
