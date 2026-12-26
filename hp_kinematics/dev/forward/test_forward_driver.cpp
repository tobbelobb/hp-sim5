// Exercise the actual benchmark implementation, without duplicating the solver.
#define RUN_DATASET_CLI
#define main dataset_cli_main
#include "motorstepstocartesiantest_quadratic.cpp"
#undef main
#include <iomanip>
#include <sstream>
#include <string>
#include "../flex/probe_settings.hpp"
int main() {
  std::cout << std::setprecision(10);
  std::string lineStr;
  while (std::getline(std::cin, lineStr)) {
    if (lineStr.find_first_not_of(" \t\r\n") == std::string::npos) continue;
    std::istringstream iss(lineStr);
    size_t n; int enabled, reduced, tikhonov;
    float flattening; int strained;
    if (!(iss >> n >> enabled >> reduced >> tikhonov >> g_anchorMode >> flattening >> strained)) continue;
    if (n < 1 || n > HANGPRINTER_MAX_ANCHORS) {
      std::cout << "invalid\n";
      continue;
    }
    std::vector<std::array<float,3>> a(n);
    for (auto &v : a) for (auto &x : v) iss >> x;
    FlexConfig c;
    for (size_t i=0;i<n;++i) iss >> c.pulleyRadii[i];
    for (size_t i=0;i<n;++i) for (auto &x : c.swivelAxes[i]) iss >> x;
    for (size_t i=0;i<n;++i) iss >> c.homeTension[i]; c.flexEnabled=enabled; c.useTikhonov=tikhonov;
    c.spoolFlattening=flattening; c.strainedSpoolStorage=strained;
    if (flattening!=0.0F || strained) c.spoolBuildupFactor=0.0F;
    c.moverWeightKg=.081F; c.spoolRadii.fill(75); c.linesPerSpool.fill(1);
    c.mechanicalAdvantage.fill(1); c.linesPerAxis.fill(2);
    c.minPlannedForce.fill(reduced ? 10 : 3); c.maxPlannedForce.fill(reduced ? 40 : 170);
    c.linesPerAxis[n-1]=n==5 ? 4 : 3;
    if (reduced) { c.mechanicalAdvantage.fill(2); c.mechanicalAdvantage[n-1]=4; }
    for (size_t i=0;i<n;++i) c.guyWireLengths[i]=i==n-1 ? 352.3F : 429.1F;
    float lines[HANGPRINTER_MAX_ANCHORS]{}, seed[3];
    for (size_t i=0;i<n;++i) iss >> lines[i];
    for (auto &v : seed) iss >> v;
    if (!read_probe_settings(iss, n, c)) {
      std::cout << "invalid\n";
      continue;
    }
    Flex f(a);
    try { f.ApplyConfig(c,n); } catch (std::invalid_argument const &) {
      std::cout << "invalid\n";
      continue;
    }
    auto start=std::chrono::steady_clock::now();
    auto r=SolveHybrid(f,lines,seed,1e-3F,1e-3F,3,30,n);
    double us=std::chrono::duration<double,std::micro>(std::chrono::steady_clock::now()-start).count();
    std::cout << (r.status == HP_FORWARD_CONVERGED) << ' ' << r.pos[0] << ' ' << r.pos[1] << ' ' << r.pos[2] << ' ' << r.cost << ' ' << r.iterations << ' ' << us << '\n';
  }
}
