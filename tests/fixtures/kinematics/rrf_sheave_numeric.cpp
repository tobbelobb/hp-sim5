// Called after the Linux host executes the fixture's machine configuration.
#include <RepRapFirmware.h>
#include <Movement/Move.h>
#include <Movement/Kinematics/HangprinterKinematics.h>
#include <limits>
#include <cstdio>
#include <cassert>

extern "C" void __real__ZN4Move4ExitEv(Move*);
extern "C" void __wrap__ZN4Move4ExitEv(Move* move)
{
    auto& kin = static_cast<HangprinterKinematics&>(move->GetKinematics());
    constexpr int n = 8;
    hp_sheave_contact wheel = {1., 2., 1};
    hp_sheave_route routes[n];
    for (auto& route : routes) route = {0, 1, &wheel};
    float pose[3] = {}, corrections[n], result[3];
    int32_t steps[n] = {};
    assert(kin.EvaluateSheavePayout(pose, routes, n, corrections));
    for (float x : {NAN, INFINITY}) {
        pose[0] = x;
        assert(!kin.EvaluateSheavePayout(pose, routes, n, corrections));
    }

    pose[0] = std::numeric_limits<float>::max();
    if (kin.EvaluateSheavePayout(pose, routes, n, corrections)) {
        for (float value : corrections) assert(std::isfinite(value));
    }

    // Even at a modest load, this extreme grip exhausts the inversion budget.
    pose[0] = 0.;
    wheel = {1e308, 1e308, 1};
    assert(!kin.EvaluateSheavePayout(pose, routes, n, corrections));
    assert(!kin.ReconstructAtSheaveState(steps, routes, n, result));
    puts("B1 numerical rejection passed");
    __real__ZN4Move4ExitEv(move);
}
