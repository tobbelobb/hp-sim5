#include <RepRapFirmware.h>
#include <Movement/Move.h>
#include <Movement/Kinematics/HangprinterKinematics.h>
#include <cstdio>
#include <cstdlib>

// Read the configured kinematics after the host has executed the test G-code.
extern "C" void __real__ZN4Move4ExitEv(Move*);
extern "C" void __wrap__ZN4Move4ExitEv(Move* move) {
    auto &kin = static_cast<HangprinterKinematics&>(move->GetKinematics());
    constexpr int n = 8;
    hp_sheave_contact wheels[4];
    hp_sheave_route routes[n];
    int count, before;
    float pose[3], payout[n], reconstructed[3];
    int32_t steps[n];
    if (scanf("%d%d%f%f%f", &before, &count, pose, pose+1, pose+2) != 5 || count<0 || count>4)
        std::abort();
    for (int i=0; i<count; ++i)
        if (scanf("%lf%lf%d", &wheels[i].requested_drop, &wheels[i].grip_ratio, &wheels[i].carrying_after)!=3)
            std::abort();
    for (int i=0; i<n; ++i) {
        routes[i] = {before, (size_t)count, wheels};
        if (scanf("%d", &steps[i])!=1) std::abort();
    }
    if (!kin.EvaluateSheavePayout(pose,routes,n,payout) ||
        !kin.ReconstructAtSheaveState(steps,routes,n,reconstructed)) std::abort();
    printf("B1");
    for (float value : payout) printf(" %.9g",value);
    for (float value : reconstructed) printf(" %.9g",value);
    puts("");
    __real__ZN4Move4ExitEv(move);
}
