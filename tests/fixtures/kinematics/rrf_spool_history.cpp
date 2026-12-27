// Linked against the Linux RRF host build to verify history-dependent
// dual-horizon invariants, speculative non-mutation, replay, RAM, and CPU cost.
#include <RepRapFirmware.h>
#include <Movement/Move.h>
#include <Movement/DDA.h>
#include <Movement/Kinematics/HangprinterKinematics.h>
#include <GCodes/GCodes.h>

#include <cassert>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>

// Only this probe injects failures. Count both the new kinematics and its
// per-ring history arrays. M595 reserves the permanent DDAs separately.
static thread_local unsigned failAllocation = 0;
static thread_local bool failPermanent = false;
extern "C" void* __real_TryMalloc(size_t, size_t) noexcept;
extern "C" void* __wrap_TryMalloc(size_t bytes, size_t reserve) noexcept
{
    return (failAllocation && --failAllocation == 0) ? nullptr : __real_TryMalloc(bytes, reserve);
}

extern "C" void* __real__ZN5Tasks17TryAllocPermanentEmSt11align_val_t(size_t, std::align_val_t) noexcept;
extern "C" void* __wrap__ZN5Tasks17TryAllocPermanentEmSt11align_val_t(size_t bytes, std::align_val_t align) noexcept
{
    if (failPermanent)
    {
        failPermanent = false;
        return nullptr;
    }
    return __real__ZN5Tasks17TryAllocPermanentEmSt11align_val_t(bytes, align);
}

static void CheckRing(DDARing& ring, bool history)
{
    DDA* node = ring.GetHeadDDA();
    assert((ring.transitions != nullptr) == history);
    bool used[InitialDdaRingLength + 4] = {};
    assert(ring.numDdasInRing <= sizeof(used) / sizeof(*used));
    for (unsigned i = 0; i < ring.numDdasInRing; ++i)
    {
        const auto slot = node->GetRingSlot();
        assert(slot < ring.numDdasInRing && !used[slot]);
        used[slot] = true;
        assert(ring.GetTransition(*node) == (history ? &ring.transitions[slot] : nullptr));
        assert(node->GetNext()->GetPrevious() == node);
        node = node->GetNext();
    }
    assert(node == ring.GetHeadDDA());
}

static void CheckAllocationFailure(Move& move)
{
    auto& ring = move.rings[0];
    const unsigned count = ring.numDdasInRing;
    assert(count == InitialDdaRingLength + 4); // successful M595 before motion
    auto* slots = ring.transitions;
    auto* last = ring.GetHeadDDA()->GetPrevious();
    assert(!ring.Grow(UINT32_MAX));
    failAllocation = 1;
    assert(!ring.Grow(count + 1) && !failAllocation);
    failPermanent = true;
    assert(!ring.Grow(count + 1) && !failPermanent);
    assert(ring.numDdasInRing == count && ring.transitions == slots);
    assert(ring.GetHeadDDA()->GetPrevious() == last);
    CheckRing(ring, true);

    auto* hp = &move.GetKinematics();
    failAllocation = 1;
    assert(!move.SetKinematics(nullptr, KinematicsType::cartesian));
    assert(&move.GetKinematics() == hp && ring.transitions == slots);
    assert(move.SetKinematics(nullptr, KinematicsType::cartesian));
    auto* previous = &move.GetKinematics();
    assert(!previous->HasHistoryPhysicsState());
    for (unsigned fail = 1; fail <= 1 + NumMovementSystems; ++fail)
    {
        failAllocation = fail;
        assert(!move.SetKinematics(nullptr, KinematicsType::hangprinter));
        assert(!failAllocation && &move.GetKinematics() == previous);
        for (auto& queue : move.rings) CheckRing(queue, false);
    }
    assert(move.SetKinematics(nullptr, KinematicsType::hangprinter));
    for (auto& queue : move.rings) CheckRing(queue, true);
}

// The relinked probe can exercise the Move task branch on the same frozen inputs.
static thread_local bool asMove = false;
static thread_local unsigned moveQueries = 0;
extern "C" TaskBase* __real__ZN8HostRTOS18GetCurrentTaskBaseEv() noexcept;
extern "C" TaskBase* __wrap__ZN8HostRTOS18GetCurrentTaskBaseEv() noexcept
{
    if (asMove)
    {
        ++moveQueries;
        return const_cast<TaskBase*>(Move::GetMoveTaskHandle());
    }
    return __real__ZN8HostRTOS18GetCurrentTaskBaseEv();
}

static bool StatesEqual(const hp_physics_state& a, const hp_physics_state& b) noexcept
{
    if (a.active_flags != b.active_flags || a.generation != b.generation || a.num_axes != b.num_axes)
    {
        return false;
    }
    for (uint16_t i = 0; i < a.num_axes; ++i)
    {
        const auto& sa = a.spool[i];
        const auto& sb = b.spool[i];
        if (sa.enc_mm != sb.enc_mm || sa.rest_mm != sb.rest_mm || sa.rho_init != sb.rho_init
            || sa.omr_init != sb.omr_init || sa.count != sb.count || sa.flags != sb.flags)
        {
            return false;
        }
        for (uint16_t c = 0; c < sa.count; ++c)
        {
            if (sa.coils[c].geom_mm != sb.coils[c].geom_mm
                || sa.coils[c].deficit_mm != sb.coils[c].deficit_mm)
            {
                return false;
            }
        }
    }
    return true;
}

extern "C" void __real__ZN4Move4ExitEv(Move*);
extern "C" void __wrap__ZN4Move4ExitEv(Move* move)
{
    auto& kin = static_cast<HangprinterKinematics&>(move->GetKinematics());
    const float dummyStepsPerMm[MaxAxes] = {};
    const size_t nVis = reprap.GetGCodes().GetVisibleAxes();
    const size_t nTot = reprap.GetGCodes().GetTotalAxes();

    // 1. RAM budget checks
    assert(sizeof(hp_spool_axis_state) <= 560);
    assert(sizeof(hp_physics_state) <= 4500);
    assert(sizeof(hp_physics_move_transition) <= 48);

    // 2. Startup initializes storage history as uncertain (advisory, non-blocking);
    // explicit InitializePhysicalStorageState clears uncertainty, and speculative queries are 100% pure
    assert((kin.GetExecutedPhysicsState().active_flags & HP_PHYSICS_FLAG_UNCERTAIN) != 0u);
    assert((kin.GetPlannedPhysicsState().active_flags & HP_PHYSICS_FLAG_UNCERTAIN) != 0u);
    kin.InitializePhysicalStorageState();
    const hp_physics_state homeExec = kin.GetExecutedPhysicsState();
    const hp_physics_state homePlan = kin.GetPlannedPhysicsState();
    assert((homeExec.active_flags & HP_PHYSICS_FLAG_UNCERTAIN) == 0u);
    assert((homePlan.active_flags & HP_PHYSICS_FLAG_UNCERTAIN) == 0u);
    assert(StatesEqual(homeExec, homePlan));
    assert(homePlan.active_flags & HP_PHYSICS_FLAG_SPOOL_HISTORY);
    assert(homeExec.spool[0].omr_init > 0.0);

    int32_t tmpSteps[MaxAxes] = {};
    float tmpPos[MaxAxes] = {};
    float probePos[MaxAxes] = { 350.0F, -280.0F, 120.0F };
    assert(kin.CartesianToMotorSteps(probePos, dummyStepsPerMm, nVis, nTot, tmpSteps, true) == MovementError::ok);
    kin.MotorStepsToCartesian(tmpSteps, dummyStepsPerMm, nVis, nTot, tmpPos);
    assert(fabsf(tmpPos[0] - 350.0F) < 0.1F);
    assert(fabsf(tmpPos[1] + 280.0F) < 0.1F);
    assert(fabsf(tmpPos[2] - 120.0F) < 0.1F);
    (void)kin.IsReachable(probePos, XyzAxes);
    (void)kin.LimitPosition(probePos, nullptr, nVis, XyzAxes, true, true);
    float corr[HANGPRINTER_MAX_ANCHORS] = {};
    assert(kin.EvaluateAtPhysicsState(probePos, homeExec, corr));
    assert(kin.ReconstructAtPhysicsState(tmpSteps, homeExec, tmpPos));
    assert(StatesEqual(homeExec, kin.GetExecutedPhysicsState()));
    assert(StatesEqual(homePlan, kin.GetPlannedPhysicsState()));

    // 3. Lookahead vs executed separation across a multi-reversal sequence
    const float p1[MaxAxes] = { 420.0F, -310.0F, 150.0F };
    const float p2[MaxAxes] = { -380.0F, 410.0F, 340.0F };
    const float p3[MaxAxes] = { 0.0F, 0.0F, 0.0F };
    int32_t s1[MaxAxes] = {}, s2[MaxAxes] = {}, s3[MaxAxes] = {};
    hp_physics_move_transition t1{}, t2{}, t3{};

    assert(kin.PlanMove(p1, dummyStepsPerMm, nVis, nTot, s1, true, t1) == MovementError::ok);
    // The forward solver calls the force solver within each trial. Check the
    // Move task's two persistent workspaces against the local, reentrant path.
    hp_physics_move_transition raw{}, moveRaw{}, movePlan{};
    float localPose[MaxAxes] = {}, movePose[MaxAxes] = {};
    assert(kin.ReconstructAtPhysicsState(s1, homePlan, localPose));
    kin.PlanRawMotorMove(s1, dummyStepsPerMm, nVis, nTot, raw);
    asMove = true;
    assert(kin.PlanMove(p1, dummyStepsPerMm, nVis, nTot, tmpSteps, true, movePlan) == MovementError::ok);
    moveQueries = 0;
    assert(kin.ReconstructAtPhysicsState(s1, homePlan, movePose));
    assert(moveQueries > 1); // forward and at least one nested force solve
    moveQueries = 0;
    kin.PlanRawMotorMove(s1, dummyStepsPerMm, nVis, nTot, moveRaw);
    asMove = false;
    assert(moveQueries > 0 && raw.valid && movePlan.valid);
    assert(memcmp(s1, tmpSteps, nTot * sizeof(*s1)) == 0);
    assert(memcmp(localPose, movePose, 3 * sizeof(float)) == 0);
    assert(memcmp(&movePlan, &t1, sizeof(t1)) == 0);
    assert(memcmp(&moveRaw, &raw, sizeof(raw)) == 0);
    assert(StatesEqual(homePlan, kin.GetPlannedPhysicsState())); // PlanMove alone never mutates!
    kin.CommitPlannedMove(s1, t1, nTot);
    assert(StatesEqual(homeExec, kin.GetExecutedPhysicsState())); // executed still at home!
    assert(!StatesEqual(homePlan, kin.GetPlannedPhysicsState()));

    assert(kin.PlanMove(p2, dummyStepsPerMm, nVis, nTot, s2, true, t2) == MovementError::ok);
    kin.CommitPlannedMove(s2, t2, nTot);
    assert(kin.PlanMove(p3, dummyStepsPerMm, nVis, nTot, s3, true, t3) == MovementError::ok);
    kin.CommitPlannedMove(s3, t3, nTot);
    const hp_physics_state expectedAfterAll3 = kin.GetPlannedPhysicsState();

    // Speculative query against advanced plannedState must still match P1/P2/P3 without mutating
    kin.MotorStepsToCartesian(s3, dummyStepsPerMm, nVis, nTot, tmpPos);
    assert(StatesEqual(expectedAfterAll3, kin.GetPlannedPhysicsState()));

    // Retire moves sequentially in DDARing::Spin order
    kin.CommitExecutedMove(s1, t1, nTot);
    assert(!StatesEqual(kin.GetExecutedPhysicsState(), kin.GetPlannedPhysicsState()));
    kin.CommitExecutedMove(s2, t2, nTot);
    kin.CommitExecutedMove(s3, t3, nTot);
    assert(StatesEqual(kin.GetExecutedPhysicsState(), kin.GetPlannedPhysicsState()));
    assert(StatesEqual(kin.GetExecutedPhysicsState(), expectedAfterAll3));

    // 4. Interrupted partial-move rollback & replay equivalence
    kin.InitializePhysicalStorageState();
    assert(kin.PlanMove(p1, dummyStepsPerMm, nVis, nTot, s1, true, t1) == MovementError::ok);
    kin.CommitPlannedMove(s1, t1, nTot);
    kin.CommitExecutedMove(s1, t1, nTot); // M1 finished & executed
    assert(kin.PlanMove(p2, dummyStepsPerMm, nVis, nTot, s2, true, t2) == MovementError::ok);
    kin.CommitPlannedMove(s2, t2, nTot); // M2 committed/in-flight
    assert(kin.PlanMove(p3, dummyStepsPerMm, nVis, nTot, s3, true, t3) == MovementError::ok);
    kin.CommitPlannedMove(s3, t3, nTot); // M3 lookahead skipped

    int32_t abortedMid[MaxAxes] = {};
    for (size_t ax = 0; ax < nTot; ++ax)
    {
        abortedMid[ax] = s1[ax] + (s2[ax] - s1[ax]) / 2;
    }
    kin.BeginReplayPlannedState();
    kin.ReplayPlannedMove(abortedMid, t2, nTot);
    const hp_physics_state replayedMid = kin.GetPlannedPhysicsState();
    kin.CommitExecutedMove(abortedMid, t2, nTot);
    assert(StatesEqual(kin.GetExecutedPhysicsState(), replayedMid));

    // 5. Ordinary homing / coordinate rebase preserves coils & deficit AND keeps sticky uncertainty;
    // ONLY explicit InitializePhysicalStorageState() clears coils & HP_PHYSICS_FLAG_UNCERTAIN.
    const bool hadCoils = kin.GetExecutedPhysicsState().spool[0].count > 0
        || fabs(kin.GetExecutedPhysicsState().spool[0].enc_mm) > 1.0;
    assert(hadCoils);
    kin.OnCoordinatesRebased(AxesBitmap::MakeFromBits(Z_AXIS), p1, nVis, nTot);
    for (size_t ax = 0; ax < 4; ++ax)
    {
        assert(kin.GetExecutedPhysicsState().spool[ax].count == replayedMid.spool[ax].count);
        assert(fabs((kin.GetExecutedPhysicsState().spool[ax].rest_mm - kin.GetExecutedPhysicsState().spool[ax].enc_mm)
                    - (replayedMid.spool[ax].rest_mm - replayedMid.spool[ax].enc_mm)) < 1e-6);
    }

    const float pRebase[MaxAxes] = { 10.0F, -10.0F, 5.0F };
    kin.OnCoordinatesRebased(XyzAxes, pRebase, nVis, nTot);
    const hp_physics_state rebasedState = kin.GetExecutedPhysicsState();
    for (size_t ax = 0; ax < 4; ++ax)
    {
        assert(rebasedState.spool[ax].count == replayedMid.spool[ax].count);
        assert(fabs((rebasedState.spool[ax].rest_mm - rebasedState.spool[ax].enc_mm)
                    - (replayedMid.spool[ax].rest_mm - replayedMid.spool[ax].enc_mm)) < 1e-6);
    }

    int32_t badSteps[MaxAxes] = { -5000000, -5000000, -5000000, -5000000 };
    hp_physics_move_transition tBad{};
    kin.PlanRawMotorMove(badSteps, dummyStepsPerMm, nVis, nTot, tBad);
    assert(tBad.valid && (tBad.active_flags & HP_PHYSICS_FLAG_UNCERTAIN) != 0u);
    kin.CommitPlannedMove(badSteps, tBad, nTot);
    kin.CommitExecutedMove(badSteps, tBad, nTot);
    assert((kin.GetExecutedPhysicsState().active_flags & HP_PHYSICS_FLAG_UNCERTAIN) != 0u);

    kin.OnCoordinatesRebased(XyzAxes, p3, nVis, nTot);
    assert((kin.GetExecutedPhysicsState().active_flags & HP_PHYSICS_FLAG_UNCERTAIN) != 0u);
    kin.InitializePhysicalStorageState();
    assert((kin.GetExecutedPhysicsState().active_flags & HP_PHYSICS_FLAG_UNCERTAIN) == 0u);
    assert(kin.GetExecutedPhysicsState().spool[0].count == 0);
    assert(fabs(kin.GetExecutedPhysicsState().spool[0].enc_mm) < 1e-12);

    // 6. G1 H2 raw motor move equivalence against Cartesian move
    int32_t sRaw[MaxAxes] = {};
    hp_physics_move_transition tRaw{};
    assert(kin.PlanMove(p1, dummyStepsPerMm, nVis, nTot, sRaw, true, tRaw) == MovementError::ok);
    hp_physics_move_transition tH2{};
    kin.PlanRawMotorMove(sRaw, dummyStepsPerMm, nVis, nTot, tH2);
    assert(tH2.valid);
    for (size_t ax = 0; ax < 4; ++ax)
    {
        assert(fabsf(tH2.winding_omr[ax] - tRaw.winding_omr[ax]) < 5e-6F);
    }

    // 7. Microbenchmark PlanMove + CommitPlannedMove at count ~ 64 coils
    for (int step = 0; step < 80; ++step)
    {
        const float z = -10.0F - 5.0F * (float)(step % 2) + (step * 0.5F);
        const float px[MaxAxes] = { (step & 1 ? -1.0F : 1.0F) * (100.0F + step), 120.0F, z };
        int32_t sx[MaxAxes] = {};
        hp_physics_move_transition tx{};
        if (kin.PlanMove(px, dummyStepsPerMm, nVis, nTot, sx, true, tx) == MovementError::ok)
        {
            kin.CommitPlannedMove(sx, tx, nTot);
        }
    }
    constexpr int ITERS = 200;
    const auto t0 = std::chrono::steady_clock::now();
    for (int k = 0; k < ITERS; ++k)
    {
        (void)kin.PlanMove(p2, dummyStepsPerMm, nVis, nTot, s2, true, t2);
        kin.BeginReplayPlannedState();
        kin.ReplayPlannedMove(s2, t2, nTot);
    }
    const double usPerOp = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count() / ITERS;

    printf("RRF_METRICS axis=%zu physics=%zu transition=%zu dda=%zu kin=%zu plan_replay_us=%.3f max_coils=%u\n",
           sizeof(hp_spool_axis_state),
           sizeof(hp_physics_state),
           sizeof(hp_physics_move_transition),
           sizeof(DDA),
           sizeof(HangprinterKinematics),
           usPerOp,
           (unsigned)HP_SPOOL_MAX_COILS);
    CheckAllocationFailure(*move);
    puts("RRF spool history probe passed");
    __real__ZN4Move4ExitEv(move);
}
