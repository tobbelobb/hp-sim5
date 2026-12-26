#pragma once
#include <array>
#include <vector>

#include <util.hpp>
#define HP_PHYSICS_MAX_AXES HANGPRINTER_MAX_ANCHORS
#include "../../include/swivel_pulley.h"
#include "../../include/line_transforms.h"
#include "../../include/axis_prediction.h"
#include "../../include/physics_state.h"

struct SolverResult;

static const float defaultMoverWeight_kg = 2.0; // 2.0 in auto-calibration-simulation-for-hangprinter

static inline float norm(float const a[3]) {
  return fastSqrtf(fsquare(a[2]) + fsquare(a[1]) + fsquare(a[0]));
}

static inline void unit_or_zero(const float v[3], float ret[3]) {
  const float n = norm(v);
  if (n > 0.0F) {
    const float inv = 1.0F / n;
    ret[0] = v[0]*inv;
    ret[1] = v[1]*inv;
    ret[2] = v[2]*inv;
  } else {
    ret[0] = 0.0F;
    ret[1] = 0.0F;
    ret[2] = 0.0F;
  }
}

// ------------- Build A (3xN), columns are unit cable directions --------------
static inline void build_direction_matrix(const float mover[3], const float anchors[HANGPRINTER_MAX_ANCHORS][3], int N, float *A) {
  for (int j = 0; j < N; ++j) {
    float diff[3] = { 0.0 };
    diff[0] = anchors[j][0] - mover[0];
    diff[1] = anchors[j][1] - mover[1];
    diff[2] = anchors[j][2] - mover[2];
    float unit[3] = { 0.0 };
    unit_or_zero(diff, unit);
    A[0 * N + j] = unit[0];
    A[1 * N + j] = unit[1];
    A[2 * N + j] = unit[2];
  }
}

static inline void applyA(const float* A, int N, const float* T, float res[3])
{
  float fx = 0.0F;
  float fy = 0.0F;
  float fz = 0.0F;
  for (int j = 0; j < N; ++j){
    fx += A[0*N + j]*T[j];
    fy += A[1*N + j]*T[j];
    fz += A[2*N + j]*T[j];
  }
  res[0] = fx;
  res[1] = fy;
  res[2] = fz;
}

// A frozen contact state for one pose or observation. The motion owner
// supplies new states between solves; pose and derivative queries are pure.
struct SheaveRoute {
  bool carryingBefore = false;
  std::vector<hp_sheave_contact> contacts;
};

struct FlexConfig {
  float spoolBuildupFactor{0.043003F};
  float springKPerUnitLength{20000.0F};
  float moverWeightKg{defaultMoverWeight_kg};
  float gravity{9.81F};
  float stepsPerRevolution{25.0F};
  float spoolGearTeeth{255.0F};
  float motorGearTeeth{20.0F};
  float lambdaReg{1e-3F};
  float tol{1e-3F};
  int maxItersTarget{100};
  bool ignoreGravity{false};
  bool ignorePretension{false};
  bool hasGuyWireLengths{false};
  bool flexEnabled{true};
  bool useTikhonov{false};
  // Rope on a drum of radius R sinks by spoolFlattening * T / R under line tension T (mm²/N).
  float spoolFlattening{0.0F};
  // Wound rope keeps the strain T / springKPerUnitLength it was wound with.
  bool strainedSpoolStorage{false};
  size_t providedAnchors{0};

  std::array<float, HANGPRINTER_MAX_ANCHORS> spoolRadii{};
  std::array<float, HANGPRINTER_MAX_ANCHORS> mechanicalAdvantage{};
  std::array<float, HANGPRINTER_MAX_ANCHORS> linesPerSpool{};
  std::array<float, HANGPRINTER_MAX_ANCHORS> minPlannedForce{};
  std::array<float, HANGPRINTER_MAX_ANCHORS> maxPlannedForce{};
  std::array<float, HANGPRINTER_MAX_ANCHORS> guyWireLengths{};
  std::array<float, HANGPRINTER_MAX_ANCHORS> linesPerAxis = [] {
    std::array<float, HANGPRINTER_MAX_ANCHORS> a{}; a.fill(1.0F); return a;
  }();
  std::array<std::array<float, 3>, HANGPRINTER_MAX_ANCHORS> attachments{};
  // Swivel pulley at each anchor: wheel radius (0 is a pinhole) and the unit
  // direction the line travels as it enters. Anchors are then the entry points.
  std::array<float, HANGPRINTER_MAX_ANCHORS> pulleyRadii{};
  std::array<std::array<float, 3>, HANGPRINTER_MAX_ANCHORS> swivelAxes{};
  // Direction-total tension in each line when the motor positions were zeroed at the origin
  std::array<float, HANGPRINTER_MAX_ANCHORS> homeTension{};
  // Direction-total tension at which prewound material on each drum was stored (S6; default 0 N, independent of G5 homeTension)
  std::array<float, HANGPRINTER_MAX_ANCHORS> initialStorageTension{};
  // L3 series structural compliance per axis in mm/N (frame, anchors, drives; default 0.0, never enters S4 spool storage)
  std::array<float, HANGPRINTER_MAX_ANCHORS> structuralCompliance{};
  std::array<float, HANGPRINTER_MAX_ANCHORS> effectorReevingLengths{};
  std::array<SheaveRoute, HANGPRINTER_MAX_ANCHORS> sheaveRoutes{};
  bool hasPhysicsState{false};
  hp_physics_state physicsState{};
};


struct StaticForcesResult {
    float* tensions = nullptr;
    float achievedForce[3] = { 0.0f, 0.0f, 0.0f };
    float requestedForce[3] = { 0.0f, 0.0f, 0.0f };
    float residual[3] = { 0.0f, 0.0f, 0.0f };
    float supportedGravityFrac = 0.0f;
};

struct StaticForcesConfig {
    bool ignoreGravity = false;
    bool ignorePretension = false;
    float massKg = 0.0f;
    float g = 9.81f;
    float lambda = 1e-3f;
    float lambdaMoments = 1e-5f;
    float tol = 1e-3f; // Millinewton precision on pretension solution
    float stepDamp = 0.75f;
    int maxItersTarget = 100;
    const float* Tmax = nullptr;
    const float* Tmin = nullptr;
};




// Signed per-anchor contributions in effector-equivalent millimetres.
struct LineTransformTrace {
  float routedLengthMm{};
  float directionForceN{};
  hp_axis_prediction prediction{};
  float elasticCorrectionMm{};
  float storageCorrectionMm{};
  float requestedPayoutMm{};
  float roundingErrorMm{};  // payout at the rounded motor step minus requested payout
};
using LineTransformTraces = std::array<LineTransformTrace, HANGPRINTER_MAX_ANCHORS>;

class Flex {
private:
  size_t numAnchors = 4;
  // lastOnTop, four below
  std::array<std::array<float, 3>, 5> fiveAnchors = {
      {{16.4, -1610.98, -131.53}, {1314.22, 128.14, -121.28}, {-15.73, 1415.61, -121.82}, {-1211.62, 18.14, -111.18}, {10.0, -10.0, 2299.83}}};
      // Version that fills more of the plotted rectangle
      //{{-1610.1, -1610.98, -131.53}, {1610.22, -1610.3, -121.28}, {1610.1, 1610.61, -121.82}, {-1610.62, 1610.14, -111.18}, {10.0, -10.0, 2299.83}}};
  // lastOnTop, three below
  std::array<std::array<float, 3>, 4> fourAnchors = {
      {{16.4, -1610.98, -131.53}, {1314.22, 1268.14, -121.28}, {-1415.73, 707.61, -121.82}, {0.0, 0.0, 2299.83}}};
  std::array<std::array<float, 3>, 3> threeAnchors = {
      {{0.0f, -1900.0f, 0.0f}, {1645.448f, 949.99999f, 0.0f}, {-1645.448f, 949.99999f, 0.0f}}};
  // Most defaults are set in the constructor
  std::array<float, HANGPRINTER_MAX_ANCHORS> spoolRadii = { 0.0F };
  std::array<float, HANGPRINTER_MAX_ANCHORS> spoolRadiiSq = { 0.0F };
  std::array<float, HANGPRINTER_MAX_ANCHORS> mechanicalAdvantage = { 0.0F };
  std::array<float, HANGPRINTER_MAX_ANCHORS> fullStepsPerMotorRev = { 0.0F };
  std::array<float, HANGPRINTER_MAX_ANCHORS> spoolGearTeeth = { 0.0F };
  std::array<float, HANGPRINTER_MAX_ANCHORS> motorGearTeeth = { 0.0F };
  std::array<float, HANGPRINTER_MAX_ANCHORS> linesPerSpool = { 0.0F };
  //float spoolBuildupFactor = 0.128181;
  float spoolBuildupFactor = 0.043003; // 0.043003 in auto-calibration-simulation-for-hangprinter
  float microsteps = 1.0;
  float anchors[HANGPRINTER_MAX_ANCHORS][3] = { {0.0F, 0.0F, 0.0F} };
  float moverWeight_kg{defaultMoverWeight_kg};
  float gravity{9.81F};
  float springKPerUnitLength = 20000; // Garda 1.1 is somewhere in the range [20000, 100000] N/m.
  std::array<float, HANGPRINTER_MAX_ANCHORS> minPlannedForce = { 0.0F };
  std::array<float, HANGPRINTER_MAX_ANCHORS> maxPlannedForce = { 0.0F };
  std::array<float, HANGPRINTER_MAX_ANCHORS> distancesOrigin = { 0.0F };
  std::array<float, HANGPRINTER_MAX_ANCHORS> guyWireLengths = { 0.0F };
  std::array<float, HANGPRINTER_MAX_ANCHORS> k0 = { 0.0F };
  std::array<float, HANGPRINTER_MAX_ANCHORS> k2 = { 0.0F };
  bool ignoreGravity{false};
  bool ignorePretension{false};
  float lambdaReg{1e-3F};
  float tol{1e-3F};
  int maxItersTarget{100};

  float attachments[HANGPRINTER_MAX_ANCHORS][3] = {};
  float invAttachmentRadius = 0.0F;
  std::array<float, HANGPRINTER_MAX_ANCHORS> pulleyRadii{};
  float swivelAxes[HANGPRINTER_MAX_ANCHORS][3] = {};
  std::array<float, HANGPRINTER_MAX_ANCHORS> homeTension{};
  std::array<float, HANGPRINTER_MAX_ANCHORS> initialStorageTension{};
  std::array<float, HANGPRINTER_MAX_ANCHORS> structuralCompliance{};
  std::array<float, HANGPRINTER_MAX_ANCHORS> effectorReevingLengths{};
  std::array<SheaveRoute, HANGPRINTER_MAX_ANCHORS> sheaveRoutes{};
  // Stretch present at the origin because of homeTension
  std::array<float, HANGPRINTER_MAX_ANCHORS> homeFlex{};
  std::array<float, HANGPRINTER_MAX_ANCHORS> linesPerAxis{};
  std::array<float, HANGPRINTER_MAX_ANCHORS> stepsPerMmAtOrigin{};
  bool flexEnabled = true;
  bool useTikhonov = false;
  float spoolFlattening = 0.0F;
  bool strainedSpoolStorage = false;
  bool hasCustomPhysicsState = false;
  hp_physics_state defaultPhysicsState{};

  void Recalc();
  bool IsSpoolHistoryTracked() const noexcept {
    return (spoolFlattening > 0.0F || strainedSpoolStorage)
        && std::fabs(spoolBuildupFactor) <= 1e-12F && springKPerUnitLength > 0.0F;
  }
  bool IsSpoolHistoryCompensated() const noexcept {
    return flexEnabled && IsSpoolHistoryTracked();
  }
  bool IsSpoolHistoryActive() const noexcept {
    return IsSpoolHistoryCompensated();
  }
  double InitialStorageOmrForAxis(size_t i) const noexcept;
  hp_span_model SpanModel(size_t axis) const noexcept;
  hp_axis_prediction PredictAxis(float routedLength, float directionForce, size_t i,
                                 const hp_spool_axis_state *spool = nullptr) const noexcept;
  void RoutedLengths(const float pos[3], float lengths[]) const noexcept;
  float RelativePayoutToMotorSteps(float payout, size_t i) const noexcept;
  float LineLength(const float pos[3], size_t i, float exit[3]) const noexcept;
  float LineTurn(const float pos[3], size_t i, const float exit[3], float normal[3]) const noexcept;
  void LineExits(const float pos[3], float exits[HANGPRINTER_MAX_ANCHORS][3]) const noexcept;

  void StaticForcesQp(
      const float mover[3],
      const StaticForcesConfig &cfg,
      StaticForcesResult &out) const noexcept;
  void StaticForcesTikhonov(
      const float mover[3],
      const StaticForcesConfig &cfg,
      StaticForcesResult &out) const noexcept;
  void StaticForces(float const machinePos[3], float F[HANGPRINTER_MAX_ANCHORS]) const noexcept;
  void PayoutCorrections(float const machinePos[3], float const distances[HANGPRINTER_MAX_ANCHORS],
                     float flex[HANGPRINTER_MAX_ANCHORS], LineTransformTraces *trace = nullptr,
                     const hp_physics_state *state = nullptr, double *outOmr = nullptr) const noexcept;
  void PayoutCorrections(float const machinePos[3],
                     float flex[HANGPRINTER_MAX_ANCHORS],
                     const hp_physics_state *state = nullptr, double *outOmr = nullptr) const noexcept;

  float ResidualsAndDerivatives(
          const float linePositions[HANGPRINTER_MAX_ANCHORS],
          float const pos[3],
          float residuals[HANGPRINTER_MAX_ANCHORS],
          float jacobian[HANGPRINTER_MAX_ANCHORS][3],
          float (*hessians)[3][3]) const noexcept;

  void AccumulateJtJandGrad(
         float const J[HANGPRINTER_MAX_ANCHORS][3],
         float const residuals[HANGPRINTER_MAX_ANCHORS],
         float JTJ[3][3], float grad[3]) const noexcept;

  friend SolverResult SolveHybrid(const Flex &flex,
                                  const float linePositions[HANGPRINTER_MAX_ANCHORS],
                                  float initial[3],
                                  float eta,
                                  float tol,
                                  size_t halleyIters,
                                  size_t maxIters,
                                  size_t numAnchors) noexcept;

public:
  Flex(size_t const numAnchors_) : Flex(numAnchors_, defaultMoverWeight_kg) {}

  explicit Flex(size_t const numAnchors_, float moverWeight_kg_) : numAnchors(numAnchors_), moverWeight_kg(moverWeight_kg_)  {
    static constexpr std::array<float, HANGPRINTER_MAX_ANCHORS> defaultSpoolR{{75.0F, 75.0F, 75.0F, 75.0F, 75.0F}};
    static constexpr std::array<size_t, HANGPRINTER_MAX_ANCHORS> defaultMechanicalAdvantage{{2, 2, 2, 2, 4}};

    for (size_t i = 0; i < numAnchors; ++i) {
      if (numAnchors == 3 && i < 3) {
        anchors[i][0] = threeAnchors[i][0];
        anchors[i][1] = threeAnchors[i][1];
        anchors[i][2] = threeAnchors[i][2];
      } else if (numAnchors == 4 && i < 4) {
        anchors[i][0] = fourAnchors[i][0];
        anchors[i][1] = fourAnchors[i][1];
        anchors[i][2] = fourAnchors[i][2];
      } else if (numAnchors == 5 && i < 5) {
        anchors[i][0] = fiveAnchors[i][0];
        anchors[i][1] = fiveAnchors[i][1];
        anchors[i][2] = fiveAnchors[i][2];
      }
      size_t const idx = i < defaultSpoolR.size() ? i : defaultSpoolR.size() - 1;
      spoolRadii[i] = defaultSpoolR[idx];
      spoolRadiiSq[i] = spoolRadii[i] * spoolRadii[i];
      size_t const advIdx = i < defaultMechanicalAdvantage.size() ? i : defaultMechanicalAdvantage.size() - 1;
      mechanicalAdvantage[i] = defaultMechanicalAdvantage[advIdx];
      fullStepsPerMotorRev[i] = 25;
      spoolGearTeeth[i] = 255;
      motorGearTeeth[i] = 20;
      linesPerSpool[i] = 1;
      linesPerAxis[i] = 1;
      minPlannedForce[i] = 0.0F;
      maxPlannedForce[i] = 120.0F;
    }

    Recalc();
  }
  explicit Flex(std::array<std::array<float, 3>, 5> const &anchors_) : Flex(anchors_.size()){
    for (size_t i{0}; i < anchors_.size(); ++i) {
      anchors[i][0] = anchors_[i][0];
      anchors[i][1] = anchors_[i][1];
      anchors[i][2] = anchors_[i][2];
    }
    Recalc();
  };

  explicit Flex(std::array<std::array<float, 3>, 4> const &anchors_) : Flex(anchors_.size()){
    for (size_t i{0}; i < anchors_.size(); ++i) {
      anchors[i][0] = anchors_[i][0];
      anchors[i][1] = anchors_[i][1];
      anchors[i][2] = anchors_[i][2];
    }
    Recalc();
  };

  explicit Flex(std::array<std::array<float, 3>, 3> const &anchors_) : Flex(anchors_.size()){
    for (size_t i{0}; i < anchors_.size(); ++i) {
      anchors[i][0] = anchors_[i][0];
      anchors[i][1] = anchors_[i][1];
      anchors[i][2] = anchors_[i][2];
    }
    Recalc();
  };

  explicit Flex(std::array<std::array<float, 3>, HANGPRINTER_MAX_ANCHORS> const &anchors_, size_t const count,
                float moverWeight = defaultMoverWeight_kg)
      : Flex(count, moverWeight) {
    for (size_t i{0}; i < count && i < anchors_.size(); ++i) {
      anchors[i][0] = anchors_[i][0];
      anchors[i][1] = anchors_[i][1];
      anchors[i][2] = anchors_[i][2];
    }
    Recalc();
  }

  explicit Flex(std::vector<std::array<float, 3>> const &anchors_, float moverWeight = defaultMoverWeight_kg)
      : Flex(anchors_.size(), moverWeight) {
    for (size_t i{0}; i < anchors_.size(); ++i) {
      anchors[i][0] = anchors_[i][0];
      anchors[i][1] = anchors_[i][1];
      anchors[i][2] = anchors_[i][2];
    }
    Recalc();
  }

  void SolveStaticForcesQp(const float mover[3], const StaticForcesConfig &cfg, StaticForcesResult &out) const noexcept {
    StaticForcesQp(mover, cfg, out);
  }

  void SolveStaticForcesTikhonov(const float mover[3], const StaticForcesConfig &cfg, StaticForcesResult &out) const noexcept {
    StaticForcesTikhonov(mover, cfg, out);
  }

  void SetFlexEnabled(bool enabled) noexcept {
    flexEnabled = enabled;
    hp_physics_state_set_spool_active(&defaultPhysicsState, IsSpoolHistoryTracked() ? 1 : 0);
  }
  void ApplyConfig(FlexConfig const &cfg, size_t numAnchorsOverride);
  hp_physics_state MakeHomePhysicsState() const noexcept;
  const hp_physics_state& DefaultPhysicsState() const noexcept { return defaultPhysicsState; }
  void ResetPhysicsStateToHome(hp_physics_state &state) const noexcept { state = MakeHomePhysicsState(); }
  void RebasePhysicsStateToPose(const float machinePos[3], hp_physics_state &state) const noexcept;
  std::array<float, HANGPRINTER_MAX_ANCHORS> CartesianToMotorSteps(
      const float machinePos[3], ssize_t motorPos[], bool print = false,
      const hp_physics_state *state = nullptr) const noexcept;
  std::array<float, HANGPRINTER_MAX_ANCHORS> EvaluateMotorCommand(
      const float machinePos[3], ssize_t motorPos[], LineTransformTraces *trace,
      const hp_physics_state *state = nullptr) const noexcept;
  void AdvancePhysicsStateToPose(const float machinePos[3], hp_physics_state &state,
                                 bool quantizeMotorSteps = false,
                                 ssize_t motorPos[] = nullptr,
                                 LineTransformTraces *trace = nullptr) const noexcept;
  void AdvancePhysicsStateByMotorSteps(const ssize_t motorPos[], hp_physics_state &state,
                                       const float *poseHint = nullptr) const noexcept;
  void PrintPretension() const;
  // Compatibility with standalone clients using the original motor-space name.
  float MotorPosToLinePos(float steps, size_t axis) const noexcept {
    return MotorStepsToRelativePayout(steps, axis);
  }
  float MotorStepsToRelativePayout(const float motorPos, size_t axis) const noexcept;
};
