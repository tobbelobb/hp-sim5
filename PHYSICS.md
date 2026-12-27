# hp-sim5 Physics Overview

[Live Physics Completion dashboard](https://tobbelobb.github.io/hp-sim5/physics/) · [Registry snapshot](https://github.com/tobbelobb/hp-sim5/blob/physics-benchmark-history/dashboard.md) · [Work packages and benchmark history](physics/README.md)

Our main strategy in hp-sim5 is explicit modeling of physics, one phenomenon or behavior at a time.
We're translating lists of numbers and keep track of the physical phenomena and therefore errors thats accounted for and not accounted for, and therefore the expected
or attributable errors in each translation.

[Kinematics spaces](Kinematics_spaces_lists.md) describes the transform graph.
The [semantic registry](physics/semantic_registry.md) defines the physical
quantities exchanged across layers. This page owns the phenomenon inventory and
modeling strategy.

# Measuring progress

Progress for hp-sim5 means three things:

 1. The simulator reproduces the ISO 9283 movements of the DaRUS COPacabana datasets closely, because it simulates correct, identifiable phenomena. The headline score fits frame scale, home offset and encoder scale on one PlaneA run (`20_Std_Load13900`) against the WASM solver while keeping scene physics untouched, then scores blind on the 7 other PlaneA runs and all 8 CircPath runs, removing the real robot's ~16–28 mm geometry mismatch so physics changes show up.
 2. The phenomena are modelled in Klipper, ReprapFirmware and the development repos.
 3. Autocal brings uncalibrated (for now simulated) machines into well-configured states by itself, talking only to the firmware's torque/force mode and encoder readings. We value, in order:
    - accuracy of every parameter it estimates, which needs every parameter to have one definition, so that phenomena are not conflated;
    - robustness when likely but unmodelled errors are injected, such as disturbed measurement points or phenomena modelled nowhere else;
    - wall-clock speed, once the calibration is good enough.

The [Autocal hardware observation contract](physics/autocal_observation.md) defines which G-code observations may reach ordinary calibration. Simulator instrumentation is reserved for verification and evaluation. Expansion of the observation contract requires explicit maintainer approval.

The [published dashboard](https://tobbelobb.github.io/hp-sim5/physics/) plots one track per criterion over the history of main. [physics/README.md](physics/README.md#progress-and-benchmark-history) explains what each plot measures, where its data comes from, and how to add or backfill a metric.

# Physical phenomena

This is the full list of phenomena we know about, whether or not we model them.
The IDs are used in [PHYSICS_implementation_map.md](PHYSICS_implementation_map.md).
That map shows how each phenomenon is handled at each implementation level (see below), how it is tested, what evidence supports it, whether it is on by default, and what it costs.
Open research tasks are prioritised in [research/topics/cdpr-physics-gaps.md](research/topics/cdpr-physics-gaps.md).
Add a phenomenon here and a row in the map together.

## Geometry and reeving
- G1 Anchor and effector attachment geometry (`M666 E`, per-stepper anchors)
- G2 Reeving: mechanical advantage, lines per spool, lines per axis (`M666 U O N`)
- G3 Guy wires: the fixed line length between anchor and spool (`M666 Y`)
- G4 Swivel pulleys: the anchor-side line exit point turns with the line direction
- G5 Encoder origin: line stretch from home tension (`M666 T`)
- G6 Encoder origin: residual physical slack (a fitted Autocal range intercept can absorb it)
- G7 Unequal strand sharing: slack strands on a spool shared by several lines

## Line (cable) mechanics
- L1 Intrinsic linear axial stretch of the rope, constant `EA` (`M666 S`, `winch_spring_constant`)
- L2 Non-linear low-tension stiffness `EA(F)` (braid toe region)
- L3 Structural compliance in series with the line: frame, anchors, drives (`M666.1 C`, `winch_structural_compliance`, `cablePath:seriesCompliance`)
- L4 Static tension distribution: pre-tension, min and max force, home tension (`M666 I X T`)
- L5 Viscous line damping (Kelvin–Voigt)
- L6 Line hysteresis: recoverable viscoelastic elongation retained after peak load
- L7 Creep: permanent elongation that builds up over sweeps
- L8 Catenary sag from line mass
- L9 Thermal elongation

## Spool and drum
- S1 Spool radius, gearing and steps per revolution (`M666 R L H J`)
- S2 Buildup and multi-layer winding (`M666 Q`, sim line layering)
- S3 Radial flattening of the wound line under tension (`M666 K`)
- S4 Strained spool storage: line stored on the spool at tension (`M666 V`)
- S5 Winding history: stored line keeps the tension it was wound at
- S6 Initial storage tension: the tension the line was wound on with
- S7 Dynamic slip (*Dehnschlupf*) and unwind–rewind asymmetry
- S8 Rope-on-drum friction and internal bending force loss $\Delta F_V$
- S9 Radial crushing and bedding-in of the coil stack
- S10 Fleet-angle drag where the line enters the spool

## Bearings and line guides
- B1 Pulley-sheave bearing friction and tension transmission $\Delta T_{\text{sheave}}$
- B2 Capstan friction at pinholes, eyelets and rollers ($e^{\mu\theta}$)
- B3 Pulley (wheel) inertia
- B4 Pre-sliding friction (LuGre) at direction reversals

## Effector (mover)
- E1 Gravity and mover weight (`M666 W`, `winch_mover_weight`)
- E2 Effector rotation (the platform is a 6-DOF rigid body)
- E3 Effector inertia, i.e. dynamic forces during accelerations
- E4 Bed and deposited-bead contact with Coulomb sliding friction (nozzle tip and rigid-frame probes; simulator-only, illustrative unvalidated parameters)

## Motor and drive
- M1 Open-loop stepper: detent torque, pull-out torque falling with speed (winding resistance and inductance, back-EMF, driver supply voltage, iron losses), mid-band loss of synchronism, missed steps
- M2 Closed-loop servo: cascaded position, velocity and current loops with finite gains and current-loop bandwidth; current, velocity and bus-voltage (back-EMF) limits
- M3 Torque-mode electromechanics: torque constant, speed droop, back-EMF damping
- M4 Motor Coulomb friction and stiction (Stribeck)
- M5 Windage and viscous motor drag
- M6 Cogging and force ripple
- M7 Rotor inertia and the reaction torque of mounted motors
- M8 Force realisation: the scale and offset between commanded torque and actual line tension

## Sensing
- X1 Encoder angle, unwrap and origin
- X2 Encoder noise and quantisation
- X3 Force readback: converting motor current into line force
- X4 Motor-step quantisation


# Implementation Strategy

The preferred order of implementation is:

 1. Investigate measurements of real-life physical CDPR machines or isolated experiments.
 2. Find a phenomenon that seems relevant, that could potentially explain observed errors in our simulation, firmware, and autocal.
 3. Reason about if the proposed phenomenon is the only or best explanation, or if better competing models might exist. If multiple plausible explanations exist construct
    ablation experiments to give numerical ground when comparing numerics to physical experiment. Choosing which phenomena to model, and sometimes how to model them,
    often comes down to performance and even pure taste considerations. In those cases raise the question to the human level to get clarity on what should and shouldn't
    be explicitly modelled. Effects of the remaining unmodelled physical phenomena will generally be swallowed, ie silently and implicitly compensated for, by the
    included phenomena, so it's important to be explicit about what we intend to model. Sometimes including a new phenomenon even lowers for example autocal performance
    because an older vaguer phenomenon that previously happened to cancel out an error may have gotten split into two more accurate and fine grained phenomena and no
    longer able to "swallow" or silently cancel out other effects. Reaching such degradations in performance despite incresing the granularity of the physics model is the
    sign that we should soon stop increasing granularity. There exists a sweet spot where the model is granular enough but also simple and practical enough at the same
    time. We want to stay in that sweet spot, we don't want to increase correctness/granularity forever at any cost.
    To enforce that stopping rule, open gaps in [physics/status.json](physics/status.json) are ranked by the millimetres a tested correction removes from held-out error, print error,
    or Autocal anchor error ([physics/README.md](physics/README.md#gaps-measured-ablations-and-stopping-rule)). Any effect that moves results by less than its benchmark noise floor is deferred rather than modeled further.
 4. Learn to simulate the phenomenon in hp-sim-3d so that it fits measured data.
 5. Implement the translation step, both forward and inverse as needed, in
    [hp_kinematics](hp_kinematics/README.md). Exercise it with the
    [Forward](hp_kinematics/dev/forward/) and [Flex](hp_kinematics/dev/flex/) development tools.
 6. Test the staged source in the Klipper and RRF host adapters, then export and verify both firmware distributions.
 7. Then learn to compensate for and find relevant parameters for the new kinematics in autocal/...


# Testing Strategy

At each stage we of course want to nail down behavior with tests in a fashion that signals what's intentional and what's there to match which part of what dataset.
Keeping the tests small enables us to have a layered battery of tests, with many small, isolated, super fast tests nailing down most of the behavior.
Effects of combining pieces together, such as cumulative error of multiple forward or inverse translation layers then get tested separately.

Use four tiers. Tier 0 covers isolated behavior. Tier 1 covers contracts between components and fits on recorded data.
Tier 2 runs bounded live integration. Tier 3 runs full headless autocal. Fingerprint full runs and save the results in
benchmark history so unchanged inputs can reuse a previous result. The [test commands and CI schedule](README.md#tests)
show how these tiers are run.

Whatever failure we find in a higher level, should be followed by an effort to catch exactly that
type of error in a lower, faster, more focused tier. Eg if an error in friction calculations makes a tier 2 test fail then a new test in tier 0 should be implemented that
catches that category of friction calculation errors earlier the next time. Don't just make a fix, make a test also, and put the test at as low a tier (ie as high
a speed, and as isolated) as you can.
If neccesary we might need to design better APIs and signatures/contracts at the lower levels in order to make such tests possible.
These refactoring efforts that improve testability are generally worthwhile and good for overall architecture.
This process of actively trying to broaden the reach of the low level test tiers is called "left shifting".
We prioritize left shifting because we want fast tests and good, simple, explicit, modular architecture.

Tests are not forever. When we find a test that "nails down" behavior that we no longer want then we simply delete that test.
They signify that something was intentionally implemented at one point, nothing more.
We're also constrained by time and compute, so we must place limits on how much time and compute each test layer is allowed to consume.
Limits apply to successful runs.
Failed runs will extend across time limits sometimes. That's ok as long as failures are fixed and as long as successul runs stay within limits.

Prioritizing which tests to keep and which to fix or remove can sometimes be inferred by documentation, but quite often needs to be decided by a human.
The tests determine the scope, code ownership, and overall intention of the whole repo so they should be derived from or closely associate with what's promised implicitly or
explicitly in user facing descriptions and documentation of hp-sim5.
