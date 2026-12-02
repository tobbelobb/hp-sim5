# hp-sim5 Physics Overview

Our main strategy in hp-sim5 is explicit modeling of physics, one phenomenon or behavior at a time.
We're translating lists of numbers and keep track of the physical phenomena and therefore errors thats accounted for and not accounted for, and therefore the expected
or attributable errors in each translation.

A more detailed overview of our kinematics strategy is available in Kinematics_spaces_lists.md.


# Physical phenomena

Some of these are copied from research/topics/cdpr-physics-gaps.md:

## Line dynamics
Line Flex (linear)
Line Flex (non-linear), Nonlinear Low-Tension Rope Stiffness $EA(F)$ & Structural Compliance
Pre-tension
Line Hysteresis (viscous)

## Spool dynamics
Line Flattening, Multi-Layer Spool Winding (`M666 Q > 0`), Radial Crushing & Fleet-Angle Drag
Tension Storage
Velocity- and Power-Loss-Dependent Dynamic Cable Slip (*Dehnschlupf* / Unwind–Rewind Asymmetry)
Spool buildup/layering


## Bearing/line guide Dynamics
Pulley-Sheave Bearing Friction & Tension Transmission ($\Delta T_{\text{sheave}}$)
Dynamic Pre-Sliding Friction (LuGre) & Rope-on-Drum Force Loss $\Delta F_V$
Swivel Pulley

## Motor dynamics
Motor Cogging
Motor Friction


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
 4. Learn to simulate the phenomenon in hp-sim-3d so that it fits measured data.
 5. Implement the translation step, ie the list-to-list transform, both forwards and inverse if needed, into relevant development subrepos such as
    - forward-transform-dev/hangprinter-forward-transform/, and
    - flex-compensation-dev/hangprinter-flex-compensation/
 6. Then implement the new kinematics into klipper and RRF/ReprapFirmware subrepos.
 7. Then learn to compensate for and find relevant parameters for the new kinematics in autocal/...


# Testing Strategy

At each stage we of course want to nail down behavior with tests in a fashion that signals what's intentional and what's there to match which part of what dataset.
Keeping the tests small enables us to have a layered battery of tests, with many small, isolated, super fast tests nailing down most of the behavior.
Effects of combining pieces together, such as cumulative error of multiple forward or inverse translation layers then get tested separately.

We currently only have "fast" and "slow" categories among the tests I think.
We should make it tiered in 4 levels, level 0, 1, 2, 3, with 3 being the slowest where full autocal runs are simulated headlessly. Such tests should be fingerprinted and
results saved in the repo so that they're never done twice needlessly.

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

