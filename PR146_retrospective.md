**Yes, I think you are reading the PR correctly.** It started as an investigation into why CI became slow, turned into a fairly large system-identification research project, and ended up introducing several experimental physical corrections in autocal without demonstrating that they improve the overall calibration process.

The scientific discoveries are valuable. The production engineering value is considerably more limited so far.

There is also a legitimate architectural concern in the development direction you describe.

## **1. Did we achieve faster CI?**

Not substantially through PR #146.

The original slowdown remains largely unresolved.

HP5r impaired-machine calibration duration

Before #136

**41.2 min**

5 retained sweeps

After #136

**80.2 min**

14 retained sweeps

Intermediate settled baseline

**69.0 min**

9 retained sweeps

\#146 transient estimator

**78.1 min**

12 retained sweeps

\#146 friction offset

**83.8 min**

14 retained sweeps

\#146 offset + force floor

**81.0 min**

13 retained sweeps

Simulated time, not CI wall time. These are historical experimental results, not a fully matched comparison across revisions.

The actual CI optimizations were largely delivered in the already merged [PR #142](https://github.com/tobbelobb/hp-sim5/pull/142?utm_source=chatgpt.com):

- Avoid rebuilding unused Wasm components.
- Restore reuse of successful benchmark results for identical inputs.

PR #146 did make individual compliance probes approximately 50% faster. But compliance probes constitute a relatively small fraction of total calibration time.

The latest matched HP3 experiment shows a **3% reduction in simulated time and 1.3% reduction in wall time**. No substantial end-to-end speed improvement has yet been demonstrated for the problematic HP5r benchmark.

## **2. Your architectural interpretation is correct**

I checked the current list of changed files.

PR #146 modifies no firmware implementation and no simulator physics implementation. The changes outside autocal and research are related to Colab infrastructure.

Your usual development architecture is approximately this:

Normal physics development direction

**Physical phenomenon**

Understand and characterize using physical evidence

**Simulator**

Reproduce the phenomenon

**Firmware**

Compensate for the phenomenon during operation

**Autocal**

Identify the parameters required by the physical model

**Tests**

Verify correct behavior across the system

PR #146 has instead followed this path:

PR #146 development direction

**Slow, heavily impaired CI benchmark**

**Investigate calibration residuals**

**Discover confounding physical phenomena**

Hysteresis, friction, cogging, tension transmission

**Add experimental autocal corrections**

Fitting

VarPro

Covariance

Jackknife

Active learning

Measurement planning

New simulator physics: none. New firmware compensation: none.

The important nuance is that these phenomena already existed to varying degrees in the simulator. The PR did not invent the bearing friction or hysteresis model. It discovered how seriously those existing models interfere with autocal.

Working backwards from a failing test is perfectly reasonable as a **discovery process**. It is less attractive as an architecture for implementing the resulting physical knowledge.

## **3. We are putting complexity in the wrong place**

Consider the bearing-friction discovery.

The physical phenomenon is that cable tension can differ on opposite sides of a pulley because of bearing torque.

Approximately:

\\[ T_1-T_2=\frac{\tau\_{\mathrm{bearing}}}{r} \\]

That affects the machine regardless of whether autocal is running.

If this phenomenon is modeled properly, it could improve:

- Forward and inverse kinematics.
- Force control.
- Positioning accuracy.
- Movement planning.
- Calibration.

Instead, PR #146 experiments with fitting a scalar sensor-force offset exclusively during autocal.

That is a much narrower intervention. It does not compensate for tension differences along a reeved cable during normal machine operation, and it does not explicitly model individual pulley losses.

Even if it had worked perfectly for calibration, much of the potential value of understanding the phenomenon would remain unrealized.

The same applies to hysteresis. Identifying cable hysteresis is considerably more useful if the machine can subsequently compensate for it.

## **4. How much value did we actually create?**

I would classify the PR's outcomes as follows:

| Outcome                               | Value                               |
| ------------------------------------- | ----------------------------------- |
| Time-series encoder acquisition       | High, reusable capability           |
| Faster probe sampling                 | Genuine but modest overall benefit  |
| Improved uncertainty calculations     | Useful infrastructure               |
| Experimental adaptive probe scheduler | Promising, not established          |
| Transient stiffness estimator         | Promising, not robust               |
| Hysteresis identification             | Not achieved reliably               |
| Bearing-friction discovery            | High research value                 |
| Scalar friction compensation          | Limited demonstrated value          |
| Adaptive force floor                  | No demonstrated overall improvement |
| Faster geometry convergence           | Not achieved                        |
| New firmware compensation             | None                                |
| Colab infrastructure                  | Useful independent improvement      |

The PR currently contains approximately 38,500 added lines across 47 files. Much of that is research data and experimental output, so it would be misleading to treat it all as new algorithmic complexity.

Nevertheless, the executable autocal changes have a considerable architectural footprint relative to their demonstrated benefits.

## **5. Is this a sign of architectural ossification?**

Potentially, yes.

This is an interesting example of the kind of ossification we have discussed previously.

The pattern is:

1. Observe a problematic residual.
2. Introduce a correction parameter.
3. Discover that other algorithms do not know about the correction.
4. Propagate the correction throughout the codebase.
5. Repair inconsistencies in the resulting implementation.
6. Retain the correction as an optional feature because its benefits remain uncertain.

The repeated review findings about covariance, VarPro, jackknife and planning are symptoms of this pattern.

The introduction of `PosePhysicalModel` is a constructive response to that problem. But the deeper question remains whether all these algorithms should consume a more fundamental physical model, rather than individually learning about every new correction parameter.

If the next five physical phenomena follow the same development pattern, autocal could become quite complicated without the machine itself becoming substantially more capable.

## **6. What I would do differently going forward**

I would establish a distinction between **experimental discovery** and **production physical modeling**.

**Research experiments**

Discover phenomena, test hypotheses, develop prototype estimators

**Validated physical model**

Parameters, equations, state variables, observability and applicability

**Simulation**

Generate behavior

**Firmware**

Predict and compensate

**Autocal**

Identify parameters

**Shared validation datasets and tests**

This need not mean literally sharing source code between Python, Rust and C++. But they should share the mathematical specification, parameter semantics and reference test cases.

There will be exceptions: some phenomena are primarily relevant to measurement acquisition and do not need firmware compensation. But cable constitutive behavior and pulley tension transmission are fundamental machine physics, not merely calibration nuisances.

## **7. What should we do with PR #146 now?**

I would stop expanding it.

In retrospect, I also contributed to the scope expansion by encouraging the agent to implement experimental estimators and friction corrections inside autocal before establishing where those physical models should ultimately live.

I would consider keeping the data-acquisition improvements, research results, Colab infrastructure and useful general architectural improvements. The experimental estimators should remain opt-in, or be moved into research modules where practical, until they establish sufficient value to justify permanent integration.

The next physics development task should probably concern pulley-bearing friction as a physical model across the system, rather than another correction to the autocal residual.

And the next CI optimization task should be explicitly constrained to CI performance.

**I would regard #146 as a successful exploratory research project, a modest production improvement, and an unsuccessful attempt so far to solve the original CI slowdown.** Those are three different assessments, and we should not confuse them.

I checked the current PR file list at `42316d67` and confirmed that #142 is merged. I have not independently reviewed the latest additional fix commit or verified a fresh full HP5r benchmark on the final revision.
