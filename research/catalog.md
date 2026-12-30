# Research catalog

Start with the topic notes for current understanding and use the linked reports
for measured results, conditions, and limitations. For archived scripts, logs
and raw results, see [personal backups](README.md#keep-the-evidence) or the
[legacy archive](../assets/README.md). Access depends on the owner.
Historical revision IDs refer to the original checkouts.

- [Physical phenomena and implementation map](../PHYSICS_implementation_map.md)
- [Open physics research questions](topics/cdpr-physics-gaps.md)
- [Autocal stretch and identifiability](topics/autocal-stretch.md)
- [Cable-row solve: where the discrete problem is ambiguous](topics/coupled-cable-solve-gaps.md)
- [Historical tooling, physics, and autocal reports](archive/README.md)

Generate a local index of saved session abstracts with
`.venv/bin/python scripts/research_index.py` and open `research/output/index.md`.
Use [experiment lookup](../.agents/skills/experiment-lookup/SKILL.md) for run
payloads in `output/experiments/` and on Drive. For running new experiments,
see the [research tools guide](README.md).
Runners whose Autocal APIs changed after they ran are listed in
[pinned_runners.json](pinned_runners.json); reproduce them at their revision with
`.venv/bin/python scripts/run_pinned_runner.py ID`.

## Numerical methods

- **HP3 stress calibration after the unified solver.** Crossed replays of the original CI sweeps locate the stopping divergence in the bootstrap data. Matched holds reproduce numerical motor oscillation. The first drag fix failed the complete calibration. [Report and reproduction](output/session-2026-12-11-hp3-stress-regression/report.md)
- **Unified cable solver.** Passive energy, motor overload and slack engagement tests, DaRUS replays and end-to-end calibration on the shared native and Wasm implementation. [Verification and timings](output/session-2026-12-10-unified-cable-solver/report.md)
- **Independent native solver timing study (NeDO-inspired, historical).** Profiles six HP3, HP4, and HP5 workloads and compares adaptive stopping, coupled solves, and other numerical methods. Conservative adaptive stopping gave 1.28–1.30× headless speedups on the HP3 and HP5 torque probes. The study did not establish the 3× target at equivalent physical accuracy. [Report](https://github.com/tobbelobb/hp-sim5/blob/3a4818d6953ee5d143b6b7753c9af9e75ffa0fa8/research/output/session-2026-12-10-native-solver-speed/report.md) · [Reproduction commands](https://github.com/tobbelobb/hp-sim5/blob/3a4818d6953ee5d143b6b7753c9af9e75ffa0fa8/research/output/session-2026-12-10-native-solver-speed/reproduce.md) · [#195](https://github.com/tobbelobb/hp-sim5/pull/195)
- **Coupled cable solve (NeDO-inspired), second pass (historical).** An experimental, off-by-default
  solve of all cable rows at once, used only on steps that passed acceptance checks. It ran
  1.1–1.5× faster per physics step on HP3/HP4 and 3–3.6× on HP5 at 20 iterations, and about
  1.3–1.4× faster in real autocalibration. The first pass's 2.2–2.8× claim was withdrawn. It
  exposed three problems in the old solver (gaps A18–A20, see [the gaps note](topics/coupled-cable-solve-gaps.md)).
  The unified cable solver above replaced it and closed A19 and A20.
  [Report](output/session-2026-12-10-investigate-whether-neural-deformable-optimizer-nedo-ideas-can-s-8fd34846/report.md)

- **Worn-wheel chatter at one substep.** Pulley friction on a moving HP5r can alternate by up to 17 % between steps while its mean stays within 0.1 %. It predates the open-loop motor fix in #240, and Autocal accuracy with the same friction does not change. [Measurements and probe](output/session-2026-12-22-worn-wheel-chatter/report.md)

- **Bug hunt, 2026-12-23.** Three investigations found eight reproducible defects at 48008789. Each has a minimal reproducer that exits 1 while the defect is present. The worst: the CLI's RRF output extrudes nothing; a move at the configured top speed drops the effector about 600 mm because spool targets are held for each 2 ms frame; the reference path drops arcs; and layered-preset homing is off by up to 8.6 mm while reporting success. [Agenda and ranking](output/program-2026-12-23-discover-new-reproducible-cases-where-hp-sim5-behaves-incorrectl-8fcdbb52/agenda.md) · [User-facing](output/program-2026-12-23-discover-new-reproducible-cases-where-hp-sim5-behaves-incorrectl-8fcdbb52/session-2026-12-23-find-user-facing-bugs-probe-how-the-simulator-and-its-cli-config-856a88de/report.md) · [Machine/firmware consistency](output/program-2026-12-23-discover-new-reproducible-cases-where-hp-sim5-behaves-incorrectl-8fcdbb52/session-2026-12-23-find-consistency-bugs-between-machine-definitions-machines-shipp-6141967b/report.md) · [Physics formulas and homing](output/program-2026-12-23-discover-new-reproducible-cases-where-hp-sim5-behaves-incorrectl-8fcdbb52/session-2026-12-23-find-wrong-physics-check-kinematics-cable-length-spool-pulley-an-145fbe9a/report.md)

## Hardware and firmware

- **COPacabana PlaneA and cable characterization.** FARO and force measurements
  support a force-sensor scale correction and revised rope and spool constants.
  The replay leaves discrepancies in payload sag, routing friction, and Y travel.
  [Report](output/session-copacabana-planea/report.md) · [Firmware and autocal handoff](output/session-copacabana-planea/autocal-handoff.md) · [DaRUS data card](../ai_docs/externally_captured_reference_data/DATA_CARD.md)
- **Spool flattening and strained storage.** RRF and Klipper compensation
  improved simulated Print Squares scores across the tested machines, including
  COPacabana. The simulator plant then used the same flattening constant, so the
  gain shows model agreement, not hardware accuracy. Unknown flattening has
  defaulted to zero since 2026-12-14. [Firmware validation](output/session-2026-11-26-firmware-spool-storage/report.md)
- **Strain storage tuning during G28.** Recording the winding during the encoder
  search leaves the spool history known for 150–250 mm of lower-line payout, at no
  cost in time or accuracy, in simulated HP3, HP4 and HP5 with both firmwares.
  Commanded force is good enough to record stored strain (EX4). Older rope still
  biases the found origin by up to about 1.3 mm at 20 N. A second lap would remove
  that at about 3 s. [Report](output/session-2026-12-22-strain-storage-tuning/report.md)
- **Anchor layout.** [Search within a 2 m radius](archive/session-anchor-layouts/report.md)

## Autocal physics and machine geometry

The following comparisons use simulated machines and datasets.

- **Perfect tracking in first-print calibration.** [Five rejections](output/session-2026-12-28-perfect-tracking-calibration/report.md) led to a [correction to the encoder hold](output/session-2026-12-28-perfect-tracking-calibration/followup.md). HP3, HP5 and Slideprinter recovered. Both stress fixtures still missed the uncertainty limit. [Repeated position holds](output/session-2026-12-29-repeated-holds/report.md) gave the same five acceptances with both finite and perfect tracking. [Ten points per direction](output/session-2026-12-29-stress-sweep-density/report.md) let both stress fixtures calibrate within eight attempts. HP3 printed successfully. Reduced-pulley HP5 stopped during homing even with exact anchors. [Compensating for pulley drag during descent](output/session-2026-12-29-hp5-homing/report.md) restored contact at all four calibrated starts. XY placement still missed the print tolerance. [Limiting extra pull by descent speed](output/session-2026-12-30-homing-impact/report.md) reduced impacts with unequal winch drag. Some extreme cases hit the bed during approach.
- **Motor friction and cogging in position mode (EX7).** While the drive has
  torque to spare, the losses move a held drum by at most their torque over the
  drive's stiffness, tens of µm of line at the approved stress scales. A moving
  drum reached 1.93 times that on the bench. Without torque to spare, open loop
  skips 3.77 mm detents for good and a servo can stay stranded under its load.
  Paired with lossless logo prints, stress losses moved the effector by at most
  21 µm on HP4 and 50 µm on HP3.
  [One-drum sweep and logo prints](output/session-2026-12-11-ex7-position-mode-bound/report.md)
- **Sparse joint calibration.** Reusing the startup paths reduces settled measurements. The accuracy tradeoff varies by machine. [Headless runs and synthetic faults](output/session-2026-12-12-autocal-design/report.md)
- **Load history in joint calibration.** Accounting for changes in free cable length recovered the reeved HP5 stress case. [Path predictions, simulated readback and fault tests](output/session-2026-12-13-joint-history/report.md)
- **Joint calibration as the default.** [Paired readback, repeatability, probe and reversal tests, and layered-spool limits](output/session-2026-12-13-joint-default/report.md)
- **Calibration under trajectory disturbances.** Paired closed-loop runs and recorded encoder perturbations test sweep selection, independent prediction checks and verified firmware application. [Results and reproduction](output/session-2026-12-11-autocal-path-validation/report.md)

- **Pulley force transfer on reversal.** Matched native loads retain opposite
  drops after opposite approaches. Reading the individual strand loads reduces
  the archived worn top-Z error to +0.104 mm at fixed stiffness.
  [Native and archived HP5r comparisons](output/session-2026-12-10-b1-matched-contact/report.md)
- **Compliance estimation, scheduling, and friction.** In the December live
  ablations, the experimental transient and friction arms took longer on
  impaired HP5r than the earlier settled baseline. Sheave friction gave an
  apparent transient compliance signal even with cable hysteresis disabled.
  [Live ablations, timed-out runs, and offline refits](output/session-2026-12-01-timeseries-compliance-sysid/report.md)
- **Cogging correction.** Periodic fitting recovered stiffness with dense,
  well-distributed probes. Sparse primary HP5r measurements could not identify
  it. [Antiphase comparison](output/session-2026-12-01-periodic-cogging-vs-antiphase/report.md)
- **Imperfect-machine benchmark.** The paired studies cover wrong stiffness,
  unequal heights, and elevated cogging. [Program agenda](output/program-2026-11-20-autocal-on-imperfect-machines-pr-121-follow-up-1-a-wrong-configu-4b12cdf0/agenda.md) ·
  [Baseline spread](output/program-2026-11-20-autocal-on-imperfect-machines-pr-121-follow-up-1-a-wrong-configu-4b12cdf0/session-2026-11-20-imperfect-machine-benchmark-and-baseline-spread-build-a-reproduc-8a1f6003/report.md) ·
  [High-cogging stopping and load caps](output/program-2026-11-20-autocal-on-imperfect-machines-pr-121-follow-up-1-a-wrong-configu-4b12cdf0/validation/high-cogging/report.md)
- **Rough bootstrap.** Requiring a second decline in the edge-ramp auto-tune
  recovered HP5r seed 3. [Reproduction and paired controls](output/program-2026-11-20-autocal-on-imperfect-machines-pr-121-follow-up-1-a-wrong-configu-4b12cdf0/session-2026-11-21-rough-bootstrap-robustness-on-imperfect-machines-hp5-pulley-redu-20f0ffb5/report.md)
- **Force realisation.** Replay isolated torque-mode ripple and showed that a
  joint force/compliance fit can reduce error. Generalization depends on phase
  coverage and the force model. [Original replay](output/program-2026-11-20-autocal-on-imperfect-machines-pr-121-follow-up-1-a-wrong-configu-4b12cdf0/session-2026-11-21-force-realisation-error-in-autocal-data-replays-t3-test-complian-8252ab16/report.md) ·
  [Blind period scan and guarded fit](output/program-2026-11-20-autocal-on-imperfect-machines-pr-121-follow-up-1-a-wrong-configu-4b12cdf0/session-2026-11-21-production-force-realisation-fitting-reuse-blind-period-scan-and-b5e5ea67/report.md)
- **Force-step probes.** A wrong configured stiffness trades against top-anchor
  height most strongly on HP5r sweeps and the ellipsoid fits. Probes reduce
  that error, with remaining force and reeving biases. [HP3 observability](output/program-2026-11-20-autocal-on-imperfect-machines-pr-121-follow-up-1-a-wrong-configu-4b12cdf0/session-2026-11-20-compliance-observability-for-the-top-anchor-height-with-todays-c-4f2510fd/report.md) ·
  [HP5r and ellipsoid probe results](output/program-2026-11-20-autocal-on-imperfect-machines-pr-121-follow-up-1-a-wrong-configu-4b12cdf0/session-2026-11-20-compliance-probe-where-stiffness-really-trades-against-the-top-a-62081729/report.md)
- **Traced probe material (A14).** In 12 reproducible headless HP3 runs, traced
  probes matched the sweep fit's material correction exactly. At feasible probe
  forces, they differed from the untraced fallback by at most 0.0013 mm, below
  the truth floor, so neither is shown more accurate. The probe settling lag (A17)
  was found along the way. [Simulated accuracy study](output/session-2026-12-09-a14-traced-probe-accuracy/report.md)
- **Home stretch.** The correction reduced the print-frame error on all ten
  paired HP3 seeds. HP5 and HP5r already use a different reference in the
  per-point flex model. [Paired study](output/program-2026-11-20-autocal-on-imperfect-machines-pr-121-follow-up-1-a-wrong-configu-4b12cdf0/session-2026-11-21-make-the-home-stretch-correction-the-default-autocal-fit-the-com-01a484d6/report.md) ·
  [Earlier HP3 diagnosis and measurement design](output/autocal_research_with_Fable5p2/report.md) ·
  [Recovery notes for the original recordings](output/autocal_research_with_Fable5p2/recovery.md) ·
  [Production hardening and validation](output/program-2026-11-15-review-and-harden-stretch-insensitive-autocal-robust-bootstrap-h-3fa9855a/report.md)
- **Uneven low anchors.** A shared height can hide tilt on HP3/HP4 and distort
  HP5/HP5r. Freeing the low heights recovered the distorted cases, and the
  jackknife follow-up kept warnings for corrupt sweeps. [Gauge and uncertainty study](output/program-2026-11-20-autocal-on-imperfect-machines-pr-121-follow-up-1-a-wrong-configu-4b12cdf0/session-2026-11-20-uneven-low-anchor-heights-the-default-point-fit-assumes-all-low-8b2f2abb/report.md)
- **Sphere meshes versus sweeps.** Flat sweeps with the point fit performed
  better once held-length disturbances were included.
  [Ellipsoid comparison](output/session-2026-11-20-ellipsoid-autocal/report.md)
- **Reeving and effector roll.** Replay connected HP4 top-anchor bias to
  effector roll and slack parallel lines. A later HP5r comparison isolated
  a remaining bias to rotation. [HP4 diagnosis](output/session-2026-11-18-hp4-autocal-dz-bias/report.md) ·
  [HP5r rotation replay](output/program-2026-11-20-autocal-on-imperfect-machines-pr-121-follow-up-1-a-wrong-configu-4b12cdf0/session-2026-11-21-isolate-the-remaining-hp5r-top-anchor-height-bias-with-controlle-76b38f06/report.md)
- **Spare-line sensing.** Matched final-data comparisons improved direct HP5
  and worsened HP5r. [Independent review and validation](output/program-2026-11-17-compare-single-sensor-versus-all-non-fixed-non-driving-sensor-po-796a850f/report.md)

## Autocal selection and regression evidence

- **Consensus membership.** Two dataset regressions defeated an unconditional
  nonworsening claim. The compared selections lacked a common unseen sweep.
  [Reviewed report](output/program-e31e5321be5940baacf677409b2579e0/workers/attempt-8cc3e522df934dafbc74a9639e34721e/report.md) ·
  [Program record](output/program-e31e5321be5940baacf677409b2579e0/report.md)
- **History ranking and bounded updates.** Fit rank and physical error
  repeatedly disagreed. Held-out scoring separated synthetic controls, but
  it sometimes selected worse geometry on saved histories.
  [Held-out sweep study](output/session-7ec4260f7410499a96f6b6bfe9c3de59/report.md) ·
  [Bounded updates and negative results](output/session-b7deb1bcc9cb418388273e2b7b9adc8c/report.md) ·
  [Unfinished baseline notebook](output/session-a71aec03021f470796a789ba7382e28a/research.md)
- **Candidate-specific validation.** A guard rejected deliberate impossible
  candidates while preserving eleven final selections. Bounded updates
  failed under winding mismatch and poor starts.
  [Model validation and collector follow-up](output/session-fdb616a454af4a6d9c1db074fbdc207d/report.md)
- **Reference replays.** The future-sweep selector improved aggregate parameter
  error but worsened five datasets. Replaying the fifth HP3 reference in a
  common environment did not recover its historical intermediate trajectory.
  [Future-sweep comparison](output/session-reference-refresh-october-7-2026/report.md) ·
  [Fifth HP3 reference audit](output/session-fifth-hp3-reference-audit/report.md)
- **Native compiler crash.** Compile-only jaxlib replays reproduced crashes.
  The first invalid memory operation remained unresolved.
  [Investigation](output/session-autocal-crash-fix-20261007/abstract.md) ·
  [Compiler reduction follow-up](output/session-autocal-native-crashes-october-7-2026/autocal-crash-compiler-update.md)
- **Collection throughput.** Guarded encoder settling cut matched HP4 simulation
  time by 25.4% on the measured workload. New-data anchor accuracy was unverified.
  [Guarded settling study](output/session-2026-10-08-improve-encoder-based-cdpr-autocalibration-in-hp-sim5-the-curren-c812e7b9/report.md) ·
  [Earlier throughput benchmark](archive/collection-performance.md)
- **Autocal flag inventory.** [Audit and experiment handoffs](output/session-autocal-flag-audit/report.md) ·
  [Integration follow-ups](archive/README.md#autocal-flag-audit-follow-ups)

## Research tooling and historical validation

- **Time to empirical feedback.** Matched CI cache trials, default local verification and two-job Colab sweep batches, with test coverage and observation comparisons. [Measurements and reproduction](output/session-2026-12-15-feedback-latency/report.md)

- **Failure hunt after PR #203.** Six investigations found 21 reproducible
  defects, none fixed. Serious ones: Klipper's live path drives the extruder
  instead of anchor 5, RRF partly applies rejected M666 arrays, Autocal can't
  apply cube-corner anchors, and the simulator ignores RRF's motor direction
  setting except in force mode. Each finding has a small failing reproducer.
  [Agenda with every finding and reproducer](output/program-2026-12-11-discover-new-reproducible-cases-where-hp-sim5-behaves-incorrectl-f4d1f219/agenda.md)
- **Second failure hunt.** Four investigations found 20 more reproducible
  defects, checked by two reviewers. The most serious were layered spools that
  drifted and snapped back about 1 mm, live RRF replies over 393 kB that never
  moved the simulator, and Klipper print files that lost 86 s in a long idle.
  Pull requests 239 and 241–248 address them, and 250 fixes a server crash found
  along the way. All evidence is from simulation and host firmware.
  [Agenda with every finding, reproducer and fix](output/program-2026-12-22-which-new-reproducible-cases-exist-where-hp-sim5-behaves-incorre-87f8ba77/agenda.md)

- [Physics development protocol audit](output/session-2026-12-09-physics-protocol-unhobbling-audit/report.md), including the explicit-read follow-up.

- [Research Program usefulness audit](output/session-program-usefulness/report.md)
- [Research instruction audit](output/session-research-instruction-audit/report.md)
- [Original runtime, collection, and full-autocal validation](archive/README.md#research-runtime-and-collection)
- [Historical engine and stability reports](archive/README.md#physics-and-performance)
