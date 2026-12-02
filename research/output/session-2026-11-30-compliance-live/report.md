# HP5r compliance experiments

Source revision: `262171dfabbd1d4b13542414e07aa0dc03cd962a` for the recorded cadence batch; firmware build scope and other evidence sources are identified with their artifacts below.

The live paired-cadence comparison used one seed of the HP5r stick-slip scene with 18 kN elastic stiffness, 35% hysteresis and 90 s recovery. Every arm reached the existing stable-estimate stop after nine retained sweeps. The no-probe arm used the configured 20 kN for firmware evaluation. The experiment scored anchor errors against scene geometry expressed in the agreed print frame.

| Cadence | Primary / companion | Simulated s | Calibration wall s | Max anchor error mm | Jackknife mm | Cartesian RMS mm, F0 |
|---|---:|---:|---:|---:|---:|---:|
| Every pass | 18 / 16 | 4137.604 | 2445.362 | 1.671 | 1.893 | 0.0320 |
| First two profiled bootstrap sweeps | 4 / 4 | 3907.702 | 2319.324 | 1.770 | 1.639 | 0.0354 |
| No probes | 0 / 0 | 3836.780 | 2227.741 | 1.856 | 1.603 | 0.0315 |

The sparse arm saved 229.902 simulated seconds overall and 219.288 seconds in directly timed probing operations. It has evidence from four sensor motors but one seed cannot establish robustness across workspaces, machines and cable conditions. The probe changes the retained strain and therefore can affect later sweep acquisition as well as stiffness feedback.

The feedback positioner reached baseline antiphase in 16 of 18 attempts in the every-pass run. Only five of 36 loading increments had both endpoint phases verified. No unloading increment qualified. The sparse run had two verified loading increments and no verified unloading increment. When a companion is rejected at a force level, the corresponding valid primary increment remains in the estimate. The phase check is a geometric condition for cancellation of a sinusoidal cogging term. The measurement does not independently observe cogging torque or equal amplitude across the two cycles.

In the 25 kN controlled trials, each run produced two primary and two companion cycles, with all eight corresponding levels verified per run. At zero hysteresis, paired loading recovered 25.24 kN versus 23.23 kN using primary halves alone. The conditional hysteresis ratio gave 2.2% at zero and 7.2% at 15%. In the live 35% scene, the sparse and every-pass ratios gave medians of 36.9% and 53.0%. The full-cadence per-cycle range extended from 23% to 680%. Unloading read high even in the zero-hysteresis trial. Treat the branch slopes as observables and the material numbers as conditional proxies. Force recovery, retained strain, friction, cogging and spool history are confounded by the available settled measurements.

With the current RRF binary and fixed archived fitted geometry, all four stiffness values gave identical samples in the default F0 mode. In F1, Cartesian RMS on unseen forward, reverse and high-Z approaches was 0.202 mm using 13.50 kN loading, 0.119 mm using 18.94 kN unloading, 0.150 mm using the 18 kN scene elastic value, and 0.136 mm using the configured 20 kN. The same ordering held after rigid alignment. This is a fixed-geometry comparison on one fitted machine. Early local Cartesian trials used a stale RRF executable and are excluded. Both controlled material sweeps used that executable, for which the force and phase samples are retained in the raw datasets. The later Cartesian trials and complete cadence batch used the current Colab build.

The complete cadence archive was recovered and verified after the host runner exited. The three result files contain live scoring and original phase captures. The rescored JSON files use the final local diagnostic code, including unpaired-step counts and unknown pre-cycle payout. The production geometry stopping and M666 S selection rules were retained. No adaptive production cadence was selected.

## Evidence and reproduction

[Live comparison and input checksums](live-comparison.json), [controlled material results](controlled-material-results.json), [F0 Cartesian samples](cartesian-f0.json), and [F1 Cartesian samples](cartesian-f1.json) contain the measured values. [Live experiment](experiment.py), [controlled sweep](nominal_probe.py), [fixed-geometry Cartesian replay](archived_cartesian.py), and [diagnostic rescore](rescore.py) preserve the analysis entry points. The [Colab batch specification](cadence-batch.json) embeds the exact experiment script used for the live run.

The complete raw archive is `colab-results.tar.gz` in the shared Drive experiment `hp5r-compliance-feedback-20261130-recovered-batch`. See the [Drive manifest](drive-manifest.json) for the archive checksum and other files. Access uses the configured experiment artifact store.
