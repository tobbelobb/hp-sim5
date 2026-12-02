# Periodic cogging correction for compliance probes

Source revision: `262171dfabbd1d4b13542414e07aa0dc03cd962a` for the recorded simulator sweeps, as confirmed by their local run manifests; `compare.py` is the archived analysis helper.

Keep the current antiphase estimator. Continuous fitting can recover stiffness from dense and well-distributed probes with a known cogging frequency. It cannot identify stiffness from the sparse primary HP5r data, and the archive does not support trading the current fallback for a fitted correction. Both controlled-material and cadence data are recorded simulator sweeps. There were no hardware measurements or new live runs in this comparison.

## Model and observability

Let `y = Δm_s − a` in the existing elastic compatibility equation, and (q_{sj}=b/Delta F_{
m cmd}) for the sensor contribution to step `j`. At fixed frequency, the Fourier columns are the endpoint differences in sine and cosine, each multiplied by `q_sj / r_s`. Regress `y` on `b` and those columns to obtain `k`, `k × a_s,m`, and `k × b_s,m`. Dividing by a positive `k` recovers the torque coefficients. With variable known radius use the difference of the two radius-weighted endpoint terms. An unknown radius, gearing, or force calibration requires separate evidence or an explicit model. Varying sensitivity across poses belongs in the design for each step. An overall multiplicative force error is confounded with compliance.

HP5r has one additional force-mode axis whose command is constant but whose encoder moves. The coefficient from its force increment to the sensor length is `−u_sᵀ K⁻¹ u_t` in the notation of `autocal/compliance.py`. Its phase columns therefore also enter the same regression. The archive comparison uses logged per-axis angles and absorbs constant per-axis conversion factors into coefficients in force units. It keeps existing geometry and spool corrections.

The engine computes `−A sin(ωθ)`, with a configurable frequency that defaults to motor pole pairs. The collector uses a mechanical period of `1440 / J` degrees from M666 J, giving 7.2° (50 cycles/rev) for J=200. The latter is a nominal period and can differ from the physical cogging period. Independent installation and encoder-zero offsets require per-motor sine and cosine. Sharing coefficients imposes common phase and amplitude after force conversion. Half-period pairing cancels odd harmonics under equal endpoint sensitivity and amplitude. Even harmonics survive, and phase or sensitivity mismatch leaves a residual even at the fundamental.

For `M` motors and `H` harmonics, the sensor-only design contains `1 + 2MH` unknowns. One three-level loading cycle gives two rows per motor, typically both spanned by that motor's fundamental. Even two such cycles per motor saturate a two-harmonic nuisance model. For any proposed `k`, the nuisance terms absorb the discrepancy in those saturated cases. With more data, measure the norm of the commanded-force column after projecting out the Fourier columns. Its inverse squared ratio gives the OLS variance inflation factor under independent, equal-variance step residuals. The benchmark reports this as an excitation diagnostic because steps can share endpoints and history. Repeated nearby phases can produce severe variance inflation at full rank. Estimating frequency adds a nonlinear search with aliases and requires broad absolute encoder coverage and held-out cycles. In the saturated sparse regime every candidate frequency with generic full nuisance row rank scores the same residual.

At settled endpoints a common friction offset cancels if it is unchanged. Breakaway and changing friction state, direction reversals, transient dynamics, retained strain, and spool winding history need independent regressors or measurements. A retained strain increment proportional to commanded force is exactly collinear with `k` within a loading branch. Combining unloading and loading under one `k` only supplies independent information if the two histories are modeled correctly.

## Recorded HP5r sweeps

Offline reanalysis used the existing production estimator for the primary and paired baselines, and Cauchy IRLS for the periodic regressions. Branches were scored individually. For leave-one-cycle-group-out evaluation, both halves of a companion pair were held out together. A fold had to identify stiffness and every Fourier column used to predict its test rows. Primary-only results are replays of the recorded primaries, which were collected in runs that included companion moves.

| Loading data | Primary scalar, kN | Current paired, kN | Periodic sensor, primary, kN | Periodic sensor, both, kN | Both scalar, kN |
|---|---:|---:|---:|---:|---:|
| Controlled, 25 kN and zero hysteresis | 23.23 | 25.24 | — | 25.44 | 25.33 |
| Controlled, 25 kN and 15% hysteresis | 21.96 | 24.11 | — | 24.07 | 24.37 |
| Two bootstrap sweeps, 18 kN and 35% hysteresis | 13.74 | 13.86 | — | 15.74 | 16.83 |
| Full cadence, 18 kN and 35% hysteresis | 14.06 | 14.43 | 14.31 | 17.71 | 18.03 |

- Sparse loading was rank 8 with 9 columns on primaries. Both halves gave rank 9 with 16 rows and VIF 1.14, but no sensor-only holdout fold could predict the held-out motor. Sparse unloading was rank 8 of 9 even with companions. Sharing a fundamental on sparse primaries gave held-out RMS 0.07620 mm versus 0.07605 mm for the scalar. Shared sparse unloading on both halves gave 0.00883 vs 0.07694 mm across four held-out groups, an encouraging result within that one archive under the shared-phase assumption.
- On full-cadence loading primaries the per-sensor fundamental increased held-out RMS from 0.234 to 0.266 mm. Including the other torque-mode axis reduced it to 0.153 mm with one harmonic and 0.146 mm with two, with loading estimates of 13.90 and 13.84 kN. On both halves the scalar gave 0.360 mm and the four per-motor variants gave 0.411–0.562 mm. On unloading primaries the baseline held-out RMS was 0.414 mm versus 0.653 mm with sensor first harmonics.
- With both halves in the zero-hysteresis control, fitting both torque-mode axes gave 35.31 kN, VIF 718, and just 0.00219 mm in-sample RMS. The 15% control gave 31.18 kN, VIF 4,016, and 0.00080 mm in-sample RMS. In both controls a two-harmonic model was underdetermined even with companions.
- The full-cadence both-half scalar's 18.03 kN is close to scene elastic truth, but the loading observable includes retained strain. The agreement also occurs without a phase model. Neither stiffness truth nor geometry quality can be inferred from fit residual alone.
- Full cadence recorded 16 successful companions in 18 attempts, with 5/36 loading and 0/18 unloading increments paired. Removing all companion work could eliminate 115.564 simulated seconds in companion force cycles and 38.142 in positioning (153.706 s, 3.71% of the archived run). The sparse arm spent 36.974 s on companion cycles plus positioning. These are replay bounds on directly timed work. A primary-only live trajectory and its calibration time were not measured.

The no-probe archive had zero observations. Earlier nominal/impaired session summaries were inspected for context. Their raw sweeps were unavailable under the experiment paths used for this replay. The nominal archive summary reports 18.70 kN primary versus 19.56 kN with 20 verified loading increments. The two controlled material archives used the stale firmware build described in the original report.

## Controlled synthetic benchmark

200 trials per configuration, seed 12643, four sensors, true stiffness 16 kN. A static fixed-point solve makes the encoder endpoint depend on the periodic force and vice versa. Motor amplitudes vary ±25%, phases are independent, pose sensitivities range 0.050–0.085 mm/N at configured compliance, radius varies ±15%, and small pose perturbations change both between halves. Per-endpoint encoder noise is 0.008 mm. The three alternate cycles start at the primary phase, at nominal half-period, or at +60 electrical degrees. Loading pairs use both-endpoint ±45° verification with a primary fallback. Periodic fits use the measured endpoint phases and known pose sensitivities and radius. This is a reduced model with one moving force-mode sensor and controlled loading disturbances. It does not simulate full cable state, hardware breakaway, moves or return trajectories.

| Scenario | Primary cycles per motor × loading levels | Primary p95 error | Paired p95 error | Periodic primary | Periodic with antiphase companion | Periodic with +60° companion |
|---|---:|---:|---:|---:|---:|---:|
| No cogging, fit one harmonic | 2 × 3 | 1.46% | 1.02% | 3.82% | 1.01% | 1.76% |
| 1 N fundamental, fit one | 1 × 3 | 21.44% | 9.65% | — | 1.40% | 9.34% |
| 1 N fundamental, fit one | 2 × 3 | 15.46% | 5.13% | 4.42% | 1.15% | 1.74% |
| 1 N fundamental, fit one | 6 × 3 | 8.92% | 2.68% | 1.16% | 0.64% | 0.77% |
| 1 N + 0.30 N second harmonic, fit two | 2 × 3 | 15.35% | 8.40% | — | 1.83% | 3.67% |
| Same, clustered starts, fit two | 6 × 3 | 18.96% | 9.89% | 8.31% | 1.37% | 5.43% |
| Same harmonics with 0.4 N breakaway and 15% retention, fit two | 6 × 3 | 15.18% | 12.77% | 10.23% | 9.25% | 9.24% |
| Fit 50 to 51 cycles/rev data, fundamental only | 2 × 3 | 16.03% | 5.80% | 28.91% | 2.00% | 14.87% |

The absolute percentage errors are against elastic stiffness. One primary and one companion with only two levels were insufficient for the fundamental in all trials. In the one-cycle, three-level, 1 N fundamental case, the 60° offset had median VIF 49.2 versus 1.25 for the antiphase-start companion. With only two cycles per motor and clustered phases, even a one-harmonic primary fit had median VIF 85.6 and 23.87% p95 error against 11.25% for pairing in the two-harmonic case. With dense wide coverage and a correct two-harmonic model it reached 1.38% p95 without companions. The absolute elastic bias remained about 8% in the friction and retention stress case even with a correctly specified Fourier basis.

## Recommendation

Keep the phase checks and primary fallback in production. For a future replacement that preserves sparse cadence, identify per-motor ripple independently from a wider set of positions or direct force measurements, then treat the map and its uncertainty as inputs to the compliance estimator. The archive's dense primary results support investigating all moving torque-mode axes. Qualify changes on held-out physical machines and trajectories against an independent force or stiffness reference. The synthetic +60° case assumes a successful move and can be ill-conditioned even with accurate positioning.

Reproduce from the worktree with `PYTHONPATH=. OPENBLAS_NUM_THREADS=1 /home/torbjorn/repos/hp-sim5/.venv/bin/python /tmp/hp5r-periodic-compliance-20261201/compare.py`. This writes `recorded.json` with input SHA-256 hashes and `synthetic.json` with full trial summaries beside the script.
