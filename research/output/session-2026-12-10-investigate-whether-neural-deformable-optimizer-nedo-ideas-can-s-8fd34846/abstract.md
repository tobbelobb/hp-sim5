# NeDO-inspired acceleration of the native cable solver

An optional, transactional coupled solve of all cable rows (no neural network) is 1.1–1.5× faster per physics step on HP3/HP4 and 3–3.6× on HP5 at 20 sweeps, and about 1.3–1.4× faster per simulated second in real closed-loop autocalibration; it accepts only steps that match converged Gauss-Seidel sweeps (33–100% of steps), calibration outcomes stay within the numerical spread on HP3/HP4/HP5 but one hysteresis/stick-slip run failed to converge, and physical correctness is not established. [Report](report.md).
