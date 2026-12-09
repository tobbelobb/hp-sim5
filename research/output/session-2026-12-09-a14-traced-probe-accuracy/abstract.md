# A14 traced-probe accuracy

At hp-sim5 `bab60c29`, twelve deterministic headless HP3 collections test PR #187's traced compliance probes against simulator drum storage.
- Traced probes share the sweep fit's material correction exactly, and every level is traced.
- The untraced fallback stays within its `(1 − rho)` bound.
- At feasible probe forces, the two conversions differ by under 0.001 mm, below the 0.0025 mm same-instant truth floor. Their accuracy is unresolvable, and EA estimates move by at most 0.027%.

The study also found the compliance-probe settling lag A17. The [full report](report.md) covers both.
