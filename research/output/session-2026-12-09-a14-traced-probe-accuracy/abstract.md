# A14 traced-probe accuracy

At hp-sim5 `bab60c29`, twelve deterministic headless HP3 collections, rescored through the production probe conversion after the PR #187 review, test PR #187's traced compliance probes against simulator drum storage.
- Traced probes share the sweep fit's material correction exactly, and every level is traced.
- The untraced fallback stays within a `(1 − rho)` bound on accumulated motion, on every axis.
- At feasible probe forces, the two conversions differ by at most 0.0013 mm (cell means under 0.0004 mm), below the 0.0025 mm same-instant truth floor. Their accuracy is unresolvable, and EA estimates move by at most 0.021%.

The study also found the compliance-probe settling lag A17. The [full report](report.md) covers both.
