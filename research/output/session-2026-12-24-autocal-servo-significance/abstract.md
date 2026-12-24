# Autocal on perfect servos vs the ODrive: deterministic and worse

On PR #284 (d4d1b0e0) the headless Autocal benchmark has no run-to-run noise: five repeats give identical measurements. Perfect closed-loop servos fail hangprinter_3 (0/5; ODrive 5/5, 0.69 mm) and are worse on hangprinter_5 (1.80 vs 0.34 mm) and slideprinter (0.98 vs 0.30 mm). The cause was not investigated. See the [report](report.md).
