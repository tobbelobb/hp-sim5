# Machine/firmware consistency: CLI default machine, top-speed step loss, unreachable skycam tension

The CLI's default `--machine hp4` plays 1.50x too far in the app's default Line Layering state; one vertical move at the configured 300 mm/s loses 641 steps and drops HP4/HP5r about 604 mm because spool targets change only once per 2 ms frame; skycam configs demand tension gravity cannot supply (+0.3 mm). See the [report](report.md).
