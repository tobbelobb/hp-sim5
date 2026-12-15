# Autocal verification cost

The Autocal CI workflow shares checkout, dependency installation and simulator builds across two groups. Each group runs one machine at a time in its own pytest process. A failure leaves a result for that machine and fails the group. A retry runs the eligible machines in the retried group again. Each measurement still has a separate artifact and history entry. Scheduled and manual runs still target the reduced HP5 stick-slip case.

The benchmark checkout excludes media, papers, saved research output and unrelated command streams. Fast and slow test jobs keep the full tree. The three physics measurement jobs retain the COPacabana PlaneA commands. Registry and publication jobs retain the evidence files.

## Local measurements on 2026-12-15

The baseline was `66cc4215` on a shared 2-vCPU VPS. Each time below is a single local observation. The CI comparison uses summed process time across serially invoked planning commands with a local snapshot of the history branch. It excludes network fetches, dependency setup, build and simulation.

| Workload | Before wall / CPU seconds | After wall / CPU seconds | Agreement |
| --- | ---: | ---: | --- |
| Backfill input selection, 32 first-parent commits | 21.99 / 21.64 | 4.94 / 5.09 | 195 identical machine and revision fingerprints, in order |
| Default-branch CI input checks, seven machines | 10.76 / 10.69 | 3.08 / 3.13 | Same seven selected |

The updated history verifier also accepted all 698 archived measurements from 145 revisions at `benchmark-history` commit `0de4d62e`. Import candidates are cached by file path and Git blob ID. Each revision resolves candidates against its own tree, including newly added package initializers. A missing Git blob fails the check.

At the baseline revision, Git's sparse checkout rules selected 87,606,858 bytes for Autocal and 91,624,566 bytes for the physics measurement jobs out of 1,415,531,220 tracked bytes. These are uncompressed file sizes excluding submodules. Hosted elapsed time, network traffic and runner billing remain unmeasured. Serial execution within a group can increase the elapsed time until the last machine finishes.

## Reproduce the input selection check

Run the following on each revision, saving stdout separately and comparing with `cmp`. This exercises the backfill selection loop without starting simulations.

```bash
/usr/bin/time -p .venv/bin/python - <<'PY'
from autocal.tools.benchmark_history import (
    BENCHMARK_SCENARIOS, FINGERPRINT_VERSION, MACHINES, fingerprint, git, runtime_files,
)
for rev in git('rev-list', '--first-parent', '-32', '66cc4215').splitlines():
    _, blobs = runtime_files(rev, FINGERPRINT_VERSION)
    for machine in MACHINES:
        scene = BENCHMARK_SCENARIOS.get(machine, {}).get('planar_scene')
        if scene is None or scene in blobs:
            print(rev, machine, fingerprint(rev, machine), flush=True)
PY
```

For a hosted comparison, use pushes with the same eligible machines and successful builds. Compare total runner seconds across jobs, time until all required checks finish, the per-machine review summaries and generated artifacts. Count setup failures and retries. Keep simulated time, accuracy, precision, acceptance and stop reasons separate from runner performance.
