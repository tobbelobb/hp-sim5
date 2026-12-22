# Shared brief for researchers

Revision under test: `7b74650b` (main). Goal: find NEW reproducible cases where hp-sim5 behaves incorrectly. Prefer bugs a user could meet with shipped scenes, configs and controls, and wrong physics. Do not fix anything.

## A finding needs
1. The smallest reproducer you can make: one script in `repro/`, run by one command from the repository root, using production code (no copied logic). It prints measured value, expected value, tolerance and PASS/FAIL, and exits 1 while the defect exists. Aim for under 60 s and under about 60 lines.
2. An oracle that does not depend on the code under test: an analytic law, conservation, symmetry, the documented contract, or real firmware behaviour. State why it is authoritative.
3. Numbers: error size, units, and how it scales with the main parameter. Include a control case that passes with the same script, showing the oracle and harness are sound.
4. The trigger in user terms (which machine, control or G-code), and the root cause as file:line if you can establish it. Mark an unproven cause as a hypothesis.
5. A novelty check. Read `../program-2026-12-11-discover-new-reproducible-cases-where-hp-sim5-behaves-incorrectl-f4d1f219/agenda.md` first (21 earlier findings). Also search `PHYSICS_implementation_map.md` (A*n* gaps, EX*n* exceptions), `OSSIFICATION.md`, `research/topics/`, `physics/work_packages/` and tests. Documented limits, approved exceptions and earlier findings do not count, unless a claimed fix does not work.

Try hard to refute each candidate: wrong units, unrealistic inputs, test-harness error, convergence tolerance, intended design. Report refuted candidates briefly. Three solid findings beat ten weak ones, and zero is an acceptable result.

## Rules
- Do not modify tracked files, commit, switch branches, open issues or PRs, or start subagents. Write only in your session directory and a scratch directory of your own under `/tmp`; remove the scratch directory at the end.
- If a tracked file changes under you, or HEAD moves, note it and say which revision your numbers come from.
- Shared 2-vCPU, 4 GiB machine, and another researcher is running. Check `free -m`. Wrap anything over about 20 s of CPU, every compile and every Chrome or firmware session in `nice flock /tmp/hp-sim5-heavy.lock ...`, with builds limited to two jobs. Keep each command under 5 min. No full test suites, no full Autocal collections, no Colab.
- Do not rebuild or replace the shared native addon (`target/native/physics.node`), Wasm or `dist*`. The addon was built from the revision under test. Port 5173 and 5174 are in use; choose another and stop your servers.
- Leave no processes running.

## Deliver in your session directory
- `report.md`: findings, most severe first, each with trigger, evidence table, reproducer command, oracle, cause, novelty and limits; then refuted candidates, what held, and what you did not cover.
- `abstract.md`: title and one result sentence linking the report.
- `provenance.json`: `investigation_id`, `date` 2026-12-22, `source_revision` (full SHA), `machine`, `evidence_type`, `status`.
- `repro/` and `evidence/` (captured output of each reproducer; small text files only).
Write results as you go, so an interruption loses little. End with a short summary: per finding, one line with severity, numbers and reproducer path.
