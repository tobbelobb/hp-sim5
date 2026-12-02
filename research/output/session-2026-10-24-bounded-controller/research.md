# Bounded controller research record

Source revision: 0419619575b7a6dcb6118254725ffa786e743028.

Objective: enforce finite managed assignments and preserve honest recovery after interruptions.
Development budget: up to 90 minutes; zero numerical runs, fits, physics steps or collections. Store/process/CLI fixtures suffice.
Hypothesis: existing launcher ownership and a durable finite allocation ledger can enforce dispatch and wall limits without a second physics lifecycle.

CTRL-013 fixture evidence supports the controller hypothesis within local
store/CLI/file-host and synthetic child-process scope. Affected checks passed
140 tests and 34 subtests. Follow-ups passed 35 controller/manager, two supervisor
and five final boundary cases. The transcript completed three distinct fixture
assignments and retained two admissions across a host restart. Passing checks
were reused for final documentation instead of repeating them.

Accepted changes from audit: stable polling revisions, explicit historical review
funding, atomic obligation transfer, admission-cache reconciliation, unknown
cleanup dispatch gate, independent launcher/reviewer deadlines and signal-safe
cleanup. Late results retain their stopped allocation boundary. Current supervisor
status remains distinct from saved world identity; historical PIDs are not adopted.

An early broad selector failed three physics-dependent imports due to missing
pxr after 69 passing cases. The failure remains in affected-tests.txt. No numerical
operation occurred. Actual coding-client/production-worker release is unproved.

Budget use: zero fits, predictions, replays, physics runs/steps, movements and
collections. No physics/dynamics changes or applicable physics delivery gate.
Next decision: bounded pool task 014, followed by integration 015 and real release
proof 016. Missing runtime/client prerequisites must remain explicit at that gate.
