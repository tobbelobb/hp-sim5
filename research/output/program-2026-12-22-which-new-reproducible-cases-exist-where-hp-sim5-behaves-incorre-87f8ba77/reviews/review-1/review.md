# Independent review of sessions A, B and D

Revision `7b74650b`, clean tracked tree. All 12 new findings are real. Six need a lower severity, mostly because the consequence for a normal user is overstated. The others need only wording changes. B1 stands as high, with stronger evidence than reported.

I tried changes only in a scratch copy of the engine and of `printContact.js` ([engine patch](scratch_engine.patch), [bead patch](scratch_printContact.patch)). Numbers are in [results.txt](results.txt); Autocal output is in [autocal_cause_and_recovery.txt](autocal_cause_and_recovery.txt).

## Verdicts

A = browser app (`51986402`), B = engine (`2ed706e5`), D = Autocal (`fc2cef9c`).

| Finding | Verdict | Reported severity | Mine | How I checked it |
| --- | --- | --- | --- | --- |
| B1 Layered-spool drift | Confirmed, minor wording | High | High | Reproduced with my own path; cause proved by fixing it |
| B2 Weak bed friction | Confirmed with changes | Medium-high | Low-medium | Drag derived from scene data; cause tested; loads in shipped prints measured |
| B3 Airborne nozzle braked | Confirmed with changes | Medium | Low-medium | Cause proved by fixing it; reached with an ordinary drag |
| B4 No gyroscopic term | Confirmed with changes | Low | Low | Size derived independently |
| A1 Finish ASAP gives up | Confirmed with changes | Medium-high | Medium | Script rerun, code read, Benchy speed measured |
| A2 Press truncates replay | Confirmed, minor wording | Medium | Medium | Script rerun, code read |
| A3 Drag inside a replay | Confirmed with changes | Medium | Low-medium | Script rerun, code read |
| A4 Zoom erases trace | Confirmed, minor wording | Low-medium | Low-medium | Script rerun, code read |
| A5 Ctrl+R resets | Confirmed, minor wording | Low | Low | Script rerun, code read |
| A6 First beads low | Confirmed with changes | Low | Low (cosmetic) | Cause proved by fixing it; not found in part of a Benchy |
| D1 Wrong `--machine-type` applied | Confirmed with changes | Medium-high | Medium | Rerun on RRF host firmware; both cited lines tested |
| D2 Saved anchors lost on restart | Confirmed with changes | Medium-high | Medium | Rerun on RRF host firmware; recovery tested |
| Old recordings count hold error twice | Correctly listed as known | – | – | Read only |

## Engine

### B1. Layered spools: confirmed, high

- **Different path.** HP5 round a 0.4 m square at 0.4 m/s, with my own drum-angle calculation, drifts 0.127 mm in 20 loops. Over 400 loops it reaches 1.78 mm and jumps 1.79 mm between two loops. HP4 also drifts, but my HP4 run missed 3 steps in open loop, so it is weaker evidence.
- **Cause.** Passing the drum turn and the tangent-point movement through S(θ) together removes the drift completely: 0.0000 mm on my square and on the researchers' 40 circles. Lowering only the 1 mm correction threshold does the same.
- **Effect on a shipped print.** I compared the HP4 logo print on the shipped engine and on the corrected one. The effector position differs by 0.27 mm (median), 0.97 mm (95th percentile) and at most 1.44 mm, averaged over 1 s. The two different fixes agree with each other to under 0.001 mm (median), so this is the defect and not general sensitivity.
- **Trigger.** Line Layering is ticked by default in the app (`hp-sim-3d/index.html:125`). The report should say so.
- **Correct this:** "drift grows roughly in proportion to speed × timestep" is too strong. Four times the speed gave 2.8 times the drift per loop, and four substeps cut it 2.9 times. The report's own figures show the same (6 times the speed, 4.1 times the drift). Say "grows with speed and timestep, less than proportionally".
- **Still uncertain:** why the threshold is 1 mm. I found no recorded reason, so check that before changing it.
- **Smaller reproducer:** 20 circles already fail the 0.05 mm tolerance (0.15 mm). Comparing stored length with S(θ) directly would need only a few. Keep the long run as evidence of the jump.

### B2. Bed friction: real, but it hardly touches shipped prints

- **Expected drag.** From HP5's mass, inertia and nozzle arm, the most this method can deliver is m_eff·v/dt = 0.349 N at 10 mm/s. The report measured 0.348–0.349 N. Coulomb's law gives 1.04 N at 5.2 N load and 2.30 N at 11.5 N.
- **Cause.** With the cap removed, drag returns to within 8 % of μN in two of the four failing cases. It still fails at 11.5 N with one substep, and the nozzle still does not hold. So the wider cause given in the report is right: friction only changes velocity after positions are solved.
- **Correct this:** the report says the README does not mention the limit. `hp-sim-3d/README.md:105-107` says the impulse is "limited to the impulse needed to arrest slip". The rule is documented; its effect, too little drag at low speed and no hold, is not.
- **Stronger oracle:** the README cites Müller et al. for this method. That paper adds a separate position-level step for static friction, which the engine lacks (`ai_docs/PBDBodies/PBDBodies.md:393-406`).
- **Severity.** The tests press the nozzle 4–10 mm below the bed. In the shipped Squares print, load peaked at 3.8 N on HP5 and 6.5 N on HP4, and about 99 % of contact steps ran above 50 mm/s. Full friction needs only 6 mm/s at 1 N and 17 mm/s at 3 N. The friction values are also documented as illustrative (A23). A heavily pressed or slowly dragged nozzle is affected.

### B3. Airborne nozzle: real, brief

- **Cause.** Making the nozzle read its own contact load removes the loss in every case (0.0 %).
- **Reachable.** The reproducer slackens every line by 5 m and sets a 60° tilt, which a user cannot do directly. An ordinary drag can trigger it: pulling an HP3 corner down and sideways lifts the nozzle 4.7 mm, against 20.1 mm with the fix.
- **Severity.** In that drag both versions came to rest in the same place. Pulls that lifted the whole tool were unaffected, as was level printing.
- **Correct this:** replace "for example after … letting the lines go slack" with the ordinary drag, and give the loss as 49–99 % throughout (the agenda says 98 %).

### B4. Gyroscopic term: real, low

- Rotation at constant angular velocity predicts 63.2 % and 41.1 %, matching the report.
- **Correct this:** 63 % is the largest change *within* 1 s. At 1 s it is 24 %. Write "up to 63 % within 1 s".
- The method paper the README cites includes the missing term (`PBDBodies.md:178`).

## Browser app

**Correct the introduction.** "The first three can cost a visitor a print or its replay" is wrong. Only A2 loses a replay. A1 slows the print but keeps it, and A3 happens after the print has finished. A5 is the one that loses a print.

### A1. Finish ASAP: medium

- The 10-minute limit is at the cited line, is undocumented and gives only a console warning.
- Nothing is lost: the print continues, and from the code a second press starts another 10 minutes.
- **Correct the 32 % figure.** On an otherwise quiet machine Benchy ran at 12.5× (native) and 10.3× (Wasm in Node), so ASAP would stop at about 44–53 %. My rerun of the script gave 9.0× and 39 %. Say "roughly 30–55 % on this machine". It would still not finish: that needs 23.4×.
- **Worth adding, from code only:** if the print was paused before ASAP, it goes back to paused, so an unattended job would stop.
- **Still uncertain:** nobody has waited out a real 10 minutes in a browser.

### A2. Replay truncated: medium

The cause is as cited. Stopping on a topology change is deliberate and tested. The defect is that an ordinary press causes it and nobody is told, as the report says. Call it a silent truncation, not a wrong recording.

### A3. Drag inside a replay: low-medium

- The defect is real, but replay is offered only after the job ends, so no print or recording is damaged.
- The 170 mm is a temporary pull. In the researchers' own Chrome log the nozzle was back within 28 mm of its start about 2.4 s later.
- "Still running after Exit replay" is wrong behaviour only if the user had paused the machine first. Otherwise resuming is documented. State that condition in the agenda.

### A4. Trace erased: low-medium

The clearing is an explicit call in shared view code. A later change exempted beads because camera moves do not invalidate them, and the same reasoning applies here. No document promises that the trace survives zooming, so call it a likely oversight.

### A5. Ctrl+R: low

Confirmed from the key handler, which ignores modifier keys. A real browser failing to reload was not observed; the report says so.

### A6. First beads low: low, cosmetic

- **Cause.** Applying the skip rule only when the nozzle has not risen removes the drop.
- **Narrow trigger.** Starting the next layer just 1 mm further on also removes it.
- **Not seen in a print.** In the first 20 simulated minutes of Benchy on HP4 (heights to 3.6 mm, 507,385 deposits) no bead was more than 0.6 of a layer low.
- **Correct this:** replace "Print any part whose next layer starts close…" with "a layer that starts within about a bead width of where the last one ended, such as a continuous single-wall perimeter", and add the Benchy result.

## Autocal

### D1. Wrong machine type: medium

- **Reproduced:** exit 0, and HP5 anchor D moves from (-1900, 0, -280) to (0, 0, 2020).
- **Cause.** Keeping the requested type at line 310 makes the guard at line 584 work: exit 2, nothing written. Making the mismatch an error there also stops it.
- **Partly deliberate.** The code chooses the recorded type on purpose and logs "Using 'hangprinter_3'". The defect is that this defeats the later guard and is hidden from the console.
- **Oracle limit.** The README asks users to keep the original setup but does not promise a refusal. Nothing compares the recording with the connected printer either: from the code, the correct `--machine-type hangprinter_3` sent to an HP5 would also be applied.
- **Correct "saved".** With the shipped HP5 config the wrong anchors are gone after a restart, because of D2. They persist only if `config.g` runs `M501`.
- **Severity.** It needs contradictory input and `--no-collect`, but it silently writes wrong geometry to a printer.

### D2. Saved anchors: medium

- **Reproduced:** after a restart the shipped HP3 config returns to its stock anchors.
- **"Lost" is too strong.** The calibration is still in `config-override.g`. Sending `M501` after the restart restored every anchor. Say "not loaded after a restart".
- **What users are told.** This is RRF's intended behaviour, and the firmware warns about it (`GCodes.cpp:5436`). Autocal drops that warning: it is in neither the console nor the dataset logs. The Autocal README says "saved" and never mentions `M501`, and none of the shipped configs has it. The defect is the dropped warning, `saved_parameters_permanent: true` and the shipped configs, not the firmware.
- **Correct the size.** 120 mm is the gap between the test recording's anchors and the shipped ones. A user loses whatever their own correction was.
- **Limits.** The shipped configs belong to the simulator. I did not check a real Duet configuration.

### Known defect

Section 5.5 of the ellipsoid report describes it and marks the collector fixed, so listing it separately is right. I did not rerun it.

## What I did not check

- Chrome: I read the existing log and did not start a browser.
- B1 on machines other than HP4 and HP5; B2 loads in prints other than Squares; A6 beyond the first 600,000 steps of Benchy.
- Hardware. No finding has hardware evidence.

The comparison engine was built without profile-guided optimisation. With its changes switched off it gave the same drift as the shipped addon on the 20-loop square (0.1265 mm).

The scripts here are records. They expect the patched engine and position files in `/tmp/review1`, which is deleted; `scratch_engine.patch` recreates the engine.
