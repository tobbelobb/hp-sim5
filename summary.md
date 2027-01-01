# Autocal benchmark history

Accuracy is maximum applied anchor coordinate error in mm. Precision is the largest split-fit anchor coordinate difference in mm. Convergence is simulated seconds to within 2 mm of truth. Total is simulated seconds for the whole run.

Rows group measurements by tested commit and scoring protocol. Values are medians of successful runs. Convergence requires a majority to report a time. ▲ marks a review threshold crossed since the preceding successful input under the same protocol. Individual results, wall times, and failures are in `results.jsonl`.

## hangprinter_3

| Commit | Fingerprint | Date | OK / runs | Accuracy | Precision | Converged | Total | Sweeps | Stop | Status | Subject |
|---|---|---|---:|---:|---:|---:|---:|---:|---|---|---|
| 34d659c3f5 | v2 c5c6c9b4c3d54dc48aef | 2026-12-30T17:51 | 1/1 | 0.63 | 0.56 | 1129 | 1136 | 7 | joint-validation | ok | Merge pull request #315 from tobbelobb/t3/hp5-stress-homing |
| eb7407d043 | v2 877c4f7fb43e5237b5a9 | 2026-12-29T19:13 | 1/1 | 0.63 | 0.56 | 1129 | 1136 | 7 | joint-validation | ok | Merge pull request #313 from tobbelobb/t3/perfect-tracking-calibration-investiga |
| 976891a69a | v2 f5dd4f8f9db7a162ba1c | 2026-12-28T10:52 | 1/1 | 0.77 | 0.63 | 1398 | 1405 | 7 | joint-validation | ok | Merge pull request #311 from tobbelobb/t3/calibration-to-print |
| a52211216e | v2 9282ba253df2a618092c | 2026-12-27T15:41 | 1/1 | 0.77 | 0.63 | 1398 | 1405 | 7 | joint-validation | ok | Merge pull request #310 from tobbelobb/t3/physics-gap-ranking |
| 6a33693c9a | v2 9282ba253df2a618092c | 2026-12-27T15:40 | 1/1 | 0.77 | 0.63 | 1398 | 1405 | 7 | joint-validation | ok | Merge pull request #309 from tobbelobb/t3/collector-stop-and-gap-ranking |
| e0f08a5c11 | v2 9ab595a162fb98f1328d | 2026-12-27T12:10 | 1/1 | 0.77 | 0.63 | 1398 | 1405 | 7 | joint-validation | ok | Merge pull request #308 from tobbelobb/t3/autocal-shared-range-model |
| 2965e8cca9 | v2 3c1e779b5da1e8b8fcf6 | 2026-12-27T10:50 | 1/1 | 0.77 | 0.63 | 1398 | 1405 | 7 | joint-validation | ok | Merge pull request #306 from tobbelobb/t3/rrf-motion-memory |
| 0531261ed1 | v2 3039df4f794a55314a4a | 2026-12-27T07:51 | 1/1 | 0.77 | 0.63 | 1398 | 1405 | 7 | joint-validation | ok | Merge PR #304 into landing/pr-295-307 |
| bcda08e79e | v2 735213d233c794a46983 | 2026-12-27T07:15 | 1/1 | 0.77 | 0.63 | 1398 | 1405 | 7 | joint-validation | ok | Merge pull request #298 from tobbelobb/t3/autocal-probe-modules |
| c160b7a149 | v2 51f0f5590e5ca8bfa671 | 2026-12-27T07:14 | 1/1 | 0.77 | 0.63 | 1398 | 1405 | 7 | joint-validation | ok | Merge pull request #297 from tobbelobb/t3/simulator-physics-modules |
| dd5742196a | v2 8a9868fa6ae6be892c2c | 2026-12-27T07:14 | 1/1 | 0.77 | 0.63 | 1398 | 1405 | 7 | joint-validation | ok | Merge pull request #296 from tobbelobb/t3/portable-kinematics |
| 4b20892361 | v2 712566000a4fe58b3f96 | 2026-12-26T13:52 | 1/1 | 0.77 | 0.63 | 1398 | 1405 | 7 | joint-validation | ok | Merge pull request #294 from tobbelobb/t3/cross-boundary-invariants |
| 01ee9ab22f | v2 5c21e70127159d181a2a | 2026-12-26T09:03 | 1/1 | 0.68 | 0.63 | 1092 | 1101 | 7 | joint-validation | ok | Keep both clay printing downloads available on Pages from the pinned release |
| 914cd565b6 | v2 5c21e70127159d181a2a | 2026-12-26T08:59 | 1/1 | 0.68 | 0.63 | 1092 | 1101 | 7 | joint-validation | ok | Publish the tested simulator and physics dashboard directly to Pages with compre |
| bca131c3f1 | v2 5c21e70127159d181a2a | 2026-12-25T23:18 | 1/1 | 0.68 | 0.63 | 1092 | 1101 | 7 | joint-validation | ok | Verify slim checkout assets and builds, preserve physics history and test the st |
| 2d8e274107 | v2 5c21e70127159d181a2a | 2026-12-25T22:31 | 1/1 | 0.68 | 0.63 | 1092 | 1101 | 7 | joint-validation | ok | Slim repo, generate physics map, and add fast T0 semantic invariants |
| 299282320e | v2 5c21e70127159d181a2a | 2026-12-25T09:01 | 1/1 | 0.68 | 0.63 | 1092 | 1101 | 7 | joint-validation | ok | Merge pull request #292 from tobbelobb/t3/calibrated-copacabana-headline |
| 8de729141b | v2 5c21e70127159d181a2a | 2026-12-24T22:37 | 1/1 | 0.68 | 0.63 | 1092 | 1101 | 7 | joint-validation | ok | Merge pull request #291 from tobbelobb/t3/bake-scene-lifts-into-usda |
| c1a3ab2913 | v2 d99790076ed2b04ec0df | 2026-12-24T20:37 | 1/1 | 0.69 | 1.32 | 1098 | 1107 | 7 | joint-validation | ok | Merge pull request #290 from tobbelobb/t3/slideprinter-rest-on-bed |
| cbde4809b6 | v2 3c8e1d3ea13b7d83b3fb | 2026-12-24T14:30 | 1/1 | 0.69 | 1.32 | 1098 | 1107 | 7 | joint-validation | ok | Merge pull request #279 from tobbelobb/t3/compile-gcode-default-machine |
| cb44447cdc | v2 3c8e1d3ea13b7d83b3fb | 2026-12-24T14:25 | 1/1 | 0.69 | 1.32 | 1098 | 1107 | 7 | joint-validation | ok | Merge pull request #284 from tobbelobb/t3/realistic-odrive-servos |
| c256099b60 | v2 061af61807ba6222c05a | 2026-12-24T14:24 | 1/1 | 0.71 | 1.15 | 956 | 965 | 7 | joint-validation | ok | Merge pull request #283 from tobbelobb/t3/realistic-stepper-odrive-motors |
| f035dfe210 | v2 f3af4102c6891998f0f9 | 2026-12-24T14:23 | 1/1 | 0.71 | 1.15 | 956 | 965 | 7 | joint-validation | ok | Merge pull request #281 from tobbelobb/t3/interpolate-spool-motor-target |
| a6facde361 | v2 122cc761651411d6ce8b | 2026-12-24T14:23 | 1/1 | 0.71 | 1.15 | 956 | 965 | 7 | joint-validation | ok | Merge pull request #282 from tobbelobb/t3/fix-homing-buildup-exact-root |
| ac74dae6cc | v2 bcae8d5bffbdbc2ca0e8 | 2026-12-23T10:48 | 1/1 | 0.71 | 1.15 | 956 | 965 | 7 | joint-validation | ok | Merge pull request #274 from tobbelobb/t3/line-bed-short-rule |
| a2f0691a2d | v2 fb6ddcb24b8bd10ba3e7 | 2026-12-23T10:29 | 1/1 | 0.71 | 1.15 | 956 | 965 | 7 | joint-validation | ok | Merge pull request #271 from tobbelobb/t3/line-collision-bed-reach |
| fb4be8425d | v2 0ff2c1fe57b4c0f36752 | 2026-12-23T10:28 | 1/1 | 0.71 | 1.15 | 956 | 965 | 7 | joint-validation | ok | Merge pull request #270 from tobbelobb/t3/line-collision-prints-solver |
| 5302fed099 | v2 497bb0e04a93a9292b36 | 2026-12-23T10:27 | 1/1 | 0.71 | 1.15 | 956 | 965 | 7 | joint-validation | ok | Merge pull request #273 from tobbelobb/t3/fewer-trip-wires |
| 0e96e5b4d7 | v2 497bb0e04a93a9292b36 | 2026-12-23T10:20 | 1/1 | 0.71 | 1.15 | 956 | 965 | 7 | joint-validation | ok | Merge pull request #268 from tobbelobb/t3/line-collision-prints-visual |
| 4fcd25ed79 | v2 7d88b628187ee3b1615c | 2026-12-23T10:18 | 1/1 | 0.71 | 1.15 | 956 | 965 | 7 | joint-validation | ok | Merge pull request #267 from tobbelobb/t3/line-collision-solver-visuals |
| 2e3f257419 | v2 d79082ee8dc163623694 | 2026-12-23T10:04 | 1/1 | 0.71 | 1.15 | 956 | 965 | 7 | joint-validation | ok | Merge pull request #272 from tobbelobb/ci/parallel-homing |
| ddc085bce8 | v2 d79082ee8dc163623694 | 2026-12-23T09:13 | 1/1 | 0.71 | 1.15 | 956 | 965 | 7 | joint-validation | ok | Merge pull request #266 from tobbelobb/perf/realistic-lines |
| 0c3cd7a883 | v2 5f60265440bf16833e33 | 2026-12-22T21:38 | 1/1 | 0.71 | 1.15 | 956 | 965 | 7 | joint-validation | ok | Merge pull request #262 from tobbelobb/feat/strain-storage-tuning |
| b193ccd198 | v2 39b32ada2e51843c9e4e | 2026-12-22T19:04 | 1/1 | 0.71 | 1.15 | 956 | 965 | 7 | joint-validation | ok | Merge pull request #260 from tobbelobb/chore/silence-coderabbit |
| e6230e1fa1 | v2 39b32ada2e51843c9e4e | 2026-12-22T19:02 | 1/1 | 0.71 | 1.15 | 956 | 965 | 7 | joint-validation | ok | Merge pull request #259 from tobbelobb/fix/footguns |
| 2dc52674c0 | v2 da85e71036df745e4f30 | 2026-12-22T18:09 | 1/1 | 0.71 | 1.15 | 956 | 965 | 7 | joint-validation | ok | Merge pull request #257 from tobbelobb/feat/g28-torque-homing |
| 373fdc583e | v2 37d108971ac86bb51a2b | 2026-12-22T14:40 | 1/1 | 0.71 | 1.15 | 956 | 965 | 7 | joint-validation | ok | Merge pull request #256 from tobbelobb/feat/skipped-step-voice |
| 9190bb8122 | v2 37d108971ac86bb51a2b | 2026-12-22T14:40 | 1/1 | 0.71 | 1.15 | 956 | 965 | 7 | joint-validation | ok | Merge pull request #255 from tobbelobb/fix/startup-line-tension |
| 33a8c33cd3 | v2 6b6a2f5ea007d5923422 | 2026-12-22T13:55 | 1/1 | 0.71 | 1.15 | 956 | 965 | 7 | joint-validation | ok | Merge pull request #254 from tobbelobb/fix/hp4-junction-speed |
| 167983ec1a | v2 1abbf4a54ba9ede3ddc7 | 2026-12-22T13:27 | 1/1 | 0.71 | 1.15 | 956 | 965 | 7 | joint-validation | ok | Merge pull request #252 from tobbelobb/ci/left-shift-tests |
| 69214017e7 | v2 dafa1b8efd90e49129e5 | 2026-12-22T11:34 | 1/1 | 0.71 | 1.15 | 956 | 965 | 7 | joint-validation | ok | Merge pull request #249 from tobbelobb/ci/fast-static-analysis |
| b6ce72ec86 | v2 8c471174dadaa73b8427 | 2026-12-22T11:33 | 1/1 | 0.71 | 1.15 | 956 | 965 | 7 | joint-validation | ok | Merge pull request #250 from tobbelobb/fix/rrf-disconnect-crash |
| 3cddb543dd | v2 2c40458434ad6f367678 | 2026-12-22T11:27 | 1/1 | 0.71 | 1.15 | 956 | 965 | 7 | joint-validation | ok | Merge pull request #248 from tobbelobb/fix/rrf-host-and-compile-minor |
| 78cbf68ec0 | v2 c1ac47c08df64ec0738b | 2026-12-22T11:15 | 1/1 | 0.71 | 1.15 | 956 | 965 | 7 | joint-validation | ok | Merge pull request #247 from tobbelobb/fix/contact-and-app-minor |
| 494e981242 | v2 882a2d22f5592b787cda | 2026-12-22T11:03 | 1/1 | 0.72 | 1.15 | 956 | 965 | 7 | joint-validation | ok | Merge pull request #246 from tobbelobb/fix/firmware-playback-gaps |
| 32fec61cbf | v2 1d5ae763b5df1597067f | 2026-12-22T10:54 | 1/1 | 0.72 | 1.15 | 956 | 965 | 7 | joint-validation | ok | Merge pull request #245 from tobbelobb/fix/autocal-apply-safeguards |
| ef5e632713 | v2 682bcf9e816f824ccd31 | 2026-12-22T10:54 | 1/1 | 0.72 | 1.15 | 956 | 965 | 7 | joint-validation | ok | Merge pull request #244 from tobbelobb/fix/app-asap-replay-trace |
| 1e72da72bf | v2 682bcf9e816f824ccd31 | 2026-12-22T10:54 | 1/1 | 0.72 | 1.15 | 956 | 965 | 7 | joint-validation | ok | Merge pull request #243 from tobbelobb/fix/klipper-idle-wrap |
| 2a733420d4 | v2 1d372a70613cba896327 | 2026-12-22T10:53 | 1/1 | 0.72 | 1.15 | 956 | 965 | 7 | joint-validation | ok | Merge pull request #242 from tobbelobb/fix/rrf-live-long-moves |
| e9d70a725e | v2 0ec2ebc5a91e42e1ae9c | 2026-12-22T10:53 | 1/1 | 0.72 | 1.15 | 956 | 965 | 7 | joint-validation | ok | Merge pull request #241 from tobbelobb/fix/layered-spool-drift |
| 30f348f677 | v2 afc992632da76e5441d5 | 2026-12-22T10:38 | 1/1 | 0.72 | 1.15 | 956 | 965 | 7 | joint-validation | ok | Adds config for the auto gemini code assist thing. Don't review by default... |
| 417356c6ce | v2 afc992632da76e5441d5 | 2026-12-22T10:32 | 1/1 | 0.72 | 1.15 | 956 | 965 | 7 | joint-validation | ok | Adds .coderabbit.yaml |
| 120416e4c9 | v2 afc992632da76e5441d5 | 2026-12-22T10:30 | 1/1 | 0.72 | 1.15 | 956 | 965 | 7 | joint-validation | ok | Merge pull request #240 from tobbelobb/investigate/hp3-d-recovery |
| 2817abe508 | v2 16d4a91c047b831b95ce | 2026-12-22T09:56 | 1/1 | 0.72 | 1.15 | 956 | 965 | 7 | joint-validation | ok | Merge pull request #239 from tobbelobb/fix/hp3-print-side-contact |
| 65b18a3662 | v2 3ec472b4a16ee235ea64 | 2026-12-21T15:38 | 1/1 | 0.72 | 1.15 | 956 | 965 | 7 | joint-validation | ok | Check bed clearance and cable geometry across all print installations |
| f3790c093d | v2 84c3615c644e7e5b57e4 | 2026-12-21T15:02 | 1/1 | 0.72 | 1.15 | 956 | 965 | 7 | joint-validation | ok | Merge pull request #238 from tobbelobb/hangprinter-org-realistic-default |
| 80b51deeb4 | v2 84c3615c644e7e5b57e4 | 2026-12-21T14:54 | 1/1 | 0.72 | 1.15 | 956 | 965 | 7 | joint-validation | ok | Merge pull request #237 from tobbelobb/t3/fix-unreviewed-main-commits |
| 1704980e60 | v2 0776865ad599172617b2 | 2026-12-21T13:45 | 1/1 | 0.72 | 1.15 | 956 | 965 | 7 | joint-validation | ok | Mount folded bearing holders and ceramic guides in the rigid frame to prevent fl |
| f3650962ae | v2 83f3ce93317324efcf43 | 2026-12-17T21:21 | 1/1 | 0.72 | 1.15 | 956 | 965 | 7 | joint-validation | ok | Unify Hangprinter pages, start the intro on request and pause the embedded simul |
| 774f98d38a | v2 559937621aea96fba107 | 2026-12-17T19:07 | 1/1 | 0.72 | 1.15 | 956 | 965 | 7 | joint-validation | ok | Show Finish ASAP progress and let users cancel or reset multi-machine prints |
| 916bbcac12 | v2 d53bce2e4fc3bf0ce7f9 | 2026-12-15T22:53 | 1/1 | 0.72 | 1.15 | 956 | 965 | 7 | joint-validation | ok | Merge pull request #235 from tobbelobb/perf/feedback-latency |
| 4b7fba2ed2 | v2 d53bce2e4fc3bf0ce7f9 | 2026-12-15T21:47 | 1/1 | 0.72 | 1.15 | 956 | 965 | 7 | joint-validation | ok | Merge pull request #230 from tobbelobb/perf/share-autocal-verification |
| 4ae6ac7c98 | v2 d53bce2e4fc3bf0ce7f9 | 2026-12-15T21:45 | 1/1 | 0.72 | 1.15 | 956 | 965 | 7 | joint-validation | ok | Merge pull request #229 from tobbelobb/perf/empirical-verification-pillar1 |
| ae6b00229e | v2 e3ce044affc989d00234 | 2026-12-15T21:35 | 1/1 | 0.72 | 1.16 | 958 | 968 | 7 | joint-validation | ok | Merge pull request #234 from tobbelobb/perf/ci-compiler-cache |
| 893e30203b | v2 e3ce044affc989d00234 | 2026-12-15T21:33 | 1/1 | 0.72 | 1.16 | 958 | 968 | 7 | joint-validation | ok | Merge pull request #232 from tobbelobb/perf/verification-evidence |
| 69bf71b784 | v2 e3ce044affc989d00234 | 2026-12-15T21:29 | 1/1 | 0.72 | 1.16 | 958 | 968 | 7 | joint-validation | ok | Merge pull request #233 from tobbelobb/perf/share-batch-builds |
| 18c73761cf | v2 0001b59b7d33a2c8228c | 2026-12-15T21:06 | 1/1 | 0.72 | 1.16 | 958 | 968 | 7 | joint-validation | ok | Merge pull request #231 from tobbelobb/perf/recorded-fit-cost |
| 3e1d633867 | v2 d02750f624887e0c8f6b | 2026-12-15T17:09 | 1/1 | 0.72 | 1.16 | 958 | 968 | 7 | joint-validation | ok | Merge pull request #225 from tobbelobb/consolidate/retire-ellipsoid-and-legacy-t |
| a41186c6b0 | v2 ea24b673f4bfe59e84d3 | 2026-12-15T16:55 | 1/1 | 0.72 | 1.16 | 958 | 968 | 7 | joint-validation | ok | Merge pull request #224 from tobbelobb/consolidate/slideprinter-in-joint-closure |
| 5bbc0e3c9b | v2 92383f400ecbfaafa533 | 2026-12-15T16:36 | 1/1 | 0.72 | 1.16 | 958 | 968 | 7 | joint-validation | ok | Merge pull request #227 from tobbelobb/simplify/rrf-host-stubs-and-shims |
| f49b13cc1d | v2 62407a8496552f190693 | 2026-12-15T12:43 | 1/1 | 0.72 | 1.16 | 958 | 968 | 7 | joint-validation | ok | Merge pull request #220 from tobbelobb/simplify/integrations-shared-layers |
| 01de6fefb1 | v2 37674ef946254fe4c8b8 | 2026-12-15T12:36 | 1/1 | 0.72 | 1.16 | 958 | 968 | 7 | joint-validation | ok | Merge pull request #222 from tobbelobb/simplify/autocal-control-js |
| 24391e1e6d | v2 e74a55fdbb13db432963 | 2026-12-15T12:30 | 1/1 | 0.72 | 1.16 | 958 | 968 | 7 | joint-validation | ok | Merge pull request #221 from tobbelobb/simplify/research-python-and-dashboard |
| d42dd07dc8 | v2 e74a55fdbb13db432963 | 2026-12-15T12:26 | 1/1 | 0.72 | 1.16 | 958 | 968 | 7 | joint-validation | ok | Merge pull request #213 from tobbelobb/simplify/klipper-unified-playback |
| f9ad17f1b4 | v2 a89c4daebec40f7a08bd | 2026-12-15T12:22 | 1/1 | 0.72 | 1.16 | 958 | 968 | 7 | joint-validation | ok | Merge pull request #217 from tobbelobb/simplify/hp-sim-3d-app-and-scene-loader |
| bb6898003a | v2 e6c40ac4f2722cf1cb94 | 2026-12-15T12:16 | 1/1 | 0.72 | 1.16 | 958 | 968 | 7 | joint-validation | ok | Merge pull request #216 from tobbelobb/simplify/scripts-python-and-rrf-host-dead |
| 69a56b3201 | v2 33c1d3a5f997c0605b46 | 2026-12-15T11:59 | 1/1 | 0.72 | 1.16 | 958 | 968 | 7 | joint-validation | ok | Merge pull request #214 from tobbelobb/simplify/src-js-dead-physics-and-render |
| 38b7c3709b | v2 0bc74bf3a8d6c7863896 | 2026-12-14T21:53 | 1/1 | 0.72 | 1.16 | 958 | 968 | 7 | joint-validation | ok | Merge pull request #212 from tobbelobb/audit/agent-instructions-and-guards |
| 05df543e35 | v2 e2ca3a7da50c94bc778d | 2026-12-14T16:24 | 1/1 | 0.72 | 1.16 | 958 | 968 | 7 | joint-validation | ok | Merge pull request #211 from tobbelobb/codex/spool-default-gates |
| 35d7d9945d | v2 67d9605c6bde60125987 | 2026-12-14T09:46 | 1/1 | 0.67 | 0.54 | 957 | 966 | 7 | joint-validation | ok | Merge pull request #210 from tobbelobb/autocal/halve-joint-calibration-time |
| 46c711ccc6 | v2 2550aedcabca098dddf9 | 2026-12-13T23:17 | 1/1 | 0.52 | 0.78 | 1983 | 2023 | 8 | joint-validation | ok | Merge pull request #209 from tobbelobb/autocal/machine-time |
| afb32c6951 | v2 2c04e5b42fee289ef0b2 | 2026-12-13T18:20 | 1/1 | 0.55 | 0.87 | 2194 | 2234 | 8 | joint-validation | ok | Merge pull request #208 from tobbelobb/autocal/joint-consolidation |
| 75f4ee368d | v2 e299214a9cb70bef26aa | 2026-12-13T17:14 | 1/1 | 0.55 | 0.87 | 2194 | 2234 | 8 | joint-validation | ok | Merge pull request #207 from tobbelobb/autocal/joint-default |
| 5479a4c401 | v2 cf2ab45d22c43a1e05e1 | 2026-12-13T02:17 | 1/1 | 0.30 | 0.93 | 2289 | 2907 | 6 | stable-estimate | ok | Merge pull request #206 from tobbelobb/autocal/joint-load-history |
| 8f8a40722b | v2 aae4f74233f991814d86 | 2026-12-13T00:34 | 1/1 | 0.30 | 0.93 | 2289 | 2907 | 6 | stable-estimate | ok | Merge pull request #205 from tobbelobb/autocal/sparse-joint-calibration |
| 20ad2c0c52 | v2 669c59c400e0257f1180 | 2026-12-12T15:29 | 1/1 | 0.30 | 0.93 | 2289 | 2907 | 6 | stable-estimate | ok | Merge pull request #204 from tobbelobb/research/sim-failure-hunt |
| 3449333f56 | v2 b7d00fd8efbe60caf0c6 | 2026-12-11T21:34 | 1/1 | 0.29 | 0.93 | 2289 | 2907 | 6 | stable-estimate | ok | Merge pull request #203 from tobbelobb/autocal/hardware-observations |
| 5a1f01b181 | v2 1bc8884799a661e21393 | 2026-12-11T17:54 | 1/1 | 0.28 | 0.96 | 2324 | 2985 | 6 | stable-estimate | ok | Merge pull request #202 from tobbelobb/autocal/sweep-reliability |
| 12f6364be9 | v2 620ee5041006cf58c1c0 | 2026-12-11T11:26 | 1/1 | 0.39 | 1.04 | 2325 | 2986 | 6 | stable-estimate | ok | Merge pull request #200 from tobbelobb/physics/hp3-autocal-regression |
| df232dd183 | v2 620ee5041006cf58c1c0 | 2026-12-11T11:25 | 1/1 | 0.39 | 1.04 | 2325 | 2985 | 6 | stable-estimate | ok | Restricts research-program skill activation to explicit user driven invocations. |
| 3a48e2d43f | v2 620ee5041006cf58c1c0 | 2026-12-11T11:13 | 1/1 | 0.39 | 1.04 | 2325 | 2985 | 6 | stable-estimate | ok | Merge pull request #199 from tobbelobb/refactor/named-packed-layout |
| d47d3d087a | v2 a6755b2aac3f672b163c | 2026-12-11T10:36 | 1/1 | 0.39 | 1.04 | 2325 | 2985 | 6 | stable-estimate | ok | Merge pull request #197 from tobbelobb/docs/post-unified-solver-staleness |
| 08803f127a | v2 1a53bc35e40f8781a5b3 | 2026-12-11T10:30 | 1/1 | 0.39 | 1.04 | 2325 | 2985 | 6 | stable-estimate | ok | Merge pull request #198 from tobbelobb/tooling/reliable-research-workflows |
| d60e4cdb61 | v2 5efd0269d92f55a0ac06 | 2026-12-10T23:18 | 1/1 | 0.39 | 1.04 | 2325 | 2986 | 6 | stable-estimate | ok | Updates .gitignore |
| a6d10e8324 | v2 5efd0269d92f55a0ac06 | 2026-12-10T23:10 | 1/1 | 0.39 | 1.04 | 2325 | 2985 | 6 | stable-estimate | ok | Merge pull request #196 from tobbelobb/physics/unified-cable-solver |
| 2f337256aa | v2 a0c452010be591dfbf83 | 2026-12-10T18:45 | 1/1 | 0.39 | 1.00 | 2328 | 2992 | 6 | stable-estimate | ok | Merge pull request #194 from tobbelobb/physics/coupled-cable-solve |
| fceed731f9 | v2 b36c32812b7278b8d042 | 2026-12-10T13:07 | 1/1 | 0.39 | 1.02 | 2328 | 2992 | 6 | stable-estimate | ok | Merge pull request #193 from tobbelobb/autocal/stiffness-acceptance |
| 805c7c760f | v2 347f72cc19817ff805c8 | 2026-12-10T12:26 | 1/1 | 0.39 | 1.02 | 2328 | 2992 | 6 | stable-estimate | ok | Merge pull request #192 from tobbelobb/autocal/shared-range-physics |
| 42bd07f7ab | v2 50cf05f52f936f9a6d70 | 2026-12-10T11:40 | 1/1 | 0.39 | 1.02 | 2328 | 2992 | 6 | stable-estimate | ok | Merge pull request #190 from tobbelobb/physics/a16-scene-initialization |
| ce2e08d486 | v2 c552a34234a4b802965b | 2026-12-10T09:42 | 1/1 | 0.39 | 1.02 | 2330 | 2983 | 6 | stable-estimate | ok | Merge pull request #189 from tobbelobb/physics/b1-matched-contact |
| 36dd731c5c | v2 7fdfbf050a81398fe3f6 | 2026-12-10T08:47 | 1/1 | 0.39 | 1.02 | 2330 | 2983 | 6 | stable-estimate | ok | Merge pull request #187 from tobbelobb/physics/s5s6-material-payout |
| 3230f66195 | v2 713533364a94b93e7246 | 2026-12-09T16:24 | 1/1 | 0.39 | 1.02 | 2330 | 2983 | 6 | stable-estimate | ok | Merge pull request #185 from tobbelobb/physics/m8x3-simulator-proximal-readings |
| b42c89999d | v2 62315d2a217f29b8be4f | 2026-12-09T10:37 | 1/1 | 0.30 | 0.93 | 2331 | 2990 | 6 | stable-estimate | ok | Merge pull request #179 from tobbelobb/physics/a3-force-station |
| 6938261567 | v2 4a2987b213352385a14f | 2026-12-08T22:07 | 1/1 | 0.30 | 0.93 | 2331 | 2990 | 6 | stable-estimate | ok | Increases Claude compaction limit from 200k to 400k |
| 8b01dd5667 | v2 4a2987b213352385a14f | 2026-12-08T22:05 | 1/1 | 0.30 | 0.93 | 2331 | 2990 | 6 | stable-estimate | ok | Update RRF and klipper submodule pointers to merged L1/L3/S4 tips |
| d12873c575 | v2 40a4adb746c1d372cebf | 2026-12-08T22:04 | 1/1 | 0.30 | 0.93 | 2331 | 2990 | 6 | stable-estimate | ok | Merge pull request #176 from tobbelobb/physics/l1-l3-s4-decoupling |
| 470ead23f7 | v2 0a516321b7e7c19391b8 | 2026-12-08T15:26 | 1/1 | 0.29 | 0.91 | 2331 | 2990 | 6 | stable-estimate | ok | Merge pull request #174 from tobbelobb/physics/publish-dashboard-redirect |
| f4f39d1852 | v2 0a516321b7e7c19391b8 | 2026-12-08T14:58 | 1/1 | 0.29 | 0.91 | 2331 | 2990 | 6 | stable-estimate | ok | Merge pull request #173 from tobbelobb/physics/dashboard-backfill |
| 49f5d048c7 | v2 0a516321b7e7c19391b8 | 2026-12-08T14:17 | 1/1 | 0.31 | 0.91 | 2331 | 2985 | 6 | stable-estimate | ok | Merge pull request #172 from tobbelobb/physics/progress-dashboard |
| db4f74258e | v2 0a516321b7e7c19391b8 | 2026-12-08T00:43 | 1/1 | 0.29 | 0.91 | 2331 | 2990 | 6 | stable-estimate | ok | Merge pull request #171 from tobbelobb/physics/s5-s6-winding-history |
| 092831d9d6 | v2 8636cfdddbfa629f9f3c | 2026-12-06T11:31 | 1/1 | 0.29 | 0.91 | 2331 | 2990 | 6 | stable-estimate | ok | Merge pull request #168 from tobbelobb/physics/b1-numerical-contract |
| a691c7f12e | v2 827831dd187b7b5b70c5 | 2026-12-06T11:01 | 1/1 | 0.29 | 0.91 | 2331 | 2990 | 6 | stable-estimate | ok | Merge pull request #169 from tobbelobb/maintenance/rrf-upstream-pins |
| c71ff0b7cf | v2 7c71c84e277571ca4cd7 | 2026-12-06T01:50 | 1/1 | 0.29 | 0.91 | 2331 | 2990 | 6 | stable-estimate | ok | Merge pull request #167 from tobbelobb/physics/b1-sheave-transmission |
| c433ef5674 | v2 80fb9c282619a4867da4 | 2026-12-05T14:22 | 1/1 | 0.29 | 0.91 | 2331 | 2990 | 6 | stable-estimate | ok | Merge pull request #166 from tobbelobb/physics/force-observation-contract |
| 5a22b7c199 | v2 c69b588cd222e3586721 | 2026-12-04T15:47 | 1/1 | 0.29 | 0.91 | 2331 | 2990 | 6 | stable-estimate | ok | Merge pull request #164 from tobbelobb/physics/completion-dashboard |
| ac38ea2432 | v2 c69b588cd222e3586721 | 2026-12-04T11:40 | 1/1 | 0.29 | 0.91 | 2331 | 2990 | 6 | stable-estimate | ok | Merge pull request #158 from tobbelobb/cdpr/shared-kinematics-contract |
| bd4861260e | v2 c69b588cd222e3586721 | 2026-12-04T10:39 | 1/1 | 0.29 | 0.91 | 2331 | 2990 | 6 | stable-estimate | ok | Merge pull request #157 from tobbelobb/fix/rrf-host-file-completion |
| 9d64034fda | v2 69c181e47e055a1077d7 | 2026-12-03T21:56 | 1/1 | 0.29 | 0.91 | 2331 | 2990 | 6 | stable-estimate | ok | Merge pull request #155 from tobbelobb/cdpr/line-transforms |
| 65634fb572 | v2 050a24d95a4fe791fdb4 | 2026-12-03T19:29 | 1/1 | 0.29 | 0.91 | 2331 | 2990 | 6 | stable-estimate | ok | Merge pull request #153 from tobbelobb/physics/darus4614-circular-path |
| d2837111e1 | v2 050a24d95a4fe791fdb4 | 2026-12-03T18:39 | 1/1 | 0.29 | 0.91 | 2331 | 2990 | 6 | stable-estimate | ok | Merge pull request #154 from tobbelobb/docs/research-mcp-discovery |
| aeb9326099 | v2 050a24d95a4fe791fdb4 | 2026-12-03T18:02 | 1/1 | 0.29 | 0.91 | 2331 | 2990 | 6 | stable-estimate | ok | Merge pull request #152 from tobbelobb/t3/native-physics-generation-gc |
| d0e7d41004 | v2 b148491bec8c04f2c709 | 2026-12-03T16:47 | 1/1 | 0.29 | 0.91 | 2331 | 2990 | 6 | stable-estimate | ok | Merge pull request #151 from tobbelobb/t3/shift-left-autocal-ci |
| e99b0a154f | v2 6175119e060653aa94ee | 2026-12-03T13:20 | 1/1 | 0.29 | 0.91 | 2331 | 2990 | 6 | stable-estimate | ok | Merge pull request #149 from tobbelobb/physics/top-three-asymmetries |
| 38a1254ec8 | v2 50a132e51f98c6b220dd | 2026-12-02T20:52 | 1/1 | 0.43 | 0.70 | 2384 | 3026 | 6 | stable-estimate | ok | Adds research md files ownership plan to OSSIFICATION.md |
| 62d5dadc8b | v2 50a132e51f98c6b220dd | 2026-12-02T20:48 | 1/1 | 0.43 | 0.70 | 2384 | 3026 | 6 | stable-estimate | ok | Some cleanup |
| e5fdb878f9 | v2 ced0a9dcff96b7ce9805 | 2026-12-02T08:31 | 1/1 | 0.43 | 0.70 | 2384 | 3026 | 6 | stable-estimate | ok | hangprinter.org/resources: hp-sim -> hp-sim5 |
| 1bb6fcc469 | v2 ced0a9dcff96b7ce9805 | 2026-12-02T08:30 | 1/1 | 0.43 | 0.70 | 2384 | 3026 | 6 | stable-estimate | ok | Merge pull request #145 from tobbelobb/t3/explicit-stream-origin |
| ba8da22b6e | v2 7f5df912a4cc091b0776 | 2026-12-02T07:03 | 1/1 | 0.43 | 0.70 | 2384 | 3026 | 6 | stable-estimate | ok | Merge pull request #146 from tobbelobb/autocal/timeseries-compliance-sysid |
| 035ae5c91c | v2 ba0456e23bd42cebd498 | 2026-12-01T09:11 | 1/1 | 0.44 | 0.75 | 2440 | 3120 | 6 | stable-estimate | ok | Merge pull request #144 from tobbelobb/autocal/compliance-feedback |
| a935e89fe7 | v2 ba0456e23bd42cebd498 | 2026-12-01T09:08 | 1/1 | 0.44 | 0.75 | 2440 | 3120 | 6 | stable-estimate | ok | Merge pull request #143 from tobbelobb/autocal/compliance-feedback |
| 262171dfab | v2 e8298786cca0722253d3 | 2026-11-30T19:52 | 1/1 | 0.47 | 0.74 | 2441 | 3120 | 6 | stable-estimate | ok | Merge pull request #142 from tobbelobb/fix/hp5-profiled-bootstrap |
| 723b0646e6 | v2 bbd5075b3d2d13c82b3b | 2026-11-20T11:17 | 1/1 | 0.81 | 1.53 | 3574 | 5516 | 10 | stable-estimate | ok | Merge pull request #120 from tobbelobb/t3/autocal-logging-format |
| 923c2baaa0 | v2 9bf824b3cb4bb9eb78b2 | 2026-11-19T14:17 | 1/1 | 0.81 | 1.53 | 3574 | 5516 | 10 | stable-estimate | ok | Replaces ellipse fit with point fit |
| 73a826d1c6 | v2 a6a8f9c907fed41c7491 | 2026-11-18T23:25 | 1/1 | 0.96 | 2.27 | 3574 | 4547 | 7 | stable-estimate | ok | Publish illustrated HP4 autocalibration hardware research note |
| cc13e84df0 | v2 a6a8f9c907fed41c7491 | 2026-11-18T23:19 | 1/1 | 0.96 | **2.27 ▲** | 3574 | 4547 | 7 | stable-estimate | ok | Merge pull request #118 from tobbelobb/t3/fix-native-recording-scene-content |
| e0b0999401 | v2 a6a8f9c907fed41c7491 | 2026-11-18T23:19 | 1/1 | 0.90 | 1.22 | 3574 | 5265 | 9 | stable-estimate | ok | Merge pull request #111 from tobbelobb/autocal-simpler-ranking-and-score |
| c067590e8a | v2 30db440fefb61681cd67 | 2026-11-18T23:18 | 1/1 | 0.96 | 1.22 | 3574 | 5265 | 9 | stable-estimate | ok | Merge pull request #119 from tobbelobb/hp4-roll-slack-parallel-lines |
| 7a1b0e84c1 | v2 daf2711f048f74674685 | 2026-11-18T21:19 | 1/1 | 0.96 | 1.22 | 3574 | **5265 ▲** | 9 | stable-estimate | ok | Merge pull request #117 from tobbelobb/t3/fix-worker-quality-history-timing |
| d0bcec359b | v2 601c1ee74abcc697f5b3 | 2026-11-18T21:18 | 1/1 | 0.96 | 2.27 | 3574 | 4547 | 7 | stable-estimate | ok | Merge pull request #116 from tobbelobb/t3/fix-length-telemetry |
| f0f14274f1 | v2 a86ca215a4df1b6c8760 | 2026-11-18T21:17 | 1/1 | 0.96 | 2.27 | 3574 | 4547 | 7 | stable-estimate | ok | Merge pull request #115 from tobbelobb/t3/fix-reset-recording-generations |
| f373f1f010 | v2 a86ca215a4df1b6c8760 | 2026-11-18T21:17 | 1/1 | 0.96 | 2.27 | 3574 | 4547 | 7 | stable-estimate | ok | Merge pull request #114 from tobbelobb/t3/isolate-recorder-failures |
| f2be134944 | v2 83c9b259b9ba93896b0a | 2026-11-18T21:16 | 1/1 | 0.96 | 2.27 | 3574 | 4547 | 7 | stable-estimate | ok | Merge pull request #113 from tobbelobb/t3/fix-noop-payload-resume |
| 20da983feb | v2 5cb6a2120b678a5e1b10 | 2026-11-18T18:17 | 1/1 | 0.96 | 2.27 | 3574 | 4547 | 7 | stable-estimate | ok | Merge pull request #109 from tobbelobb/codex/autocal-benchmark-history-review |
| e4785901fa | v1 21a14da94822c449f3df | 2026-11-18T16:53 | 1/1 | 0.96 | 1.22 | 3574 | 5265 | 9 | stable-estimate | ok | Merge pull request #108 from tobbelobb/codex/autocal-benchmark-ci-history |
| 0623060e22 | v1 918282e8dd16861d93d9 | 2026-11-18T11:48 | 1/1 | 0.96 | 1.23 | 3574 | 5255 | 9 | stable-estimate | ok (legacy) | Track autocal benchmark per machine and warn on regressions |
| ce4afd7eb4 | v1 06db97d84a35ba5aa433 | 2026-11-18T11:39 | 1/1 | 0.96 | 1.23 | 3574 | 5255 | 9 | stable-estimate | ok (legacy) | Merge pull request #101 from tobbelobb/t3/rrf-host-standstill-bookkeeping |
| 97091d345c | v1 a022a67f9914a70868d5 | 2026-11-18T11:39 | 1/1 | 0.96 | 1.23 | 3573 | 5255 | 9 | stable-estimate | ok (legacy) | Merge pull request #100 from tobbelobb/t3/fix-ambient-layering-plan |
| 13433a9eb5 | v1 2d946c3b5cbb6748c8fd | 2026-11-18T11:12 | 1/1 | 0.96 | 1.23 | 3573 | 5255 | 9 | stable-estimate | ok (legacy) | Keep one browser collector session across autocal sweeps |
| 99c8820d66 | v1 6d3d0ef8d007f46b5e5b | 2026-11-18T10:28 | 1/1 | 0.96 | 1.23 | 3573 | 5255 | 9 | stable-estimate | ok (legacy) | Honor equal-strain collection in fresh HP5 bootstraps |
| 0652a47b95 | v1 59a27dffd43f5c1131c2 | 2026-11-18T10:27 | 1/1 | 0.96 | 1.23 | 3573 | 5255 | 9 | stable-estimate | ok (legacy) | Read the spare HP5 encoder during ordinary sweep motion |
| 6826087176 | v1 db2dae9cd5e2d3ec6092 | 2026-11-17T16:57 | 1/1 | 0.96 | 1.23 | 3573 | 5255 | 9 | stable-estimate | ok (legacy) | Use HP5 spare ranges throughout calibration and stop after agreeing good fits |
| 089a7ad371 | v1 26d7b439505144353268 | 2026-11-17T15:26 | 1/1 | 0.96 | 1.23 | 3573 | 5255 | 9 | stable-estimate | ok (legacy) | Measure the redundant HP5 line during profiled autocal sweeps |
| c2450975d7 | v1 8bf07189f234b1820d1b | 2026-11-17T11:00 | 1/1 | 0.96 | 1.23 | 3573 | 5255 | 9 | stable-estimate | ok (legacy) | Match firmware anchor workspaces and select gravity-side forward solutions |
| 77351be962 | v1 ef4bc0e5253bed6847bb | 2026-11-17T10:12 | 1/1 | 0.96 | 1.23 | 3573 | 5255 | 9 | stable-estimate | ok (legacy) | Correct HP5 per-pose stretch fitting and validate guarded forward transforms |
| f7b8845863 | v1 0daf68fab727dab5973f | 2026-11-17T09:19 | 1/1 | 0.96 | 1.23 | 3573 | 5255 | 9 | stable-estimate | ok (legacy) | Fix cable initialization, stream resets, layering edits and angle unwrap (#99) |
| 84645fdc2d | v1 ee722f128e61799a660a | 2026-11-16T18:08 | 1/1 | 0.89 | 1.42 | 3572 | 5519 | 10 | stable-estimate | ok (legacy) | Rigid body render edges: name the polyline, allow prim paths |
| 0ba1b72250 | v1 86d054ded7b0725b37fd | 2026-11-16T16:52 | 1/1 | 0.89 | 1.42 | 3572 | **5519 ▲** | 10 | stable-estimate | ok (legacy) | Fix firmware flex force solvers, harden HP5 autocal planning, sync dev repos |
| e5593f4487 | v1 a712bacfb38f9d76592c | 2026-11-16T15:39 | 1/1 | 0.92 | 2.27 | 3573 | 4552 | 7 | stable-estimate | ok (legacy) | Add square five-anchor Hangprinters with firmware print support |
| 876e22d2b0 | v1 4f48d3182c1f999361fa | 2026-11-16T12:25 | 1/1 | 0.92 | **2.27 ▲** | 3573 | 4551 | 7 | stable-estimate | ok (legacy) | Stop autocal when the estimate stops moving, keep sweeps clear of anchors, drop  |
| f0efe6cc21 | v1 d0b4db068a2f6e80ff5e | 2026-11-16T11:19 | 1/1 | 0.86 | 0.78 | 3573 | 6765 | 14 | patience | ok (legacy) | Allow one motor step when checking that the drive reached a spool-reserve target |
| baf71e7224 | v1 b62bd5cb2b9cb06c5ecd | 2026-11-16T10:17 | 1/1 | 0.86 | 0.78 | 3573 | 6765 | 14 | patience | ok (legacy) | Adds speed readout |
| 97971144ed | v1 977f1ca62c86dce51722 | 2026-11-15T21:50 | 1/1 | 0.86 | 0.78 | 3573 | 6765 | 14 | patience | ok (legacy) | Document measured workspace exploration and remove obsolete spread import |
| 5251f749b2 | v1 06fff392479e57bb1b9e | 2026-11-15T17:36 | 1/1 | 0.86 | 0.78 | 3573 | **6765 ▲** | 14 | patience | ok (legacy) | Verify commanded returns and abort collection on failed recovery |
| dfc0e3e3f4 | v1 0eb2dee794f335c46083 | 2026-11-15T17:23 | 0/1 | – | – | – | – | – |  | retry (legacy) | Learn safely rejected workspace probes and preserve feasible strain profiles |
| 8338be8f58 | v1 b79e8c72e15a54a4e3e3 | 2026-11-15T16:54 | 0/1 | – | – | – | – | – |  | failed (legacy) | Probe later sweep points locally and account for reeving in force profiles |
| ecf052eba1 | v1 d8f8bb09a0f7e959179d | 2026-11-15T16:26 | 0/1 | – | – | – | – | – |  | failed (legacy) | Scope reserve evidence to measured samples, intervals and preload |
| 6ab979c367 | v1 58bce49a378dd960ca32 | 2026-11-15T16:16 | 0/1 | – | – | – | – | – |  | failed (legacy) | Explore successive measured workspace and verify spool reserve in production |
| 60efc2915f | v1 9d4bc55ff5dbe47f97b8 | 2026-11-15T13:34 | 1/1 | 1.68 | 2.60 | unavailable | 4457 | 8 | spread-consensus | ok (legacy) | Withdraw live terminal pilot and harden collection writes and interruption |
| a2f47d14fa | v1 9a3170ca6e268bfd2ebc | 2026-11-15T13:06 | 1/1 | 1.68 | 2.60 | unavailable | 4457 | 8 | spread-consensus | ok (legacy) | Pilot a common fresh terminal sweep for frozen candidate validation |
| 7038fa0502 | v1 5b81c7c70fac9387d18e | 2026-11-15T12:48 | 1/1 | 1.68 | 2.60 | unavailable | 4457 | 8 | spread-consensus | ok (legacy) | Preserve interrupted status and update spool-search examples and checks |
| cbc8058185 | v1 da038aa8f8c6c682cf93 | 2026-11-15T12:32 | 1/1 | 1.68 | 2.60 | unavailable | 4457 | 8 | spread-consensus | ok (legacy) | Clarify that fit quality does not certify anchor accuracy |
| 129b50686c | v1 e75cadebc057c47d7aeb | 2026-11-15T12:32 | 1/1 | 1.68 | 2.60 | unavailable | 4457 | 8 | spread-consensus | ok (legacy) | Refuse unfinished bootstrap restarts and prevent mixed-model collection |
| e3568c086d | v1 10bb188413c4264dc3a7 | 2026-11-15T12:16 | 1/1 | 1.68 | 2.60 | unavailable | 4457 | 8 | spread-consensus | ok (legacy) | Add autocal sanity battery and baseline evidence |
| 3d41c608ab | v1 15e24f6eea1d46104f2e | 2026-11-15T12:14 | 1/1 | 1.68 | 2.60 | unavailable | 4457 | 8 | spread-consensus | ok (legacy) | Preserve measurement-model consistency and log final compensation decisions |
| 65e074796f | v1 e43f9558145a4af09863 | 2026-11-15T12:10 | 1/1 | 1.68 | 2.60 | unavailable | 4457 | 8 | spread-consensus | ok (legacy) | Guard physical home correction with independent extension evidence |
| 2fbf80cbc7 | v1 77ee44701f0c07a21cdf | 2026-11-15T12:10 | 1/1 | **1.68 ▲** | 2.60 | unavailable | **4457 ▲** | 8 | spread-consensus | ok (legacy) | Check rough geometry before equal-strain collection and preserve offset semantic |
| ae476f3339 | v1 68f0d5d484197af5d762 | 2026-11-15T11:13 | 1/1 | 1.37 | **2.79 ▲** | unavailable | **3961 ▲** | 7 | spread-consensus | ok (legacy) | Measure Hangprinter sweeps at equal strain with a per-point sensor force |
| 0d700bade6 | v1 07e1f988fb78e4ea497d | 2026-11-15T11:00 | 1/1 | 8.44 | 2.12 | unavailable | 2952 | 7 | spread-consensus | ok (legacy) | Rank Hangprinter sweeps by position information so the planner shortens D |
| aae32d13a1 | v1 1c504b5ead3aff7fdfe3 | 2026-11-15T10:50 | 1/1 | 8.28 | 4.91 | unavailable | 3092 | 7 | spread-consensus | ok (legacy) | Run a point-based anchor fit beside the ellipse fit, with optional home length o |
| 1254ef00db | v1 c3c9ebdd3c95bc584281 | 2026-11-14T23:49 | 1/1 | 8.28 | 4.91 | unavailable | 3092 | 7 | spread-consensus | ok (legacy) | Default simulated autocal to 20 cable solver iterations per catalogued scene |
| 8a00ceef1b | v1 32392b8fe03c66c48510 | 2026-11-14T21:30 | 1/1 | 10.14 | 17.31 | unavailable | 3131 | 7 | spread-consensus | ok (legacy) | Stop collection when a held motor drifts more than a full turn |
| 0cfc3a593a | v1 290cbdd78988379881c1 | 2026-11-14T21:26 | 1/1 | 10.14 | 17.31 | unavailable | 3131 | 7 | spread-consensus | ok (legacy) | Rebase browser motor commands on each bridge connection |
| 36cd39de18 | v1 273c73673913a724a185 | 2026-11-14T20:38 | 1/1 | **10.14 ▲** | 17.31 | unavailable | 3131 | 7 | spread-consensus | ok (legacy) | Fix autocal timeout due to standstill bugfix in RRF |
| 3dd66bc678 | v1 bc515003b03e376bcf20 | 2026-11-13T19:23 | 0/1 | – | – | – | – | – |  | failed (legacy) | Add worn wheel bearings and an HP4 scene with them |
| aedacd999e | v1 3856327ecd9bd8c5dd46 | 2026-11-13T15:06 | 0/1 | – | – | – | – | – |  | failed (legacy) | Verify cable stick/slip states against the solved step |
| 83de968add | v1 378350437126d0a09f19 | 2026-11-13T12:46 | 0/1 | – | – | – | – | – |  | failed (legacy) | Balance moments in CubeCorners flex compensation |
| 89690122f8 | v1 5c6b5c15cf511452f5fd | 2026-11-13T12:12 | 0/1 | – | – | – | – | – |  | failed (legacy) | CubeCorners needs 5 solver iterations by default |
| 70d35ae6dd | v1 f4eb32769c7855b8f276 | 2026-11-12T21:53 | 0/1 | – | – | – | – | – |  | failed (legacy) | Speed up Finish ASAP without changing physics results |
| 0579861185 | v1 fe8f3983b1703e3727a7 | 2026-11-12T15:15 | 0/1 | – | – | – | – | – |  | failed (legacy) | Restyle hp-sim-3d with a graphite studio look and compact controls |
| 3bfd9fefc2 | v1 5e6edafae5a4b2a0aa29 | 2026-11-12T13:51 | 0/1 | – | – | – | – | – |  | failed (legacy) | Use one HP4 substep and expose cable solver iterations |
| 6ee13986bf | v1 5048f475a5ee91473b91 | 2026-11-12T13:30 | 0/1 | – | – | – | – | – |  | failed (legacy) | Select machine-specific physics substeps from the catalogue |
| 9f4351b9b6 | v1 9ab11c1885b09a3d9bcf | 2026-11-12T12:53 | 0/1 | – | – | – | – | – |  | failed (legacy) | Preserve Hangprinter position across flex-mode changes |
| c73cdfaded | v1 d6ac5546be653049e476 | 2026-11-12T12:46 | 0/1 | – | – | – | – | – |  | failed (legacy) | Adds machine catalogue and defers research world selection |
| 3fcf618b23 | v1 95ff685ab3fc9851f262 | 2026-11-12T12:33 | 0/1 | – | – | – | – | – |  | failed (legacy) | Fix firmware flex scaling and regenerate bundled motion streams |
| 8e2df52ba5 | v1 dee44c33502704f639fe | 2026-11-12T11:22 | 0/1 | – | – | – | – | – |  | failed (legacy) | Merge branch 'quality-monitor-missed-steps-and-perf' |
| b497fbab04 | v1 cab0e24ea2a05eb749cd | 2026-11-12T10:21 | 1/1 | 9.04 | 18.33 | unavailable | 3132 | 7 | spread-consensus | ok (legacy) | Merge pull request #94 from tobbelobb/remove-experimental-hp4-pinhole-gates |
| f5d4631ef2 | v1 b81ca57c5b0143446056 | 2026-11-12T09:18 | 1/1 | **9.04 ▲** | **18.33 ▲** | unavailable | 3132 | 7 | spread-consensus | ok (legacy) | Makes stepper motors stable at any holding torque; raises all scenes to 1 Nm |
| 50e826bf77 | v1 a708ff502aa140467606 | 2026-11-11T22:29 | 1/1 | 4.08 | 5.61 | unavailable | 3425 | 7 | spread-consensus | ok (legacy) | Uses lines-per-axis flex compensation and regenerates command files |
| 67d0e82c9f | v1 8d417a9cae575d756954 | 2026-11-11T21:06 | 1/1 | 4.08 | 5.61 | unavailable | 3425 | 7 | spread-consensus | ok (legacy) | Updates print Quality Control feature |
| a136534500 | v1 abad199193daf9cba6b6 | 2026-11-11T19:58 | 1/1 | 4.08 | 5.61 | unavailable | 3425 | 7 | spread-consensus | ok (legacy) | Fixes some bugs. Let's motors yield whe we grab and drag the effector. |
| a92b6c45f0 | v1 733b0cf35bacd690de65 | 2026-11-11T15:32 | 1/1 | 4.13 | **28.40 ▲** | unavailable | 3426 | 7 | spread-consensus | ok (legacy) | Updates CableJoints with help of upstream implementation from Nvidia |
| bd779e93d2 | v1 3fe35a4b2953376b0be8 | 2026-11-11T09:32 | 1/1 | 3.84 | 13.54 | unavailable | 4504 | 8 | spread-consensus | ok (legacy) | Be more user friendly if user forgets to open gcode websocket in browser |
| 2739fb0404 | v1 ae7dd8f5a8d488696fb1 | 2026-11-11T08:38 | 1/1 | 3.84 | 13.54 | unavailable | 4504 | 8 | spread-consensus | ok (legacy) | Merge pull request #92 from tobbelobb/t3/test-suite-weeding |
| 678f765911 | v1 f5ddc118844fbf4fdfcf | 2026-11-06T21:28 | 1/1 | 3.84 | 13.54 | unavailable | 4504 | 8 | spread-consensus | ok (legacy) | Fix projected encoder data selection and preserve autocal research |
| 1eaf01c1b0 | v1 e802b1bc249f7f8f8e1c | 2026-11-06T11:11 | 1/1 | 3.84 | 13.54 | unavailable | 4504 | 8 | spread-consensus | ok (legacy) | Updates node version. |
| 087cdd180a | v1 f0edb53a6d407466fd1e | 2026-11-05T22:16 | 1/1 | 3.84 | 13.54 | unavailable | 4504 | 8 | spread-consensus | ok (legacy) | Merge branch 'research/bounded-research-assignment-ca60a579' into research/autoc |
| fbd2c74427 | v1 b25a2755197f8db7452b | 2026-11-05T17:59 | 1/1 | 3.84 | 13.54 | unavailable | 4504 | 8 | spread-consensus | ok (legacy) | Make cloud research sequential and recording failures non-fatal |
| 49c907a55e | v1 203c41279914d4326b5b | 2026-11-04T18:25 | 1/1 | 3.84 | 13.54 | unavailable | 4504 | 8 | spread-consensus | ok (legacy) | Merge pull request #86 from tobbelobb/codex/autocal-reliability-fixes |
| e8b520199b | v1 784bc82e2c13e9279ce6 | 2026-11-04T17:58 | 1/1 | 3.84 | 13.54 | unavailable | 4504 | 8 | spread-consensus | ok (legacy) | Audits research program usefulness |

## hangprinter_4

| Commit | Fingerprint | Date | OK / runs | Accuracy | Precision | Converged | Total | Sweeps | Stop | Status | Subject |
|---|---|---|---:|---:|---:|---:|---:|---:|---|---|---|
| 34d659c3f5 | v2 e7d5045faae35c2d2940 | 2026-12-30T17:51 | 1/1 | 1.28 | 0.95 | 963 | 973 | 7 | joint-validation | ok | Merge pull request #315 from tobbelobb/t3/hp5-stress-homing |
| eb7407d043 | v2 3981a87a0f1d124a747c | 2026-12-29T19:13 | 1/1 | 1.28 | 0.95 | 963 | 973 | 7 | joint-validation | ok | Merge pull request #313 from tobbelobb/t3/perfect-tracking-calibration-investiga |
| 976891a69a | v2 947f0a1b73783f00b44e | 2026-12-28T10:52 | 1/1 | 1.25 | 1.10 | 964 | 973 | 7 | joint-validation | ok | Merge pull request #311 from tobbelobb/t3/calibration-to-print |
| a52211216e | v2 903dab868c94fea3d309 | 2026-12-27T15:41 | 1/1 | 1.25 | 1.10 | 964 | 973 | 7 | joint-validation | ok | Merge pull request #310 from tobbelobb/t3/physics-gap-ranking |
| 6a33693c9a | v2 903dab868c94fea3d309 | 2026-12-27T15:40 | 1/1 | 1.25 | 1.10 | 964 | 973 | 7 | joint-validation | ok | Merge pull request #309 from tobbelobb/t3/collector-stop-and-gap-ranking |
| e0f08a5c11 | v2 f0d97c9c7829e46501d9 | 2026-12-27T12:10 | 1/1 | 1.25 | 1.10 | 964 | 973 | 7 | joint-validation | ok | Merge pull request #308 from tobbelobb/t3/autocal-shared-range-model |
| 2965e8cca9 | v2 65f0b4a3f6b35e956776 | 2026-12-27T10:50 | 1/1 | 1.25 | 1.10 | 964 | 973 | 7 | joint-validation | ok | Merge pull request #306 from tobbelobb/t3/rrf-motion-memory |
| 0531261ed1 | v2 9d154497f3796945f935 | 2026-12-27T07:51 | 1/1 | 1.25 | 1.10 | 964 | 973 | 7 | joint-validation | ok | Merge PR #304 into landing/pr-295-307 |
| bcda08e79e | v2 94927cc260470ffc2859 | 2026-12-27T07:15 | 1/1 | 1.25 | 1.10 | 964 | 973 | 7 | joint-validation | ok | Merge pull request #298 from tobbelobb/t3/autocal-probe-modules |
| c160b7a149 | v2 8cae90a7fb62f1a6541d | 2026-12-27T07:14 | 1/1 | 1.25 | 1.10 | 964 | 973 | 7 | joint-validation | ok | Merge pull request #297 from tobbelobb/t3/simulator-physics-modules |
| dd5742196a | v2 2e67d11168b839d2f9e0 | 2026-12-27T07:14 | 1/1 | 1.25 | 1.10 | 964 | 973 | 7 | joint-validation | ok | Merge pull request #296 from tobbelobb/t3/portable-kinematics |
| 4b20892361 | v2 10a2f4fb783cf42de762 | 2026-12-26T13:52 | 1/1 | 1.25 | 1.10 | 964 | 973 | 7 | joint-validation | ok | Merge pull request #294 from tobbelobb/t3/cross-boundary-invariants |
| 01ee9ab22f | v2 662cce53596c78b496cd | 2026-12-26T09:03 | 1/1 | 0.77 | 0.52 | 986 | 996 | 7 | joint-validation | ok | Keep both clay printing downloads available on Pages from the pinned release |
| 914cd565b6 | v2 662cce53596c78b496cd | 2026-12-26T08:59 | 1/1 | 0.77 | 0.52 | 986 | 996 | 7 | joint-validation | ok | Publish the tested simulator and physics dashboard directly to Pages with compre |
| bca131c3f1 | v2 662cce53596c78b496cd | 2026-12-25T23:18 | 1/1 | 0.77 | 0.52 | 986 | 996 | 7 | joint-validation | ok | Verify slim checkout assets and builds, preserve physics history and test the st |
| 2d8e274107 | v2 662cce53596c78b496cd | 2026-12-25T22:31 | 1/1 | 0.77 | 0.52 | 986 | 996 | 7 | joint-validation | ok | Slim repo, generate physics map, and add fast T0 semantic invariants |
| 299282320e | v2 662cce53596c78b496cd | 2026-12-25T09:01 | 1/1 | 0.77 | 0.52 | 986 | 996 | 7 | joint-validation | ok | Merge pull request #292 from tobbelobb/t3/calibrated-copacabana-headline |
| 8de729141b | v2 662cce53596c78b496cd | 2026-12-24T22:37 | 1/1 | 0.77 | 0.52 | 986 | 996 | 7 | joint-validation | ok | Merge pull request #291 from tobbelobb/t3/bake-scene-lifts-into-usda |
| c1a3ab2913 | v2 d212b850c6a4543d70d4 | 2026-12-24T20:37 | 1/1 | 0.82 | 1.88 | 988 | 998 | 7 | joint-validation | ok | Merge pull request #290 from tobbelobb/t3/slideprinter-rest-on-bed |
| cbde4809b6 | v2 6341367fc56871811036 | 2026-12-24T14:30 | 1/1 | 0.82 | 1.88 | 988 | 998 | 7 | joint-validation | ok | Merge pull request #279 from tobbelobb/t3/compile-gcode-default-machine |
| cb44447cdc | v2 6341367fc56871811036 | 2026-12-24T14:25 | 1/1 | 0.82 | 1.88 | 988 | 998 | 7 | joint-validation | ok | Merge pull request #284 from tobbelobb/t3/realistic-odrive-servos |
| c256099b60 | v2 e7a90e129e55ac128171 | 2026-12-24T14:24 | 1/1 | 0.84 | 1.54 | 1000 | 1010 | 7 | joint-validation | ok | Merge pull request #283 from tobbelobb/t3/realistic-stepper-odrive-motors |
| f035dfe210 | v2 3c24fb0a2cc713c4ea4c | 2026-12-24T14:23 | 1/1 | 0.84 | 1.54 | 1000 | 1010 | 7 | joint-validation | ok | Merge pull request #281 from tobbelobb/t3/interpolate-spool-motor-target |
| a6facde361 | v2 ed5a87b3e55b2e7b6be8 | 2026-12-24T14:23 | 1/1 | 0.84 | 1.54 | 1000 | 1010 | 7 | joint-validation | ok | Merge pull request #282 from tobbelobb/t3/fix-homing-buildup-exact-root |
| ac74dae6cc | v2 02351edfa267b3fe2b2c | 2026-12-23T10:48 | 1/1 | 0.84 | 1.54 | 1000 | 1010 | 7 | joint-validation | ok | Merge pull request #274 from tobbelobb/t3/line-bed-short-rule |
| a2f0691a2d | v2 ecf67f9c186798e2083c | 2026-12-23T10:29 | 1/1 | 0.84 | 1.54 | 1000 | 1010 | 7 | joint-validation | ok | Merge pull request #271 from tobbelobb/t3/line-collision-bed-reach |
| fb4be8425d | v2 287d21f4d38d7f2f6760 | 2026-12-23T10:28 | 1/1 | 0.84 | 1.54 | 1000 | 1010 | 7 | joint-validation | ok | Merge pull request #270 from tobbelobb/t3/line-collision-prints-solver |
| 5302fed099 | v2 e8194a6efea987534647 | 2026-12-23T10:27 | 1/1 | 0.84 | 1.54 | 1000 | 1010 | 7 | joint-validation | ok | Merge pull request #273 from tobbelobb/t3/fewer-trip-wires |
| 0e96e5b4d7 | v2 e8194a6efea987534647 | 2026-12-23T10:20 | 1/1 | 0.84 | 1.54 | 1000 | 1010 | 7 | joint-validation | ok | Merge pull request #268 from tobbelobb/t3/line-collision-prints-visual |
| 4fcd25ed79 | v2 927aa7f4a89f0e54870e | 2026-12-23T10:18 | 1/1 | 0.84 | 1.54 | 1000 | 1010 | 7 | joint-validation | ok | Merge pull request #267 from tobbelobb/t3/line-collision-solver-visuals |
| 2e3f257419 | v2 4533316c3114cd987cdb | 2026-12-23T10:04 | 1/1 | 0.84 | 1.54 | 1000 | 1010 | 7 | joint-validation | ok | Merge pull request #272 from tobbelobb/ci/parallel-homing |
| ddc085bce8 | v2 4533316c3114cd987cdb | 2026-12-23T09:13 | 1/1 | 0.84 | 1.54 | 1000 | 1010 | 7 | joint-validation | ok | Merge pull request #266 from tobbelobb/perf/realistic-lines |
| 0c3cd7a883 | v2 31fe2857cf361caf7aab | 2026-12-22T21:38 | 1/1 | 0.84 | 1.54 | 1000 | 1010 | 7 | joint-validation | ok | Merge pull request #262 from tobbelobb/feat/strain-storage-tuning |
| b193ccd198 | v2 d9af7e95e087c45a804b | 2026-12-22T19:04 | 1/1 | 0.84 | 1.54 | 1000 | 1010 | 7 | joint-validation | ok | Merge pull request #260 from tobbelobb/chore/silence-coderabbit |
| e6230e1fa1 | v2 d9af7e95e087c45a804b | 2026-12-22T19:02 | 1/1 | 0.84 | 1.54 | 1000 | 1010 | 7 | joint-validation | ok | Merge pull request #259 from tobbelobb/fix/footguns |
| 2dc52674c0 | v2 267062695bb45b50e120 | 2026-12-22T18:09 | 1/1 | 0.84 | 1.54 | 1000 | 1010 | 7 | joint-validation | ok | Merge pull request #257 from tobbelobb/feat/g28-torque-homing |
| 373fdc583e | v2 eb57f9e91bd1511ac2f2 | 2026-12-22T14:40 | 1/1 | 0.84 | 1.54 | 1000 | 1010 | 7 | joint-validation | ok | Merge pull request #256 from tobbelobb/feat/skipped-step-voice |
| 9190bb8122 | v2 eb57f9e91bd1511ac2f2 | 2026-12-22T14:40 | 1/1 | 0.84 | 1.54 | 1000 | 1010 | 7 | joint-validation | ok | Merge pull request #255 from tobbelobb/fix/startup-line-tension |
| 33a8c33cd3 | v2 f0243696ea2eeeeca60c | 2026-12-22T13:55 | 1/1 | 0.84 | 1.54 | 1000 | 1010 | 7 | joint-validation | ok | Merge pull request #254 from tobbelobb/fix/hp4-junction-speed |
| 167983ec1a | v2 eb8502502e0e71f513b2 | 2026-12-22T13:27 | 1/1 | 0.84 | 1.54 | 1000 | 1010 | 7 | joint-validation | ok | Merge pull request #252 from tobbelobb/ci/left-shift-tests |
| 69214017e7 | v2 fa957e16e94ac797702f | 2026-12-22T11:34 | 1/1 | 0.84 | 1.54 | 1000 | 1010 | 7 | joint-validation | ok | Merge pull request #249 from tobbelobb/ci/fast-static-analysis |
| b6ce72ec86 | v2 2ec88717d59d65ea0306 | 2026-12-22T11:33 | 1/1 | 0.84 | 1.54 | 1000 | 1010 | 7 | joint-validation | ok | Merge pull request #250 from tobbelobb/fix/rrf-disconnect-crash |
| 3cddb543dd | v2 0990da81927e206db9bd | 2026-12-22T11:27 | 1/1 | 0.84 | 1.54 | 1000 | 1010 | 7 | joint-validation | ok | Merge pull request #248 from tobbelobb/fix/rrf-host-and-compile-minor |
| 78cbf68ec0 | v2 177231ac1796366232d7 | 2026-12-22T11:15 | 1/1 | 0.84 | 1.54 | 1000 | 1010 | 7 | joint-validation | ok | Merge pull request #247 from tobbelobb/fix/contact-and-app-minor |
| 494e981242 | v2 a9bc4a612cf2bf6ace46 | 2026-12-22T11:03 | 1/1 | 0.97 | 1.43 | 998 | 1008 | 7 | joint-validation | ok | Merge pull request #246 from tobbelobb/fix/firmware-playback-gaps |
| 32fec61cbf | v2 e08d0e20e6411cef3ae8 | 2026-12-22T10:54 | 1/1 | 0.97 | 1.43 | 998 | 1008 | 7 | joint-validation | ok | Merge pull request #245 from tobbelobb/fix/autocal-apply-safeguards |
| ef5e632713 | v2 688d56e002b9e44ee1d8 | 2026-12-22T10:54 | 1/1 | 0.97 | 1.43 | 998 | 1008 | 7 | joint-validation | ok | Merge pull request #244 from tobbelobb/fix/app-asap-replay-trace |
| 1e72da72bf | v2 688d56e002b9e44ee1d8 | 2026-12-22T10:54 | 1/1 | 0.97 | 1.43 | 998 | 1008 | 7 | joint-validation | ok | Merge pull request #243 from tobbelobb/fix/klipper-idle-wrap |
| 2a733420d4 | v2 aaa61c5cd0f628d0032f | 2026-12-22T10:53 | 1/1 | 0.97 | 1.43 | 998 | 1008 | 7 | joint-validation | ok | Merge pull request #242 from tobbelobb/fix/rrf-live-long-moves |
| e9d70a725e | v2 ca45777b8a18e85cc094 | 2026-12-22T10:53 | 1/1 | 0.97 | 1.43 | 998 | 1008 | 7 | joint-validation | ok | Merge pull request #241 from tobbelobb/fix/layered-spool-drift |
| 30f348f677 | v2 d0b9ec67d7c650cf7e8c | 2026-12-22T10:38 | 1/1 | 0.97 | 1.43 | 998 | 1008 | 7 | joint-validation | ok | Adds config for the auto gemini code assist thing. Don't review by default... |
| 417356c6ce | v2 d0b9ec67d7c650cf7e8c | 2026-12-22T10:32 | 1/1 | 0.97 | 1.43 | 998 | 1008 | 7 | joint-validation | ok | Adds .coderabbit.yaml |
| 120416e4c9 | v2 d0b9ec67d7c650cf7e8c | 2026-12-22T10:30 | 1/1 | 0.97 | 1.43 | 998 | 1008 | 7 | joint-validation | ok | Merge pull request #240 from tobbelobb/investigate/hp3-d-recovery |
| 2817abe508 | v2 e41fc84a571fefeb2fc6 | 2026-12-22T09:56 | 1/1 | 0.97 | 1.43 | 998 | 1008 | 7 | joint-validation | ok | Merge pull request #239 from tobbelobb/fix/hp3-print-side-contact |
| 65b18a3662 | v2 fbbb64f6a9be3d36cc5f | 2026-12-21T15:38 | 1/1 | 0.97 | 1.43 | 998 | 1008 | 7 | joint-validation | ok | Check bed clearance and cable geometry across all print installations |
| f3790c093d | v2 0f3d4134fbf86e2c9c73 | 2026-12-21T15:02 | 1/1 | 0.97 | 1.43 | 998 | 1008 | 7 | joint-validation | ok | Merge pull request #238 from tobbelobb/hangprinter-org-realistic-default |
| 80b51deeb4 | v2 0f3d4134fbf86e2c9c73 | 2026-12-21T14:54 | 1/1 | 0.97 | 1.43 | 998 | 1008 | 7 | joint-validation | ok | Merge pull request #237 from tobbelobb/t3/fix-unreviewed-main-commits |
| 1704980e60 | v2 562dbf46c7847ba38c87 | 2026-12-21T13:45 | 1/1 | 0.97 | 1.43 | 998 | 1008 | 7 | joint-validation | ok | Mount folded bearing holders and ceramic guides in the rigid frame to prevent fl |
| f3650962ae | v2 77dd023c4aef8144bc5a | 2026-12-17T21:21 | 1/1 | 0.97 | 1.43 | 998 | 1008 | 7 | joint-validation | ok | Unify Hangprinter pages, start the intro on request and pause the embedded simul |
| 774f98d38a | v2 8d4bcc675470052800b2 | 2026-12-17T19:07 | 1/1 | 0.97 | 1.43 | 998 | 1008 | 7 | joint-validation | ok | Show Finish ASAP progress and let users cancel or reset multi-machine prints |
| 916bbcac12 | v2 e55aa01adc3c096d0214 | 2026-12-15T22:53 | 1/1 | 0.97 | 1.43 | 998 | 1008 | 7 | joint-validation | ok | Merge pull request #235 from tobbelobb/perf/feedback-latency |
| 4b7fba2ed2 | v2 e55aa01adc3c096d0214 | 2026-12-15T21:47 | 1/1 | 0.97 | 1.43 | 998 | 1008 | 7 | joint-validation | ok | Merge pull request #230 from tobbelobb/perf/share-autocal-verification |
| 4ae6ac7c98 | v2 e55aa01adc3c096d0214 | 2026-12-15T21:45 | 1/1 | 0.97 | 1.43 | 998 | 1008 | 7 | joint-validation | ok | Merge pull request #229 from tobbelobb/perf/empirical-verification-pillar1 |
| ae6b00229e | v2 598a5ca3c21a5537823d | 2026-12-15T21:35 | 1/1 | 0.83 | 0.86 | 1000 | 1010 | 7 | joint-validation | ok | Merge pull request #234 from tobbelobb/perf/ci-compiler-cache |
| 893e30203b | v2 598a5ca3c21a5537823d | 2026-12-15T21:33 | 1/1 | 0.83 | 0.86 | 1000 | 1010 | 7 | joint-validation | ok | Merge pull request #232 from tobbelobb/perf/verification-evidence |
| 69bf71b784 | v2 598a5ca3c21a5537823d | 2026-12-15T21:29 | 1/1 | 0.83 | 0.86 | 1000 | 1010 | 7 | joint-validation | ok | Merge pull request #233 from tobbelobb/perf/share-batch-builds |
| 18c73761cf | v2 fcdb50f6bcbe502a3403 | 2026-12-15T21:06 | 1/1 | 0.83 | 0.86 | 1000 | 1010 | 7 | joint-validation | ok | Merge pull request #231 from tobbelobb/perf/recorded-fit-cost |
| 3e1d633867 | v2 dfdb01ae12d505bcde75 | 2026-12-15T17:09 | 1/1 | 0.83 | 0.86 | 1000 | 1010 | 7 | joint-validation | ok | Merge pull request #225 from tobbelobb/consolidate/retire-ellipsoid-and-legacy-t |
| a41186c6b0 | v2 4bb072bb0993d981c81c | 2026-12-15T16:55 | 1/1 | 0.83 | 0.86 | 1000 | 1010 | 7 | joint-validation | ok | Merge pull request #224 from tobbelobb/consolidate/slideprinter-in-joint-closure |
| 5bbc0e3c9b | v2 77dc65d2f8c228490f5a | 2026-12-15T16:36 | 1/1 | 0.83 | 0.86 | 1000 | 1010 | 7 | joint-validation | ok | Merge pull request #227 from tobbelobb/simplify/rrf-host-stubs-and-shims |
| f49b13cc1d | v2 d4ee04afcc97775d0a9f | 2026-12-15T12:43 | 1/1 | 0.83 | 0.86 | 1000 | 1010 | 7 | joint-validation | ok | Merge pull request #220 from tobbelobb/simplify/integrations-shared-layers |
| 01de6fefb1 | v2 5699bf6cc7df79b551d8 | 2026-12-15T12:36 | 1/1 | 0.83 | 0.86 | 1000 | 1010 | 7 | joint-validation | ok | Merge pull request #222 from tobbelobb/simplify/autocal-control-js |
| 24391e1e6d | v2 34ed95134e6aa65110a0 | 2026-12-15T12:30 | 1/1 | 0.83 | 0.86 | 1000 | 1010 | 7 | joint-validation | ok | Merge pull request #221 from tobbelobb/simplify/research-python-and-dashboard |
| d42dd07dc8 | v2 34ed95134e6aa65110a0 | 2026-12-15T12:26 | 1/1 | 0.83 | 0.86 | 1000 | 1010 | 7 | joint-validation | ok | Merge pull request #213 from tobbelobb/simplify/klipper-unified-playback |
| f9ad17f1b4 | v2 4030422428d44d33c82f | 2026-12-15T12:22 | 1/1 | 0.83 | 0.86 | 1000 | 1010 | 7 | joint-validation | ok | Merge pull request #217 from tobbelobb/simplify/hp-sim-3d-app-and-scene-loader |
| bb6898003a | v2 9f3326a8d80364158b8a | 2026-12-15T12:16 | 1/1 | 0.83 | 0.86 | 1000 | 1010 | 7 | joint-validation | ok | Merge pull request #216 from tobbelobb/simplify/scripts-python-and-rrf-host-dead |
| 69a56b3201 | v2 68dafaca1a09f5366175 | 2026-12-15T11:59 | 1/1 | 0.83 | 0.86 | 1000 | 1010 | 7 | joint-validation | ok | Merge pull request #214 from tobbelobb/simplify/src-js-dead-physics-and-render |
| 38b7c3709b | v2 bdd12fd751c3d94619c2 | 2026-12-14T21:53 | 1/1 | 0.83 | 0.86 | 1000 | 1010 | 7 | joint-validation | ok | Merge pull request #212 from tobbelobb/audit/agent-instructions-and-guards |
| 05df543e35 | v2 bde73f7e58e92dd86cdb | 2026-12-14T16:24 | 1/1 | 0.83 | 0.86 | 1000 | 1010 | 7 | joint-validation | ok | Merge pull request #211 from tobbelobb/codex/spool-default-gates |
| 35d7d9945d | v2 241b1429f1ca28b651d5 | 2026-12-14T09:46 | 1/1 | 1.31 | 0.71 | 996 | 1006 | 7 | joint-validation | ok | Merge pull request #210 from tobbelobb/autocal/halve-joint-calibration-time |
| 46c711ccc6 | v2 99f1f7b1cb3ebc692e87 | 2026-12-13T23:17 | 1/1 | 0.74 | 0.50 | 2298 | 2328 | 8 | joint-validation | ok | Merge pull request #209 from tobbelobb/autocal/machine-time |
| afb32c6951 | v2 458f85da4c90ad00b8fa | 2026-12-13T18:20 | 1/1 | 0.60 | 0.76 | 2436 | 2468 | 8 | joint-validation | ok | Merge pull request #208 from tobbelobb/autocal/joint-consolidation |
| 75f4ee368d | v2 4d1667e443168742d9af | 2026-12-13T17:14 | 1/1 | 0.60 | 0.76 | 2436 | 2468 | 8 | joint-validation | ok | Merge pull request #207 from tobbelobb/autocal/joint-default |
| 5479a4c401 | v2 d12a81aa2eff2d17412f | 2026-12-13T02:17 | 1/1 | 0.72 | 1.01 | 2527 | 3106 | 6 | stable-estimate | ok | Merge pull request #206 from tobbelobb/autocal/joint-load-history |
| 8f8a40722b | v2 b64943b8eb716611ad64 | 2026-12-13T00:34 | 1/1 | 0.72 | 1.01 | 2527 | 3106 | 6 | stable-estimate | ok | Merge pull request #205 from tobbelobb/autocal/sparse-joint-calibration |
| 20ad2c0c52 | v2 86fafcde29e0f9ce854a | 2026-12-12T15:29 | 1/1 | 0.72 | 1.01 | 2527 | 3106 | 6 | stable-estimate | ok | Merge pull request #204 from tobbelobb/research/sim-failure-hunt |
| 3449333f56 | v2 0d74c6afb198253b895c | 2026-12-11T21:34 | 1/1 | 0.72 | 1.01 | 2527 | 3106 | 6 | stable-estimate | ok | Merge pull request #203 from tobbelobb/autocal/hardware-observations |
| 5a1f01b181 | v2 2c4e37a4cc11f5ce8a2b | 2026-12-11T17:54 | 1/1 | 0.66 | 1.04 | 2610 | 3578 | 7 | stable-estimate | ok | Merge pull request #202 from tobbelobb/autocal/sweep-reliability |
| 12f6364be9 | v2 59be3832dcc7c84e701c | 2026-12-11T11:26 | 1/1 | 1.34 | 0.85 | 2610 | 3579 | 7 | stable-estimate | ok | Merge pull request #200 from tobbelobb/physics/hp3-autocal-regression |
| df232dd183 | v2 59be3832dcc7c84e701c | 2026-12-11T11:25 | 1/1 | 1.34 | 0.85 | 2610 | 3579 | 7 | stable-estimate | ok | Restricts research-program skill activation to explicit user driven invocations. |
| 3a48e2d43f | v2 59be3832dcc7c84e701c | 2026-12-11T11:13 | 1/1 | 1.34 | 0.85 | 2610 | 3579 | 7 | stable-estimate | ok | Merge pull request #199 from tobbelobb/refactor/named-packed-layout |
| d47d3d087a | v2 747ffe90dc0b5d018a91 | 2026-12-11T10:36 | 1/1 | 1.34 | 0.85 | 2610 | 3579 | 7 | stable-estimate | ok | Merge pull request #197 from tobbelobb/docs/post-unified-solver-staleness |
| 08803f127a | v2 c30de7fe61616721766c | 2026-12-11T10:30 | 1/1 | 1.34 | 0.85 | 2610 | 3579 | 7 | stable-estimate | ok | Merge pull request #198 from tobbelobb/tooling/reliable-research-workflows |
| d60e4cdb61 | v2 0301578ffdc5c3b60b10 | 2026-12-10T23:18 | 1/1 | 1.34 | 0.85 | 2610 | 3579 | 7 | stable-estimate | ok | Updates .gitignore |
| a6d10e8324 | v2 0301578ffdc5c3b60b10 | 2026-12-10T23:10 | 1/1 | **1.34 ▲** | 0.85 | 2610 | **3579 ▲** | 7 | stable-estimate | ok | Merge pull request #196 from tobbelobb/physics/unified-cable-solver |
| 2f337256aa | v2 850186c85297fb5d0c91 | 2026-12-10T18:45 | 1/1 | 0.44 | 1.04 | 2560 | 3156 | 6 | stable-estimate | ok | Merge pull request #194 from tobbelobb/physics/coupled-cable-solve |
| fceed731f9 | v2 fcb6260a83c9244d3b02 | 2026-12-10T13:07 | 1/1 | 0.44 | 1.04 | 2560 | 3156 | 6 | stable-estimate | ok | Merge pull request #193 from tobbelobb/autocal/stiffness-acceptance |
| 805c7c760f | v2 e30c4a94f88fb9e2fd04 | 2026-12-10T12:26 | 1/1 | 0.44 | 1.04 | 2560 | 3156 | 6 | stable-estimate | ok | Merge pull request #192 from tobbelobb/autocal/shared-range-physics |
| 42bd07f7ab | v2 130488d8f7ece1dbc66f | 2026-12-10T11:40 | 1/1 | 0.44 | **1.04 ▲** | 2560 | 3156 | 6 | stable-estimate | ok | Merge pull request #190 from tobbelobb/physics/a16-scene-initialization |
| ce2e08d486 | v2 6fe7354849d3bc083626 | 2026-12-10T09:42 | 1/1 | 0.82 | 0.64 | 2629 | 3556 | 7 | stable-estimate | ok | Merge pull request #189 from tobbelobb/physics/b1-matched-contact |
| 36dd731c5c | v2 0601f8f787e57f4d6dde | 2026-12-10T08:47 | 1/1 | 0.82 | 0.64 | 2629 | 3556 | 7 | stable-estimate | ok | Merge pull request #187 from tobbelobb/physics/s5s6-material-payout |
| 3230f66195 | v2 7a74a2ab668c3c8101ce | 2026-12-09T16:24 | 1/1 | 0.82 | 0.64 | 2629 | 3556 | 7 | stable-estimate | ok | Merge pull request #185 from tobbelobb/physics/m8x3-simulator-proximal-readings |
| b42c89999d | v2 9a090b550915e582a827 | 2026-12-09T10:37 | 1/1 | 0.58 | 0.62 | 2630 | 3556 | 7 | stable-estimate | ok | Merge pull request #179 from tobbelobb/physics/a3-force-station |
| 6938261567 | v2 58aab1ec27b6458facff | 2026-12-08T22:07 | 1/1 | 0.58 | 0.62 | 2630 | 3556 | 7 | stable-estimate | ok | Increases Claude compaction limit from 200k to 400k |
| 8b01dd5667 | v2 58aab1ec27b6458facff | 2026-12-08T22:05 | 1/1 | 0.58 | 0.62 | 2630 | 3556 | 7 | stable-estimate | ok | Update RRF and klipper submodule pointers to merged L1/L3/S4 tips |
| d12873c575 | v2 449e65633a93ee84444c | 2026-12-08T22:04 | 1/1 | 0.58 | 0.62 | 2630 | 3556 | 7 | stable-estimate | ok | Merge pull request #176 from tobbelobb/physics/l1-l3-s4-decoupling |
| 470ead23f7 | v2 77bc5234ba086f9d9b43 | 2026-12-08T15:26 | 1/1 | 0.66 | 0.65 | 2630 | 3216 | 6 | stable-estimate | ok | Merge pull request #174 from tobbelobb/physics/publish-dashboard-redirect |
| f4f39d1852 | v2 77bc5234ba086f9d9b43 | 2026-12-08T14:58 | 1/1 | 0.66 | 0.65 | 2630 | 3216 | 6 | stable-estimate | ok | Merge pull request #173 from tobbelobb/physics/dashboard-backfill |
| 49f5d048c7 | v2 77bc5234ba086f9d9b43 | 2026-12-08T14:17 | 1/1 | 0.66 | 0.65 | 2630 | 3216 | 6 | stable-estimate | ok | Merge pull request #172 from tobbelobb/physics/progress-dashboard |
| db4f74258e | v2 77bc5234ba086f9d9b43 | 2026-12-08T00:43 | 1/1 | 0.66 | 0.65 | 2630 | 3216 | 6 | stable-estimate | ok | Merge pull request #171 from tobbelobb/physics/s5-s6-winding-history |
| 092831d9d6 | v2 f9dc0d0fee6a18b84ee8 | 2026-12-06T11:31 | 1/1 | 0.66 | 0.65 | 2630 | 3216 | 6 | stable-estimate | ok | Merge pull request #168 from tobbelobb/physics/b1-numerical-contract |
| a691c7f12e | v2 d19b8c629ddd7752355b | 2026-12-06T11:01 | 1/1 | 0.66 | 0.65 | 2630 | 3216 | 6 | stable-estimate | ok | Merge pull request #169 from tobbelobb/maintenance/rrf-upstream-pins |
| c71ff0b7cf | v2 a0c20dd1c550fa89bc54 | 2026-12-06T01:50 | 1/1 | 0.66 | 0.65 | 2630 | 3216 | 6 | stable-estimate | ok | Merge pull request #167 from tobbelobb/physics/b1-sheave-transmission |
| c433ef5674 | v2 2562fd6d74d03d4f0084 | 2026-12-05T14:22 | 1/1 | 0.66 | 0.65 | 2630 | 3216 | 6 | stable-estimate | ok | Merge pull request #166 from tobbelobb/physics/force-observation-contract |
| 5a22b7c199 | v2 f449fc29185f6d702ac5 | 2026-12-04T15:47 | 1/1 | 0.66 | 0.65 | 2630 | 3216 | 6 | stable-estimate | ok | Merge pull request #164 from tobbelobb/physics/completion-dashboard |
| ac38ea2432 | v2 f449fc29185f6d702ac5 | 2026-12-04T11:40 | 1/1 | 0.66 | 0.65 | 2630 | 3216 | 6 | stable-estimate | ok | Merge pull request #158 from tobbelobb/cdpr/shared-kinematics-contract |
| bd4861260e | v2 f449fc29185f6d702ac5 | 2026-12-04T10:39 | 1/1 | 0.66 | 0.65 | 2630 | 3216 | 6 | stable-estimate | ok | Merge pull request #157 from tobbelobb/fix/rrf-host-file-completion |
| 9d64034fda | v2 e44f198eed7ac18bcb54 | 2026-12-03T21:56 | 1/1 | 0.66 | 0.65 | 2630 | 3216 | 6 | stable-estimate | ok | Merge pull request #155 from tobbelobb/cdpr/line-transforms |
| 65634fb572 | v2 27d9a338eea65e9d4b64 | 2026-12-03T19:29 | 1/1 | 0.66 | 0.65 | 2630 | 3216 | 6 | stable-estimate | ok | Merge pull request #153 from tobbelobb/physics/darus4614-circular-path |
| d2837111e1 | v2 27d9a338eea65e9d4b64 | 2026-12-03T18:39 | 1/1 | 0.66 | 0.65 | 2630 | 3216 | 6 | stable-estimate | ok | Merge pull request #154 from tobbelobb/docs/research-mcp-discovery |
| aeb9326099 | v2 27d9a338eea65e9d4b64 | 2026-12-03T18:02 | 1/1 | 0.66 | 0.65 | 2630 | 3216 | 6 | stable-estimate | ok | Merge pull request #152 from tobbelobb/t3/native-physics-generation-gc |
| d0e7d41004 | v2 0be66376a441f7cb0432 | 2026-12-03T16:47 | 1/1 | 0.66 | 0.65 | 2630 | 3216 | 6 | stable-estimate | ok | Merge pull request #151 from tobbelobb/t3/shift-left-autocal-ci |
| e99b0a154f | v2 f9d653745d620442b74d | 2026-12-03T13:20 | 1/1 | 0.66 | 0.65 | 2630 | 3216 | 6 | stable-estimate | ok | Merge pull request #149 from tobbelobb/physics/top-three-asymmetries |
| 38a1254ec8 | v2 ca44d83a567c12706e23 | 2026-12-02T20:52 | 1/1 | 1.05 | 0.61 | 2640 | 3224 | 6 | stable-estimate | ok | Adds research md files ownership plan to OSSIFICATION.md |
| 62d5dadc8b | v2 ca44d83a567c12706e23 | 2026-12-02T20:48 | 1/1 | 1.05 | 0.61 | 2640 | 3224 | 6 | stable-estimate | ok | Some cleanup |
| e5fdb878f9 | v2 a834e90e5146817e5875 | 2026-12-02T08:31 | 1/1 | 1.05 | 0.61 | 2640 | 3224 | 6 | stable-estimate | ok | hangprinter.org/resources: hp-sim -> hp-sim5 |
| 1bb6fcc469 | v2 a834e90e5146817e5875 | 2026-12-02T08:30 | 1/1 | 1.05 | 0.61 | 2640 | 3224 | 6 | stable-estimate | ok | Merge pull request #145 from tobbelobb/t3/explicit-stream-origin |
| ba8da22b6e | v2 876e69b43f0e3edea9a4 | 2026-12-02T07:03 | 1/1 | 1.05 | 0.61 | 2640 | 3224 | 6 | stable-estimate | ok | Merge pull request #146 from tobbelobb/autocal/timeseries-compliance-sysid |
| 035ae5c91c | v2 cbe3b7265f731dc41fbf | 2026-12-01T09:11 | 1/1 | 1.05 | 0.73 | 2690 | 3309 | 6 | stable-estimate | ok | Merge pull request #144 from tobbelobb/autocal/compliance-feedback |
| a935e89fe7 | v2 cbe3b7265f731dc41fbf | 2026-12-01T09:08 | 1/1 | 1.05 | 0.73 | 2690 | 3309 | 6 | stable-estimate | ok | Merge pull request #143 from tobbelobb/autocal/compliance-feedback |
| 262171dfab | v2 958cb863e48c3d9aa02b | 2026-11-30T19:52 | 1/1 | 1.05 | 0.73 | 2690 | 3309 | 6 | stable-estimate | ok | Merge pull request #142 from tobbelobb/fix/hp5-profiled-bootstrap |
| 723b0646e6 | v2 d55e255f011e93e6b17e | 2026-11-20T11:17 | 1/1 | 0.55 | 1.10 | 4233 | 4896 | 7 | stable-estimate | ok | Merge pull request #120 from tobbelobb/t3/autocal-logging-format |
| 923c2baaa0 | v2 227e1c2863552581b659 | 2026-11-19T14:17 | 1/1 | 0.55 | 1.10 | 4233 | 4896 | 7 | stable-estimate | ok | Replaces ellipse fit with point fit |
| 73a826d1c6 | v2 d3c297a6acca1c763837 | 2026-11-18T23:25 | 1/1 | 0.71 | 1.15 | 4233 | 5579 | 9 | stable-estimate | ok | Publish illustrated HP4 autocalibration hardware research note |
| cc13e84df0 | v2 d3c297a6acca1c763837 | 2026-11-18T23:19 | 1/1 | 0.70 | 1.12 | 4232 | 5572 | 9 | stable-estimate | ok | Merge pull request #118 from tobbelobb/t3/fix-native-recording-scene-content |
| e0b0999401 | v2 d3c297a6acca1c763837 | 2026-11-18T23:19 | 1/1 | 0.71 | 1.15 | 4233 | 5579 | 9 | stable-estimate | ok | Merge pull request #111 from tobbelobb/autocal-simpler-ranking-and-score |
| c067590e8a | v2 220c770e2b794210ab93 | 2026-11-18T23:18 | 1/1 | 0.69 | 1.12 | 4232 | 5572 | 9 | stable-estimate | ok | Merge pull request #119 from tobbelobb/hp4-roll-slack-parallel-lines |
| 7a1b0e84c1 | v2 034990ae1e90591c1630 | 2026-11-18T21:19 | 1/1 | 5.75 | 0.94 | unavailable | 4693 | 8 | stable-estimate | ok | Merge pull request #117 from tobbelobb/t3/fix-worker-quality-history-timing |
| d0bcec359b | v2 15b43ba5bce10236973f | 2026-11-18T21:18 | 1/1 | **5.75 ▲** | 0.94 | unavailable | 4693 | 8 | stable-estimate | ok | Merge pull request #116 from tobbelobb/t3/fix-length-telemetry |
| f0f14274f1 | v2 2234bd438f698ff07c56 | 2026-11-18T21:17 | 1/1 | 4.42 | **1.31 ▲** | unavailable | **5731 ▲** | 12 | stable-estimate | ok | Merge pull request #115 from tobbelobb/t3/fix-reset-recording-generations |
| f373f1f010 | v2 2234bd438f698ff07c56 | 2026-11-18T21:17 | 1/1 | 5.75 | 0.94 | unavailable | 4693 | 8 | stable-estimate | ok | Merge pull request #114 from tobbelobb/t3/isolate-recorder-failures |
| f2be134944 | v2 52a29666a46f60479f53 | 2026-11-18T21:16 | 1/1 | 5.75 | 0.94 | unavailable | 4693 | 8 | stable-estimate | ok | Merge pull request #113 from tobbelobb/t3/fix-noop-payload-resume |
| 20da983feb | v2 fdc9c52ee787dbdde295 | 2026-11-18T18:17 | 1/1 | 5.75 | 0.94 | unavailable | 4693 | 8 | stable-estimate | ok | Merge pull request #109 from tobbelobb/codex/autocal-benchmark-history-review |
| e4785901fa | v1 db83d3f94b9573bc9a39 | 2026-11-18T16:53 | 1/1 | 4.42 | 1.31 | unavailable | 5731 | 12 | stable-estimate | ok | Merge pull request #108 from tobbelobb/codex/autocal-benchmark-ci-history |
| 0623060e22 | v1 71c1dc453fa01d516923 | 2026-11-18T11:48 | 1/1 | 4.57 | 1.51 | unavailable | 5912 | 13 | stable-estimate | ok (legacy) | Track autocal benchmark per machine and warn on regressions |
| ce4afd7eb4 | v1 1bf51bd4dae4c5bed89b | 2026-11-18T11:39 | 1/1 | 4.57 | 1.51 | unavailable | 5912 | 13 | stable-estimate | ok (legacy) | Merge pull request #101 from tobbelobb/t3/rrf-host-standstill-bookkeeping |
| 97091d345c | v1 f67656c2426a8a4434d8 | 2026-11-18T11:39 | 1/1 | 4.57 | 1.50 | unavailable | 5916 | 13 | stable-estimate | ok (legacy) | Merge pull request #100 from tobbelobb/t3/fix-ambient-layering-plan |
| 13433a9eb5 | v1 67b5f6061530f804dab0 | 2026-11-18T11:12 | 1/1 | 4.57 | 1.50 | unavailable | 5916 | 13 | stable-estimate | ok (legacy) | Keep one browser collector session across autocal sweeps |
| 99c8820d66 | v1 5a63200ba995cd8a916a | 2026-11-18T10:28 | 1/1 | 4.57 | 1.50 | unavailable | 5916 | 13 | stable-estimate | ok (legacy) | Honor equal-strain collection in fresh HP5 bootstraps |
| 0652a47b95 | v1 58540811c6ba33372899 | 2026-11-18T10:27 | 1/1 | 4.57 | 1.50 | unavailable | 5916 | 13 | stable-estimate | ok (legacy) | Read the spare HP5 encoder during ordinary sweep motion |
| 6826087176 | v1 269fea16fd84110c3763 | 2026-11-17T16:57 | 1/1 | 4.57 | 1.50 | unavailable | 5916 | 13 | stable-estimate | ok (legacy) | Use HP5 spare ranges throughout calibration and stop after agreeing good fits |
| 089a7ad371 | v1 f0f77dd2667aea1f53d7 | 2026-11-17T15:26 | 1/1 | 4.57 | 1.50 | unavailable | 5916 | 13 | stable-estimate | ok (legacy) | Measure the redundant HP5 line during profiled autocal sweeps |
| c2450975d7 | v1 e7a109ead22c58da32f4 | 2026-11-17T11:00 | 1/1 | 4.57 | 1.50 | unavailable | 5916 | 13 | stable-estimate | ok (legacy) | Match firmware anchor workspaces and select gravity-side forward solutions |
| 77351be962 | v1 4796d0aaba3e736c60b2 | 2026-11-17T10:12 | 1/1 | 4.57 | 1.50 | unavailable | 5916 | 13 | stable-estimate | ok (legacy) | Correct HP5 per-pose stretch fitting and validate guarded forward transforms |
| f7b8845863 | v1 da6fa5c9a1daa0d1c667 | 2026-11-17T09:19 | 1/1 | 4.57 | 1.50 | unavailable | 5916 | 13 | stable-estimate | ok (legacy) | Fix cable initialization, stream resets, layering edits and angle unwrap (#99) |
| 84645fdc2d | v1 bb4e8c8bd609102c71e7 | 2026-11-16T18:08 | 1/1 | 4.56 | 1.45 | unavailable | 6337 | 14 | stable-estimate | ok (legacy) | Rigid body render edges: name the polyline, allow prim paths |
| 0ba1b72250 | v1 47f61f2ee6782d2f550c | 2026-11-16T16:52 | 1/1 | 4.56 | 1.45 | unavailable | **6337 ▲** | 14 | stable-estimate | ok (legacy) | Fix firmware flex force solvers, harden HP5 autocal planning, sync dev repos |
| e5593f4487 | v1 10c56a4ef4a44b265f20 | 2026-11-16T15:39 | 1/1 | 4.39 | **1.48 ▲** | unavailable | 5911 | 13 | stable-estimate | ok (legacy) | Add square five-anchor Hangprinters with firmware print support |
| 876e22d2b0 | v1 ad82bfc21463e7760a6f | 2026-11-16T12:25 | 1/1 | 4.60 | 1.26 | unavailable | 5909 | 13 | stable-estimate | ok (legacy) | Stop autocal when the estimate stops moving, keep sweeps clear of anchors, drop  |
| f0efe6cc21 | v1 edfa6c0115009083fc9b | 2026-11-16T11:19 | 1/1 | 5.36 | 1.06 | unavailable | 6339 | 14 | patience | ok (legacy) | Allow one motor step when checking that the drive reached a spool-reserve target |
| baf71e7224 | v1 a2699243b3295d68c659 | 2026-11-16T10:17 | 0/1 | – | – | – | – | – |  | retry (legacy) | Adds speed readout |
| 97971144ed | v1 b7f36dfe6060b47ffd7e | 2026-11-15T21:50 | 1/1 | 5.36 | 1.06 | unavailable | 6339 | 14 | patience | ok (legacy) | Document measured workspace exploration and remove obsolete spread import |
| 5251f749b2 | v1 a1c24ada8f0a5920f653 | 2026-11-15T17:36 | 1/1 | **5.36 ▲** | 1.06 | unavailable | 6339 | 14 | patience | ok (legacy) | Verify commanded returns and abort collection on failed recovery |
| dfc0e3e3f4 | v1 b688562d765da77c8160 | 2026-11-15T17:23 | 1/1 | 4.46 | **1.04 ▲** | unavailable | 6150 | 14 | patience | ok (legacy) | Learn safely rejected workspace probes and preserve feasible strain profiles |
| 8338be8f58 | v1 395f826abc7e723bb9fc | 2026-11-15T16:54 | 0/1 | – | – | – | – | – |  | failed (legacy) | Probe later sweep points locally and account for reeving in force profiles |
| ecf052eba1 | v1 80a6516c8b89bc6eee3f | 2026-11-15T16:26 | 0/1 | – | – | – | – | – |  | failed (legacy) | Scope reserve evidence to measured samples, intervals and preload |
| 6ab979c367 | v1 640f33d415fe82faa689 | 2026-11-15T16:16 | 1/1 | 4.64 | 0.33 | unavailable | **6633 ▲** | 15 | patience | ok (legacy) | Explore successive measured workspace and verify spool reserve in production |
| 60efc2915f | v1 593832f7c2de42f935ee | 2026-11-15T13:34 | 1/1 | 4.82 | 1.63 | unavailable | 4215 | 8 | spread-consensus | ok (legacy) | Withdraw live terminal pilot and harden collection writes and interruption |
| a2f47d14fa | v1 fe97c7ea201533dfd611 | 2026-11-15T13:06 | 1/1 | 4.82 | 1.63 | unavailable | 4215 | 8 | spread-consensus | ok (legacy) | Pilot a common fresh terminal sweep for frozen candidate validation |
| 7038fa0502 | v1 a53738d981ed86e1db80 | 2026-11-15T12:48 | 1/1 | 4.82 | 1.63 | unavailable | 4215 | 8 | spread-consensus | ok (legacy) | Preserve interrupted status and update spool-search examples and checks |
| cbc8058185 | v1 fdf0fd79c909789d2eac | 2026-11-15T12:32 | 1/1 | 4.82 | 1.63 | unavailable | 4215 | 8 | spread-consensus | ok (legacy) | Clarify that fit quality does not certify anchor accuracy |
| 129b50686c | v1 99b3d2465d8024273bd3 | 2026-11-15T12:32 | 1/1 | 4.82 | 1.63 | unavailable | 4215 | 8 | spread-consensus | ok (legacy) | Refuse unfinished bootstrap restarts and prevent mixed-model collection |
| e3568c086d | v1 17a89fdf179d83e2f5c8 | 2026-11-15T12:16 | 1/1 | 4.82 | 1.63 | unavailable | 4215 | 8 | spread-consensus | ok (legacy) | Add autocal sanity battery and baseline evidence |
| 3d41c608ab | v1 ed707a9251154778b662 | 2026-11-15T12:14 | 1/1 | 4.82 | 1.63 | unavailable | 4215 | 8 | spread-consensus | ok (legacy) | Preserve measurement-model consistency and log final compensation decisions |
| 65e074796f | v1 0ab83c6920565c73d3a0 | 2026-11-15T12:10 | 1/1 | 4.82 | 1.63 | unavailable | 4215 | 8 | spread-consensus | ok (legacy) | Guard physical home correction with independent extension evidence |
| 2fbf80cbc7 | v1 20ce1c494c2dc4d0ce76 | 2026-11-15T12:10 | 1/1 | 4.82 | **1.63 ▲** | unavailable | **4215 ▲** | 8 | spread-consensus | ok (legacy) | Check rough geometry before equal-strain collection and preserve offset semantic |
| ae476f3339 | v1 92175225cb753e85bdc3 | 2026-11-15T11:13 | 1/1 | 4.83 | 1.23 | unavailable | **3805 ▲** | 7 | spread-consensus | ok (legacy) | Measure Hangprinter sweeps at equal strain with a per-point sensor force |
| 0d700bade6 | v1 c914b709554104be2e83 | 2026-11-15T11:00 | 1/1 | 5.13 | 1.22 | unavailable | 2847 | 7 | spread-consensus | ok (legacy) | Rank Hangprinter sweeps by position information so the planner shortens D |
| aae32d13a1 | v1 d2c202e4ce302c9d80ae | 2026-11-15T10:50 | 1/1 | 5.49 | 11.22 | unavailable | 3009 | 7 | spread-consensus | ok (legacy) | Run a point-based anchor fit beside the ellipse fit, with optional home length o |
| 1254ef00db | v1 638cc6ae19d2ad2e94b9 | 2026-11-14T23:49 | 1/1 | **5.49 ▲** | 11.22 | unavailable | 3009 | 7 | spread-consensus | ok (legacy) | Default simulated autocal to 20 cable solver iterations per catalogued scene |
| 8a00ceef1b | v1 9f0a3cb959114dda5632 | 2026-11-14T21:30 | 1/1 | 3.34 | 12.72 | unavailable | 3021 | 7 | spread-consensus | ok (legacy) | Stop collection when a held motor drifts more than a full turn |
| 0cfc3a593a | v1 8a3cd8289c8ef7aed4bc | 2026-11-14T21:26 | 1/1 | 3.34 | 12.72 | unavailable | 3021 | 7 | spread-consensus | ok (legacy) | Rebase browser motor commands on each bridge connection |
| 36cd39de18 | v1 1cb9cbea72906d616449 | 2026-11-14T20:38 | 1/1 | 3.34 | **12.72 ▲** | unavailable | 3021 | 7 | spread-consensus | ok (legacy) | Fix autocal timeout due to standstill bugfix in RRF |
| 3dd66bc678 | v1 79710ff4722ecf4a40bf | 2026-11-13T19:23 | 0/1 | – | – | – | – | – |  | failed (legacy) | Add worn wheel bearings and an HP4 scene with them |
| aedacd999e | v1 fbb74f6d265d86623abd | 2026-11-13T15:06 | 0/1 | – | – | – | – | – |  | failed (legacy) | Verify cable stick/slip states against the solved step |
| 83de968add | v1 771bb7c300a5c8e94c6f | 2026-11-13T12:46 | 0/1 | – | – | – | – | – |  | failed (legacy) | Balance moments in CubeCorners flex compensation |
| 89690122f8 | v1 8162ab8a3170105bbfa0 | 2026-11-13T12:12 | 0/1 | – | – | – | – | – |  | failed (legacy) | CubeCorners needs 5 solver iterations by default |
| 70d35ae6dd | v1 414b5a15341e9991d689 | 2026-11-12T21:53 | 0/1 | – | – | – | – | – |  | failed (legacy) | Speed up Finish ASAP without changing physics results |
| 0579861185 | v1 4d753142b4a9158aaf03 | 2026-11-12T15:15 | 0/1 | – | – | – | – | – |  | failed (legacy) | Restyle hp-sim-3d with a graphite studio look and compact controls |
| 3bfd9fefc2 | v1 33a831616bfebeee911e | 2026-11-12T13:51 | 0/1 | – | – | – | – | – |  | failed (legacy) | Use one HP4 substep and expose cable solver iterations |
| 6ee13986bf | v1 0b624e44e97b642bdd92 | 2026-11-12T13:30 | 0/1 | – | – | – | – | – |  | failed (legacy) | Select machine-specific physics substeps from the catalogue |
| 9f4351b9b6 | v1 1cebae29740cc2fdf007 | 2026-11-12T12:53 | 0/1 | – | – | – | – | – |  | failed (legacy) | Preserve Hangprinter position across flex-mode changes |
| c73cdfaded | v1 db99e47bd5fbd9a3a68c | 2026-11-12T12:46 | 0/1 | – | – | – | – | – |  | failed (legacy) | Adds machine catalogue and defers research world selection |
| 3fcf618b23 | v1 5619aed837a2e448c5d2 | 2026-11-12T12:33 | 0/1 | – | – | – | – | – |  | failed (legacy) | Fix firmware flex scaling and regenerate bundled motion streams |
| 8e2df52ba5 | v1 ed803b14adf65f09d262 | 2026-11-12T11:22 | 0/1 | – | – | – | – | – |  | failed (legacy) | Merge branch 'quality-monitor-missed-steps-and-perf' |
| b497fbab04 | v1 d05481a2d924e1db698b | 2026-11-12T10:21 | 1/1 | 6.15 | 8.32 | unavailable | 3047 | 7 | spread-consensus | ok (legacy) | Merge pull request #94 from tobbelobb/remove-experimental-hp4-pinhole-gates |
| f5d4631ef2 | v1 bed5ea665cb343980cfa | 2026-11-12T09:18 | 1/1 | **6.15 ▲** | **8.32 ▲** | unavailable | 3047 | 7 | spread-consensus | ok (legacy) | Makes stepper motors stable at any holding torque; raises all scenes to 1 Nm |
| 50e826bf77 | v1 bb68d4a72330b587b5b4 | 2026-11-11T22:29 | 1/1 | 4.57 | 2.36 | unavailable | 3511 | 7 | spread-consensus | ok (legacy) | Uses lines-per-axis flex compensation and regenerates command files |
| 67d0e82c9f | v1 9d832ab9cd6f90f7d159 | 2026-11-11T21:06 | 1/1 | 4.57 | 2.36 | unavailable | 3511 | 7 | spread-consensus | ok (legacy) | Updates print Quality Control feature |
| a136534500 | v1 81d762e6d7a0feca4066 | 2026-11-11T19:58 | 1/1 | **4.57 ▲** | 2.36 | unavailable | 3511 | 7 | spread-consensus | ok (legacy) | Fixes some bugs. Let's motors yield whe we grab and drag the effector. |
| a92b6c45f0 | v1 5efcb2d0780eae182b8e | 2026-11-11T15:32 | 1/1 | 2.98 | 6.34 | unavailable | 3424 | 7 | spread-consensus | ok (legacy) | Updates CableJoints with help of upstream implementation from Nvidia |
| bd779e93d2 | v1 c1a078467a752a669739 | 2026-11-11T09:32 | 0/1 | – | – | – | – | – |  | step-cap (legacy) | Be more user friendly if user forgets to open gcode websocket in browser |
| 8d1883b95b | v1 81d902a9216dc9abbd86 | 2026-11-10T19:19 | 0/1 | – | – | – | – | – |  | retry (legacy) | Merge pull request #91 from tobbelobb/t3/combine-88-89-90 |
| 678f765911 | v1 f9acf95e346f840b8acf | 2026-11-06T21:28 | 0/1 | – | – | – | – | – |  | step-cap (legacy) | Fix projected encoder data selection and preserve autocal research |
| 798b1aadd9 | v1 b707b474bde3b49421fb | 2026-11-06T11:16 | 0/1 | – | – | – | – | – |  | step-cap (legacy) | Use latest LTS Node version rather than hardcoded majors |
| 087cdd180a | v1 5ec6f87b4b3c255043ee | 2026-11-05T22:16 | 0/1 | – | – | – | – | – |  | step-cap (legacy) | Merge branch 'research/bounded-research-assignment-ca60a579' into research/autoc |
| fbd2c74427 | v1 64acd1ef754edf965765 | 2026-11-05T17:59 | 0/1 | – | – | – | – | – |  | step-cap (legacy) | Make cloud research sequential and recording failures non-fatal |
| b4817c7f0a | v1 d318f89f2b852992de44 | 2026-11-04T22:42 | 0/1 | – | – | – | – | – |  | step-cap (legacy) | Shortens research/program-workers.md, research/program.md, and research/prompts/ |
| e8b520199b | v1 43f9cd3315aee37fb192 | 2026-11-04T17:58 | 0/1 | – | – | – | – | – |  | step-cap (legacy) | Audits research program usefulness |

## hangprinter_5

| Commit | Fingerprint | Date | OK / runs | Accuracy | Precision | Converged | Total | Sweeps | Stop | Status | Subject |
|---|---|---|---:|---:|---:|---:|---:|---:|---|---|---|
| 34d659c3f5 | v2 42cc87e26f1b48b2be61 | 2026-12-30T17:51 | 1/1 | 0.67 | 0.86 | 739 | 749 | 7 | joint-validation | ok | Merge pull request #315 from tobbelobb/t3/hp5-stress-homing |
| eb7407d043 | v2 2bd244689b9a18e68dc7 | 2026-12-29T19:13 | 1/1 | 0.67 | 0.86 | 739 | 749 | 7 | joint-validation | ok | Merge pull request #313 from tobbelobb/t3/perfect-tracking-calibration-investiga |
| 976891a69a | v2 897b8520d795ee898fc5 | 2026-12-28T10:52 | 1/1 | 0.54 | 0.88 | 811 | 822 | 8 | joint-validation | ok | Merge pull request #311 from tobbelobb/t3/calibration-to-print |
| a52211216e | v2 69a8078cfa70ddb3aa95 | 2026-12-27T15:41 | 1/1 | 0.54 | 0.88 | 811 | 822 | 8 | joint-validation | ok | Merge pull request #310 from tobbelobb/t3/physics-gap-ranking |
| 6a33693c9a | v2 69a8078cfa70ddb3aa95 | 2026-12-27T15:40 | 1/1 | 0.54 | 0.88 | 811 | 822 | 8 | joint-validation | ok | Merge pull request #309 from tobbelobb/t3/collector-stop-and-gap-ranking |
| e0f08a5c11 | v2 9802460bec6cf36989e1 | 2026-12-27T12:10 | 1/1 | 0.54 | 0.88 | 811 | 822 | 8 | joint-validation | ok | Merge pull request #308 from tobbelobb/t3/autocal-shared-range-model |
| 2965e8cca9 | v2 633c1f5c2841d639a91e | 2026-12-27T10:50 | 1/1 | 0.54 | 0.88 | 811 | 822 | 8 | joint-validation | ok | Merge pull request #306 from tobbelobb/t3/rrf-motion-memory |
| 0531261ed1 | v2 df1a9ca8a39e1308c13a | 2026-12-27T07:51 | 1/1 | 0.54 | 0.88 | 811 | 822 | 8 | joint-validation | ok | Merge PR #304 into landing/pr-295-307 |
| bcda08e79e | v2 ab3ce0a144a0dab352d6 | 2026-12-27T07:15 | 1/1 | 0.54 | 0.88 | 811 | 822 | 8 | joint-validation | ok | Merge pull request #298 from tobbelobb/t3/autocal-probe-modules |
| c160b7a149 | v2 cbe835ef4c4e6e6308c0 | 2026-12-27T07:14 | 1/1 | 0.54 | 0.88 | 811 | 822 | 8 | joint-validation | ok | Merge pull request #297 from tobbelobb/t3/simulator-physics-modules |
| dd5742196a | v2 33da0c20bdb73468b4fe | 2026-12-27T07:14 | 1/1 | 0.54 | 0.88 | 811 | 822 | 8 | joint-validation | ok | Merge pull request #296 from tobbelobb/t3/portable-kinematics |
| 4b20892361 | v2 270e7d5a86f2a9768539 | 2026-12-26T13:52 | 1/1 | 0.54 | 0.88 | 811 | 822 | 8 | joint-validation | ok | Merge pull request #294 from tobbelobb/t3/cross-boundary-invariants |
| 01ee9ab22f | v2 f8b101dfbde4552977ff | 2026-12-26T09:03 | 1/1 | 0.54 | 0.28 | 743 | 754 | 7 | joint-validation | ok | Keep both clay printing downloads available on Pages from the pinned release |
| 914cd565b6 | v2 f8b101dfbde4552977ff | 2026-12-26T08:59 | 1/1 | 0.54 | 0.28 | 743 | 754 | 7 | joint-validation | ok | Publish the tested simulator and physics dashboard directly to Pages with compre |
| bca131c3f1 | v2 f8b101dfbde4552977ff | 2026-12-25T23:18 | 1/1 | 0.54 | 0.28 | 743 | 754 | 7 | joint-validation | ok | Verify slim checkout assets and builds, preserve physics history and test the st |
| 2d8e274107 | v2 f8b101dfbde4552977ff | 2026-12-25T22:31 | 1/1 | 0.54 | 0.28 | 743 | 754 | 7 | joint-validation | ok | Slim repo, generate physics map, and add fast T0 semantic invariants |
| 299282320e | v2 f8b101dfbde4552977ff | 2026-12-25T09:01 | 1/1 | 0.54 | 0.28 | 743 | 754 | 7 | joint-validation | ok | Merge pull request #292 from tobbelobb/t3/calibrated-copacabana-headline |
| 8de729141b | v2 f8b101dfbde4552977ff | 2026-12-24T22:37 | 1/1 | 0.54 | 0.28 | 743 | 754 | 7 | joint-validation | ok | Merge pull request #291 from tobbelobb/t3/bake-scene-lifts-into-usda |
| c1a3ab2913 | v2 7f36e8b67b2a6e6bb043 | 2026-12-24T20:37 | 1/1 | 0.34 | 0.49 | 822 | 834 | 8 | joint-validation | ok | Merge pull request #290 from tobbelobb/t3/slideprinter-rest-on-bed |
| cbde4809b6 | v2 7ff80a5365f82417f39e | 2026-12-24T14:30 | 1/1 | 0.34 | 0.49 | 822 | 834 | 8 | joint-validation | ok | Merge pull request #279 from tobbelobb/t3/compile-gcode-default-machine |
| cb44447cdc | v2 7ff80a5365f82417f39e | 2026-12-24T14:25 | 1/1 | 0.34 | 0.49 | 822 | 834 | 8 | joint-validation | ok | Merge pull request #284 from tobbelobb/t3/realistic-odrive-servos |
| c256099b60 | v2 36f15cd6eb39d350daef | 2026-12-24T14:24 | 1/1 | 0.54 | 0.52 | 723 | 733 | 7 | joint-validation | ok | Merge pull request #283 from tobbelobb/t3/realistic-stepper-odrive-motors |
| f035dfe210 | v2 c37803c4d9bca81f6c1e | 2026-12-24T14:23 | 1/1 | 0.54 | 0.52 | 723 | 733 | 7 | joint-validation | ok | Merge pull request #281 from tobbelobb/t3/interpolate-spool-motor-target |
| a6facde361 | v2 d3292bec6cb9724974c1 | 2026-12-24T14:23 | 1/1 | 0.54 | 0.52 | 723 | 733 | 7 | joint-validation | ok | Merge pull request #282 from tobbelobb/t3/fix-homing-buildup-exact-root |
| ac74dae6cc | v2 ea51d18823b57ef14131 | 2026-12-23T10:48 | 1/1 | 0.54 | 0.52 | 723 | 733 | 7 | joint-validation | ok | Merge pull request #274 from tobbelobb/t3/line-bed-short-rule |
| a2f0691a2d | v2 2893debae111232109c1 | 2026-12-23T10:29 | 1/1 | 0.54 | 0.52 | 723 | 733 | 7 | joint-validation | ok | Merge pull request #271 from tobbelobb/t3/line-collision-bed-reach |
| fb4be8425d | v2 c037f4749650abb58596 | 2026-12-23T10:28 | 1/1 | 0.54 | 0.52 | 723 | 733 | 7 | joint-validation | ok | Merge pull request #270 from tobbelobb/t3/line-collision-prints-solver |
| 5302fed099 | v2 e54b569b8058ac274a06 | 2026-12-23T10:27 | 1/1 | 0.54 | 0.52 | 723 | 733 | 7 | joint-validation | ok | Merge pull request #273 from tobbelobb/t3/fewer-trip-wires |
| 0e96e5b4d7 | v2 e54b569b8058ac274a06 | 2026-12-23T10:20 | 1/1 | 0.54 | 0.52 | 723 | 733 | 7 | joint-validation | ok | Merge pull request #268 from tobbelobb/t3/line-collision-prints-visual |
| 4fcd25ed79 | v2 eef25505d9dfd90c2a70 | 2026-12-23T10:18 | 1/1 | 0.54 | 0.52 | 723 | 733 | 7 | joint-validation | ok | Merge pull request #267 from tobbelobb/t3/line-collision-solver-visuals |
| 2e3f257419 | v2 7c9d96779cbf8947283c | 2026-12-23T10:04 | 1/1 | 0.54 | 0.52 | 723 | 733 | 7 | joint-validation | ok | Merge pull request #272 from tobbelobb/ci/parallel-homing |
| ddc085bce8 | v2 7c9d96779cbf8947283c | 2026-12-23T09:13 | 1/1 | 0.54 | 0.52 | 723 | 733 | 7 | joint-validation | ok | Merge pull request #266 from tobbelobb/perf/realistic-lines |
| 0c3cd7a883 | v2 2069719d38c919579756 | 2026-12-22T21:38 | 1/1 | 0.54 | 0.52 | 723 | 733 | 7 | joint-validation | ok | Merge pull request #262 from tobbelobb/feat/strain-storage-tuning |
| b193ccd198 | v2 f52bcc65b87a64821eef | 2026-12-22T19:04 | 1/1 | 0.54 | 0.52 | 723 | 733 | 7 | joint-validation | ok | Merge pull request #260 from tobbelobb/chore/silence-coderabbit |
| e6230e1fa1 | v2 f52bcc65b87a64821eef | 2026-12-22T19:02 | 1/1 | 0.54 | 0.52 | 723 | 733 | 7 | joint-validation | ok | Merge pull request #259 from tobbelobb/fix/footguns |
| 2dc52674c0 | v2 094973c73523ee35e29f | 2026-12-22T18:09 | 1/1 | 0.54 | 0.52 | 723 | 733 | 7 | joint-validation | ok | Merge pull request #257 from tobbelobb/feat/g28-torque-homing |
| 373fdc583e | v2 0f087fbdd1ce5a212a25 | 2026-12-22T14:40 | 1/1 | 0.54 | 0.52 | 723 | 733 | 7 | joint-validation | ok | Merge pull request #256 from tobbelobb/feat/skipped-step-voice |
| 9190bb8122 | v2 0f087fbdd1ce5a212a25 | 2026-12-22T14:40 | 1/1 | 0.54 | 0.52 | 723 | 733 | 7 | joint-validation | ok | Merge pull request #255 from tobbelobb/fix/startup-line-tension |
| 33a8c33cd3 | v2 44139d11d6953add1c78 | 2026-12-22T13:55 | 1/1 | 0.54 | 0.52 | 723 | 733 | 7 | joint-validation | ok | Merge pull request #254 from tobbelobb/fix/hp4-junction-speed |
| 167983ec1a | v2 aacc3882b19b5852635c | 2026-12-22T13:27 | 1/1 | 0.54 | 0.52 | 723 | 733 | 7 | joint-validation | ok | Merge pull request #252 from tobbelobb/ci/left-shift-tests |
| 69214017e7 | v2 a5814bb4f3584baf9bc9 | 2026-12-22T11:34 | 1/1 | 0.54 | 0.52 | 723 | 733 | 7 | joint-validation | ok | Merge pull request #249 from tobbelobb/ci/fast-static-analysis |
| b6ce72ec86 | v2 724c296756a751fb9a84 | 2026-12-22T11:33 | 1/1 | 0.54 | 0.52 | 723 | 733 | 7 | joint-validation | ok | Merge pull request #250 from tobbelobb/fix/rrf-disconnect-crash |
| 3cddb543dd | v2 1371ccc10cf708b8d26d | 2026-12-22T11:27 | 1/1 | 0.54 | 0.52 | 723 | 733 | 7 | joint-validation | ok | Merge pull request #248 from tobbelobb/fix/rrf-host-and-compile-minor |
| 78cbf68ec0 | v2 4a4200f6def344f863a4 | 2026-12-22T11:15 | 1/1 | 0.54 | 0.52 | 723 | 733 | 7 | joint-validation | ok | Merge pull request #247 from tobbelobb/fix/contact-and-app-minor |
| 494e981242 | v2 4700c023ebc793423a1d | 2026-12-22T11:03 | 1/1 | 0.53 | 0.61 | 724 | 734 | 7 | joint-validation | ok | Merge pull request #246 from tobbelobb/fix/firmware-playback-gaps |
| 32fec61cbf | v2 858460aba853de756894 | 2026-12-22T10:54 | 1/1 | 0.53 | 0.61 | 724 | 734 | 7 | joint-validation | ok | Merge pull request #245 from tobbelobb/fix/autocal-apply-safeguards |
| ef5e632713 | v2 a06cc3dc8efc22e60551 | 2026-12-22T10:54 | 1/1 | 0.53 | 0.61 | 724 | 734 | 7 | joint-validation | ok | Merge pull request #244 from tobbelobb/fix/app-asap-replay-trace |
| 1e72da72bf | v2 a06cc3dc8efc22e60551 | 2026-12-22T10:54 | 1/1 | 0.53 | 0.61 | 724 | 734 | 7 | joint-validation | ok | Merge pull request #243 from tobbelobb/fix/klipper-idle-wrap |
| 2a733420d4 | v2 887dfa3be5a2d4b44f13 | 2026-12-22T10:53 | 1/1 | 0.53 | 0.61 | 724 | 734 | 7 | joint-validation | ok | Merge pull request #242 from tobbelobb/fix/rrf-live-long-moves |
| e9d70a725e | v2 bd1b47b5702d151475e9 | 2026-12-22T10:53 | 1/1 | 0.53 | 0.61 | 724 | 734 | 7 | joint-validation | ok | Merge pull request #241 from tobbelobb/fix/layered-spool-drift |
| 417356c6ce | v2 2063f467cb22ada38a7c | 2026-12-22T10:32 | 1/1 | 0.53 | 0.61 | 724 | 734 | 7 | joint-validation | ok | Adds .coderabbit.yaml |
| 120416e4c9 | v2 2063f467cb22ada38a7c | 2026-12-22T10:30 | 1/1 | 0.53 | 0.61 | 724 | 734 | 7 | joint-validation | ok | Merge pull request #240 from tobbelobb/investigate/hp3-d-recovery |
| 2817abe508 | v2 08b23a0714b20933ab9d | 2026-12-22T09:56 | 1/1 | 0.53 | 0.61 | 724 | 734 | 7 | joint-validation | ok | Merge pull request #239 from tobbelobb/fix/hp3-print-side-contact |
| 65b18a3662 | v2 7812e42f52a0255065ca | 2026-12-21T15:38 | 1/1 | 0.53 | 0.61 | 724 | 734 | 7 | joint-validation | ok | Check bed clearance and cable geometry across all print installations |
| f3790c093d | v2 8bcc8e5d6684e6d2bb19 | 2026-12-21T15:02 | 1/1 | 0.53 | 0.61 | 724 | 734 | 7 | joint-validation | ok | Merge pull request #238 from tobbelobb/hangprinter-org-realistic-default |
| 80b51deeb4 | v2 8bcc8e5d6684e6d2bb19 | 2026-12-21T14:54 | 1/1 | 0.53 | 0.61 | 724 | 734 | 7 | joint-validation | ok | Merge pull request #237 from tobbelobb/t3/fix-unreviewed-main-commits |
| 1704980e60 | v2 83650bc385314f91dc76 | 2026-12-21T13:45 | 1/1 | 0.53 | 0.61 | 724 | 734 | 7 | joint-validation | ok | Mount folded bearing holders and ceramic guides in the rigid frame to prevent fl |
| f3650962ae | v2 299921b33b3ee903855e | 2026-12-17T21:21 | 1/1 | 0.53 | 0.61 | 724 | 734 | 7 | joint-validation | ok | Unify Hangprinter pages, start the intro on request and pause the embedded simul |
| 774f98d38a | v2 89ee32dc7cfa861197e7 | 2026-12-17T19:07 | 1/1 | 0.53 | 0.61 | 724 | 734 | 7 | joint-validation | ok | Show Finish ASAP progress and let users cancel or reset multi-machine prints |
| 916bbcac12 | v2 53d19b941332860327f2 | 2026-12-15T22:53 | 1/1 | 0.53 | 0.61 | 724 | 734 | 7 | joint-validation | ok | Merge pull request #235 from tobbelobb/perf/feedback-latency |
| 4b7fba2ed2 | v2 53d19b941332860327f2 | 2026-12-15T21:47 | 1/1 | 0.53 | 0.61 | 724 | 734 | 7 | joint-validation | ok | Merge pull request #230 from tobbelobb/perf/share-autocal-verification |
| 4ae6ac7c98 | v2 53d19b941332860327f2 | 2026-12-15T21:45 | 1/1 | 0.53 | 0.61 | 724 | 734 | 7 | joint-validation | ok | Merge pull request #229 from tobbelobb/perf/empirical-verification-pillar1 |
| ae6b00229e | v2 f0a0eaa73cdf8d369f60 | 2026-12-15T21:35 | 1/1 | 0.56 | 0.64 | 732 | 742 | 7 | joint-validation | ok | Merge pull request #234 from tobbelobb/perf/ci-compiler-cache |
| 893e30203b | v2 f0a0eaa73cdf8d369f60 | 2026-12-15T21:33 | 1/1 | 0.56 | 0.64 | 732 | 742 | 7 | joint-validation | ok | Merge pull request #232 from tobbelobb/perf/verification-evidence |
| 69bf71b784 | v2 f0a0eaa73cdf8d369f60 | 2026-12-15T21:29 | 1/1 | 0.56 | 0.64 | 732 | 742 | 7 | joint-validation | ok | Merge pull request #233 from tobbelobb/perf/share-batch-builds |
| 18c73761cf | v2 35e31d3047f1d3747540 | 2026-12-15T21:06 | 1/1 | 0.56 | 0.64 | 732 | 742 | 7 | joint-validation | ok | Merge pull request #231 from tobbelobb/perf/recorded-fit-cost |
| 3e1d633867 | v2 6509d1987eb37d24cd78 | 2026-12-15T17:09 | 1/1 | 0.56 | 0.64 | 732 | 742 | 7 | joint-validation | ok | Merge pull request #225 from tobbelobb/consolidate/retire-ellipsoid-and-legacy-t |
| a41186c6b0 | v2 d2dcbb6bb6281ac7de6e | 2026-12-15T16:55 | 1/1 | 0.56 | 0.64 | 732 | 742 | 7 | joint-validation | ok | Merge pull request #224 from tobbelobb/consolidate/slideprinter-in-joint-closure |
| 5bbc0e3c9b | v2 f4c66f09cf88a4c4ab39 | 2026-12-15T16:36 | 1/1 | 0.56 | 0.64 | 732 | 742 | 7 | joint-validation | ok | Merge pull request #227 from tobbelobb/simplify/rrf-host-stubs-and-shims |
| f49b13cc1d | v2 90e5dd4736d9ec4a9aa9 | 2026-12-15T12:43 | 1/1 | 0.56 | 0.64 | 732 | 742 | 7 | joint-validation | ok | Merge pull request #220 from tobbelobb/simplify/integrations-shared-layers |
| 01de6fefb1 | v2 f22c86ae2167d3b56b27 | 2026-12-15T12:36 | 1/1 | 0.56 | 0.64 | 732 | 742 | 7 | joint-validation | ok | Merge pull request #222 from tobbelobb/simplify/autocal-control-js |
| 24391e1e6d | v2 5ecf100d6d1be00b55c0 | 2026-12-15T12:30 | 1/1 | 0.56 | 0.64 | 732 | 742 | 7 | joint-validation | ok | Merge pull request #221 from tobbelobb/simplify/research-python-and-dashboard |
| d42dd07dc8 | v2 5ecf100d6d1be00b55c0 | 2026-12-15T12:26 | 1/1 | 0.56 | 0.64 | 732 | 742 | 7 | joint-validation | ok | Merge pull request #213 from tobbelobb/simplify/klipper-unified-playback |
| f9ad17f1b4 | v2 df9bb1c648ff94920898 | 2026-12-15T12:22 | 1/1 | 0.56 | 0.64 | 732 | 742 | 7 | joint-validation | ok | Merge pull request #217 from tobbelobb/simplify/hp-sim-3d-app-and-scene-loader |
| bb6898003a | v2 714215637f6c30514a73 | 2026-12-15T12:16 | 1/1 | 0.56 | 0.64 | 732 | 742 | 7 | joint-validation | ok | Merge pull request #216 from tobbelobb/simplify/scripts-python-and-rrf-host-dead |
| 69a56b3201 | v2 9edeb6245b03bcfd99ca | 2026-12-15T11:59 | 1/1 | 0.56 | 0.64 | 732 | 742 | 7 | joint-validation | ok | Merge pull request #214 from tobbelobb/simplify/src-js-dead-physics-and-render |
| 38b7c3709b | v2 a09646721e0010450fc6 | 2026-12-14T21:53 | 1/1 | 0.56 | 0.64 | 732 | 742 | 7 | joint-validation | ok | Merge pull request #212 from tobbelobb/audit/agent-instructions-and-guards |
| 05df543e35 | v2 d0ba1ac56d1dd250f41a | 2026-12-14T16:24 | 1/1 | 0.56 | 0.64 | 732 | 742 | 7 | joint-validation | ok | Merge pull request #211 from tobbelobb/codex/spool-default-gates |
| 35d7d9945d | v2 b1131da41c3f75556deb | 2026-12-14T09:46 | 1/1 | 0.68 | 0.37 | 727 | 737 | 7 | joint-validation | ok | Merge pull request #210 from tobbelobb/autocal/halve-joint-calibration-time |
| 46c711ccc6 | v2 ffac51b929c90cfc5d4a | 2026-12-13T23:17 | 1/1 | 0.56 | 0.81 | 1460 | 1494 | 7 | joint-validation | ok | Merge pull request #209 from tobbelobb/autocal/machine-time |
| afb32c6951 | v2 27b9fec9934d8e8a7908 | 2026-12-13T18:20 | 1/1 | 0.59 | 0.92 | 1548 | 1584 | 7 | joint-validation | ok | Merge pull request #208 from tobbelobb/autocal/joint-consolidation |
| 75f4ee368d | v2 1e640f5ab954bc225bda | 2026-12-13T17:14 | 1/1 | 0.59 | 0.92 | 1548 | 1584 | 7 | joint-validation | ok | Merge pull request #207 from tobbelobb/autocal/joint-default |
| 5479a4c401 | v2 0b3f0c243eb9f7ffdde5 | 2026-12-13T02:17 | 1/1 | 0.26 | 2.81 | 2116 | 2389 | 5 | good-fit | ok | Merge pull request #206 from tobbelobb/autocal/joint-load-history |
| 8f8a40722b | v2 6da8f9acfaaacb0c119f | 2026-12-13T00:34 | 1/1 | 0.26 | 2.81 | 2116 | 2389 | 5 | good-fit | ok | Merge pull request #205 from tobbelobb/autocal/sparse-joint-calibration |
| 20ad2c0c52 | v2 b6594df2d80fea6a3d83 | 2026-12-12T15:29 | 1/1 | 0.26 | 2.81 | 2116 | 2389 | 5 | good-fit | ok | Merge pull request #204 from tobbelobb/research/sim-failure-hunt |
| 3449333f56 | v2 51e6c0220af36721dd60 | 2026-12-11T21:34 | 1/1 | 0.26 | 2.81 | 2116 | 2389 | 5 | good-fit | ok | Merge pull request #203 from tobbelobb/autocal/hardware-observations |
| 5a1f01b181 | v2 bf09baf19f2b8884de7d | 2026-12-11T17:54 | 1/1 | 0.28 | 2.88 | 2182 | 2479 | 5 | good-fit | ok | Merge pull request #202 from tobbelobb/autocal/sweep-reliability |
| 12f6364be9 | v2 24a12a384babfff6f62e | 2026-12-11T11:26 | 1/1 | 0.41 | 2.77 | **2684 ▲** | **2987 ▲** | 6 | good-fit | ok | Merge pull request #200 from tobbelobb/physics/hp3-autocal-regression |
| df232dd183 | v2 24a12a384babfff6f62e | 2026-12-11T11:25 | 1/1 | 0.64 | 2.80 | 2182 | 2479 | 5 | good-fit | ok | Restricts research-program skill activation to explicit user driven invocations. |
| 3a48e2d43f | v2 24a12a384babfff6f62e | 2026-12-11T11:13 | 1/1 | **0.64 ▲** | 2.80 | 2182 | 2479 | 5 | good-fit | ok | Merge pull request #199 from tobbelobb/refactor/named-packed-layout |
| d47d3d087a | v2 3c0f665f51e77c43bd99 | 2026-12-11T10:36 | 1/1 | 0.41 | 2.77 | 2684 | 2987 | 6 | good-fit | ok | Merge pull request #197 from tobbelobb/docs/post-unified-solver-staleness |
| 08803f127a | v2 13b805fe763656f8512d | 2026-12-11T10:30 | 1/1 | 0.64 | 2.80 | 2182 | 2479 | 5 | good-fit | ok | Merge pull request #198 from tobbelobb/tooling/reliable-research-workflows |
| d60e4cdb61 | v2 eb24589027fb806f3f2d | 2026-12-10T23:18 | 1/1 | **0.64 ▲** | 2.80 | 2182 | 2479 | 5 | good-fit | ok | Updates .gitignore |
| a6d10e8324 | v2 eb24589027fb806f3f2d | 2026-12-10T23:10 | 1/1 | 0.41 | **2.77 ▲** | **2684 ▲** | **2987 ▲** | 6 | good-fit | ok | Merge pull request #196 from tobbelobb/physics/unified-cable-solver |
| 2f337256aa | v2 65f333044347d59152a7 | 2026-12-10T18:45 | 1/1 | 0.52 | 2.18 | 2111 | 2403 | 5 | good-fit | ok | Merge pull request #194 from tobbelobb/physics/coupled-cable-solve |
| fceed731f9 | v2 d4bba836b2ea56afab22 | 2026-12-10T13:07 | 1/1 | 0.56 | 2.17 | 2111 | 2403 | 5 | good-fit | ok | Merge pull request #193 from tobbelobb/autocal/stiffness-acceptance |
| 805c7c760f | v2 06b7310a860ccd9c5f0d | 2026-12-10T12:26 | 1/1 | 0.56 | 2.17 | 2111 | 2403 | 5 | good-fit | ok | Merge pull request #192 from tobbelobb/autocal/shared-range-physics |
| 42bd07f7ab | v2 fb067e20d63a295ab1cc | 2026-12-10T11:40 | 1/1 | 0.52 | 2.18 | 2111 | 2403 | 5 | good-fit | ok | Merge pull request #190 from tobbelobb/physics/a16-scene-initialization |
| ce2e08d486 | v2 824f2698e2b7793efcd4 | 2026-12-10T09:42 | 1/1 | 0.51 | 2.19 | 2110 | 2403 | 5 | good-fit | ok | Merge pull request #189 from tobbelobb/physics/b1-matched-contact |
| 36dd731c5c | v2 861e002e7a25dcea7065 | 2026-12-10T08:47 | 1/1 | 0.51 | 2.19 | 2110 | 2402 | 5 | good-fit | ok | Merge pull request #187 from tobbelobb/physics/s5s6-material-payout |
| 3230f66195 | v2 ed5533608c6be4052c8c | 2026-12-09T16:24 | 1/1 | 0.51 | 2.19 | 2110 | 2402 | 5 | good-fit | ok | Merge pull request #185 from tobbelobb/physics/m8x3-simulator-proximal-readings |
| b42c89999d | v2 d7408644c167cad6473c | 2026-12-09T10:37 | 1/1 | 0.20 | 2.14 | 2110 | 2402 | 5 | good-fit | ok | Merge pull request #179 from tobbelobb/physics/a3-force-station |
| 6938261567 | v2 7fd1a3ce11cd53169397 | 2026-12-08T22:07 | 1/1 | 0.21 | 2.14 | 2110 | 2402 | 5 | good-fit | ok | Increases Claude compaction limit from 200k to 400k |
| 8b01dd5667 | v2 7fd1a3ce11cd53169397 | 2026-12-08T22:05 | 1/1 | 0.21 | 2.14 | 2110 | 2402 | 5 | good-fit | ok | Update RRF and klipper submodule pointers to merged L1/L3/S4 tips |
| d12873c575 | v2 e5bff12039791cc7f967 | 2026-12-08T22:04 | 1/1 | 0.21 | 2.14 | 2110 | 2402 | 5 | good-fit | ok | Merge pull request #176 from tobbelobb/physics/l1-l3-s4-decoupling |
| 470ead23f7 | v2 9d22bb552da4438b8356 | 2026-12-08T15:26 | 1/1 | 0.21 | 2.14 | 2110 | 2402 | 5 | good-fit | ok | Merge pull request #174 from tobbelobb/physics/publish-dashboard-redirect |
| f4f39d1852 | v2 9d22bb552da4438b8356 | 2026-12-08T14:58 | 1/1 | 0.21 | 2.14 | 2110 | 2402 | 5 | good-fit | ok | Merge pull request #173 from tobbelobb/physics/dashboard-backfill |
| 49f5d048c7 | v2 9d22bb552da4438b8356 | 2026-12-08T14:17 | 1/1 | 0.21 | 2.14 | 2110 | 2402 | 5 | good-fit | ok | Merge pull request #172 from tobbelobb/physics/progress-dashboard |
| db4f74258e | v2 9d22bb552da4438b8356 | 2026-12-08T00:43 | 1/1 | 0.21 | 2.14 | 2110 | 2402 | 5 | good-fit | ok | Merge pull request #171 from tobbelobb/physics/s5-s6-winding-history |
| 092831d9d6 | v2 aa74e1acc40be7149043 | 2026-12-06T11:31 | 1/1 | 0.21 | 2.14 | 2110 | 2402 | 5 | good-fit | ok | Merge pull request #168 from tobbelobb/physics/b1-numerical-contract |
| a691c7f12e | v2 7f745e1b597cf7e6bbd9 | 2026-12-06T11:01 | 1/1 | 0.21 | 2.14 | 2110 | 2402 | 5 | good-fit | ok | Merge pull request #169 from tobbelobb/maintenance/rrf-upstream-pins |
| c71ff0b7cf | v2 7d76897d63a50a0cfcd3 | 2026-12-06T01:50 | 1/1 | 0.21 | 2.14 | 2110 | 2402 | 5 | good-fit | ok | Merge pull request #167 from tobbelobb/physics/b1-sheave-transmission |
| c433ef5674 | v2 f196f2d7cb6c92a9d689 | 2026-12-05T14:22 | 1/1 | 0.21 | 2.14 | 2110 | 2402 | 5 | good-fit | ok | Merge pull request #166 from tobbelobb/physics/force-observation-contract |
| 5a22b7c199 | v2 6a41f04f07db95912b57 | 2026-12-04T15:47 | 1/1 | 0.21 | 2.14 | 2110 | 2402 | 5 | good-fit | ok | Merge pull request #164 from tobbelobb/physics/completion-dashboard |
| ac38ea2432 | v2 6a41f04f07db95912b57 | 2026-12-04T11:40 | 1/1 | 0.21 | 2.14 | 2110 | 2402 | 5 | good-fit | ok | Merge pull request #158 from tobbelobb/cdpr/shared-kinematics-contract |
| bd4861260e | v2 6a41f04f07db95912b57 | 2026-12-04T10:39 | 1/1 | 0.21 | 2.14 | 2110 | 2402 | 5 | good-fit | ok | Merge pull request #157 from tobbelobb/fix/rrf-host-file-completion |
| 9d64034fda | v2 e503e1c73393a98edb9f | 2026-12-03T21:56 | 1/1 | 0.21 | 2.14 | 2110 | 2402 | 5 | good-fit | ok | Merge pull request #155 from tobbelobb/cdpr/line-transforms |
| 65634fb572 | v2 6d97b8ca0404efb1cf92 | 2026-12-03T19:29 | 1/1 | 0.21 | 2.14 | 2110 | 2402 | 5 | good-fit | ok | Merge pull request #153 from tobbelobb/physics/darus4614-circular-path |
| d2837111e1 | v2 6d97b8ca0404efb1cf92 | 2026-12-03T18:39 | 1/1 | 0.21 | 2.14 | 2110 | 2402 | 5 | good-fit | ok | Merge pull request #154 from tobbelobb/docs/research-mcp-discovery |
| aeb9326099 | v2 6d97b8ca0404efb1cf92 | 2026-12-03T18:02 | 1/1 | 0.21 | 2.14 | 2110 | 2402 | 5 | good-fit | ok | Merge pull request #152 from tobbelobb/t3/native-physics-generation-gc |
| d0e7d41004 | v2 89c43d29cfacf4cf3a4a | 2026-12-03T16:47 | 1/1 | 0.21 | 2.14 | 2110 | 2402 | 5 | good-fit | ok | Merge pull request #151 from tobbelobb/t3/shift-left-autocal-ci |
| e99b0a154f | v2 cf9f8321a775114e178e | 2026-12-03T13:20 | 1/1 | 0.21 | 2.14 | 2110 | 2402 | 5 | good-fit | ok | Merge pull request #149 from tobbelobb/physics/top-three-asymmetries |
| 38a1254ec8 | v2 795d693ae2b7dbb4a757 | 2026-12-02T20:52 | 1/1 | **0.48 ▲** | 2.68 | 2117 | 2410 | 5 | good-fit | ok | Adds research md files ownership plan to OSSIFICATION.md |
| 62d5dadc8b | v2 795d693ae2b7dbb4a757 | 2026-12-02T20:48 | 1/1 | 0.10 | 2.87 | **2597 ▲** | **2886 ▲** | 6 | good-fit | ok | Some cleanup |
| e5fdb878f9 | v2 8d156c13170cc9847e14 | 2026-12-02T08:31 | 1/1 | **0.48 ▲** | 2.68 | 2117 | 2410 | 5 | good-fit | ok | hangprinter.org/resources: hp-sim -> hp-sim5 |
| 1bb6fcc469 | v2 8d156c13170cc9847e14 | 2026-12-02T08:30 | 1/1 | 0.10 | 2.87 | **2597 ▲** | **2886 ▲** | 6 | good-fit | ok | Merge pull request #145 from tobbelobb/t3/explicit-stream-origin |
| ba8da22b6e | v2 2d85ea1002d35c8e6419 | 2026-12-02T07:03 | 1/1 | 0.48 | 2.68 | 2117 | 2410 | 5 | good-fit | ok | Merge pull request #146 from tobbelobb/autocal/timeseries-compliance-sysid |
| 035ae5c91c | v2 eeeb6b29ad1a97b4758e | 2026-12-01T09:11 | 1/1 | 0.15 | 2.75 | 2664 | 2978 | 6 | good-fit | ok | Merge pull request #144 from tobbelobb/autocal/compliance-feedback |
| a935e89fe7 | v2 eeeb6b29ad1a97b4758e | 2026-12-01T09:08 | 1/1 | 0.15 | 2.75 | 2664 | 2978 | 6 | good-fit | ok | Merge pull request #143 from tobbelobb/autocal/compliance-feedback |
| 262171dfab | v2 351f39244c0f99246ddb | 2026-11-30T19:52 | 1/1 | 0.16 | 2.75 | 2663 | 2976 | 6 | good-fit | ok | Merge pull request #142 from tobbelobb/fix/hp5-profiled-bootstrap |
| 723b0646e6 | v2 8d3296e915d35ae65f70 | 2026-11-20T11:17 | 1/1 | 0.73 | 0.55 | 3423 | 3767 | 5 | good-fit | ok | Merge pull request #120 from tobbelobb/t3/autocal-logging-format |
| 923c2baaa0 | v2 6e9b8916096fdd846521 | 2026-11-19T14:17 | 1/1 | 0.73 | 0.55 | 3422 | 3766 | 5 | good-fit | ok | Replaces ellipse fit with point fit |
| 73a826d1c6 | v2 93dd8c59b1c60958be4e | 2026-11-18T23:25 | 1/1 | 0.70 | 0.69 | 3424 | 3768 | 5 | good-fit | ok | Publish illustrated HP4 autocalibration hardware research note |
| cc13e84df0 | v2 93dd8c59b1c60958be4e | 2026-11-18T23:19 | 1/1 | 0.70 | 0.69 | 3424 | 3768 | 5 | good-fit | ok | Merge pull request #118 from tobbelobb/t3/fix-native-recording-scene-content |
| e0b0999401 | v2 93dd8c59b1c60958be4e | 2026-11-18T23:19 | 1/1 | 0.70 | 0.69 | 3423 | 3767 | 5 | good-fit | ok | Merge pull request #111 from tobbelobb/autocal-simpler-ranking-and-score |
| c067590e8a | v2 81b6484ca521eafe3dd7 | 2026-11-18T23:18 | 1/1 | 0.83 | 0.69 | 3423 | 3767 | 5 | good-fit | ok | Merge pull request #119 from tobbelobb/hp4-roll-slack-parallel-lines |
| 7a1b0e84c1 | v2 c0f8c96686e0b9124e17 | 2026-11-18T21:19 | 1/1 | 0.83 | 0.69 | 3424 | 3768 | 5 | good-fit | ok | Merge pull request #117 from tobbelobb/t3/fix-worker-quality-history-timing |
| d0bcec359b | v2 d59e9b7b9a19fb96e6d0 | 2026-11-18T21:18 | 1/1 | 0.83 | 0.69 | 3424 | 3768 | 5 | good-fit | ok | Merge pull request #116 from tobbelobb/t3/fix-length-telemetry |
| f0f14274f1 | v2 41f48cc42e74eaa75cfa | 2026-11-18T21:17 | 1/1 | 0.83 | 0.69 | 3423 | 3767 | 5 | good-fit | ok | Merge pull request #115 from tobbelobb/t3/fix-reset-recording-generations |
| f373f1f010 | v2 41f48cc42e74eaa75cfa | 2026-11-18T21:17 | 1/1 | 0.83 | 0.69 | 3424 | 3768 | 5 | good-fit | ok | Merge pull request #114 from tobbelobb/t3/isolate-recorder-failures |
| f2be134944 | v2 6969effe4a19ee84a039 | 2026-11-18T21:16 | 1/1 | 0.83 | 0.69 | 3424 | 3768 | 5 | good-fit | ok | Merge pull request #113 from tobbelobb/t3/fix-noop-payload-resume |
| 20da983feb | v2 c9af9758cc9c363ae274 | 2026-11-18T18:17 | 1/1 | 0.83 | 0.69 | 3424 | 3768 | 5 | good-fit | ok | Merge pull request #109 from tobbelobb/codex/autocal-benchmark-history-review |
| e4785901fa | v1 ec76c752d8af462b4731 | 2026-11-18T16:53 | 1/1 | 0.83 | 0.69 | 3424 | 3768 | 5 | good-fit | ok | Merge pull request #108 from tobbelobb/codex/autocal-benchmark-ci-history |
| 0623060e22 | v1 0b587a4e4d93452c8475 | 2026-11-18T11:48 | 1/1 | 0.83 | 0.69 | 3424 | 3768 | 5 | good-fit | ok (legacy) | Track autocal benchmark per machine and warn on regressions |
| ce4afd7eb4 | v1 b9de9a094b2533e0d106 | 2026-11-18T11:39 | 1/1 | 0.83 | 0.69 | 3424 | 3768 | 5 | good-fit | ok (legacy) | Merge pull request #101 from tobbelobb/t3/rrf-host-standstill-bookkeeping |
| 97091d345c | v1 c21f5a0573abd0c26274 | 2026-11-18T11:39 | 1/1 | 0.83 | 0.69 | 3424 | 3768 | 5 | good-fit | ok (legacy) | Merge pull request #100 from tobbelobb/t3/fix-ambient-layering-plan |
| 13433a9eb5 | v1 6a74e48c9553d96b8c4b | 2026-11-18T11:12 | 1/1 | 0.83 | 0.69 | 3424 | 3768 | 5 | good-fit | ok (legacy) | Keep one browser collector session across autocal sweeps |
| 99c8820d66 | v1 3babaac5eca17ab5d3e7 | 2026-11-18T10:28 | 1/1 | **1475.55 ▲** | **23.43 ▲** | **unavailable ▲** | **6564 ▲** | 4 | max-steps | ok (legacy) | Honor equal-strain collection in fresh HP5 bootstraps |
| 0652a47b95 | v1 a61526a74763ad13d597 | 2026-11-18T10:27 | 1/1 | **2.04 ▲** | 1.35 | 2493 | 2571 | 5 | good-fit | ok (legacy) | Read the spare HP5 encoder during ordinary sweep motion |
| 6826087176 | v1 346165a8bd745e2dae03 | 2026-11-17T16:57 | 1/1 | **1.36 ▲** | **1.55 ▲** | 3972 | 4705 | 6 | good-fit | ok (legacy) | Use HP5 spare ranges throughout calibration and stop after agreeing good fits |
| 089a7ad371 | v1 568c589cea94c4a644ba | 2026-11-17T15:26 | 1/1 | 1.07 | 1.20 | **5173 ▲** | **8664 ▲** | 12 | stable-estimate | ok (legacy) | Measure the redundant HP5 line during profiled autocal sweeps |
| c2450975d7 | v1 5ae9f53f72b11bd72663 | 2026-11-17T11:00 | 1/1 | 1.25 | 2.67 | 4272 | 5868 | 11 | stable-estimate | ok (legacy) | Match firmware anchor workspaces and select gravity-side forward solutions |
| 77351be962 | v1 f541b8ab64f4f78d1648 | 2026-11-17T10:12 | 1/1 | 1.25 | **2.67 ▲** | **4272 ▲** | 5868 | 11 | stable-estimate | ok (legacy) | Correct HP5 per-pose stretch fitting and validate guarded forward transforms |
| f7b8845863 | v1 8a52a2153433e4ed4176 | 2026-11-17T09:19 | 1/1 | 1.64 | 1.36 | 3958 | 5843 | 11 | stable-estimate | ok (legacy) | Fix cable initialization, stream resets, layering edits and angle unwrap (#99) |
| 84645fdc2d | v1 d1436c98d410fb7d9833 | 2026-11-16T18:08 | 1/1 | 1.64 | 1.37 | 3958 | 5842 | 11 | stable-estimate | ok (legacy) | Rigid body render edges: name the polyline, allow prim paths |
| 0ba1b72250 | v1 bb55877f91c26ad12219 | 2026-11-16T16:52 | 1/1 | **1.64 ▲** | 1.37 | 3958 | 5842 | 11 | stable-estimate | ok (legacy) | Fix firmware flex force solvers, harden HP5 autocal planning, sync dev repos |
| e5593f4487 | v1 187dc29dfdab965ddc57 | 2026-11-16T15:39 | 1/1 | 1.39 | 3.26 | 3958 | 6174 | 12 | stable-estimate | ok (legacy) | Add square five-anchor Hangprinters with firmware print support |
| 876e22d2b0 | v1 f336cb2dc713594eabe5 | 2026-11-16T12:25 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Stop autocal when the estimate stops moving, keep sweeps clear of anchors, drop  |
| f0efe6cc21 | v1 a31cfb0222366b688875 | 2026-11-16T11:19 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Allow one motor step when checking that the drive reached a spool-reserve target |
| baf71e7224 | v1 897bbf122c2271370c8a | 2026-11-16T10:17 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Adds speed readout |
| 97971144ed | v1 642fea00172b9b509e6e | 2026-11-15T21:50 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Document measured workspace exploration and remove obsolete spread import |
| 5251f749b2 | v1 bd80b6d22db7eafc064e | 2026-11-15T17:36 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Verify commanded returns and abort collection on failed recovery |
| dfc0e3e3f4 | v1 a9486f4559fcbd64911d | 2026-11-15T17:23 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Learn safely rejected workspace probes and preserve feasible strain profiles |
| 8338be8f58 | v1 5bab62c4877c149b1c1d | 2026-11-15T16:54 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Probe later sweep points locally and account for reeving in force profiles |
| ecf052eba1 | v1 3178120a22d7554bc42a | 2026-11-15T16:26 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Scope reserve evidence to measured samples, intervals and preload |
| 6ab979c367 | v1 3c7636d8cafdda0482bb | 2026-11-15T16:16 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Explore successive measured workspace and verify spool reserve in production |
| 60efc2915f | v1 fd2a420aa57c26bbc8be | 2026-11-15T13:34 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Withdraw live terminal pilot and harden collection writes and interruption |
| a2f47d14fa | v1 1dda27e9f3d8cd0560d5 | 2026-11-15T13:06 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Pilot a common fresh terminal sweep for frozen candidate validation |
| 7038fa0502 | v1 87359169b10e44135418 | 2026-11-15T12:48 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Preserve interrupted status and update spool-search examples and checks |
| cbc8058185 | v1 90494bdd7af0799d4d3a | 2026-11-15T12:32 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Clarify that fit quality does not certify anchor accuracy |
| 129b50686c | v1 5cdef44dbbb40abce1bc | 2026-11-15T12:32 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Refuse unfinished bootstrap restarts and prevent mixed-model collection |
| e3568c086d | v1 8832325438b1c3fab5fd | 2026-11-15T12:16 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Add autocal sanity battery and baseline evidence |
| 3d41c608ab | v1 d9d3804716787dafabf9 | 2026-11-15T12:14 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Preserve measurement-model consistency and log final compensation decisions |
| 65e074796f | v1 45d621265f2cec2b95e0 | 2026-11-15T12:10 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Guard physical home correction with independent extension evidence |
| 2fbf80cbc7 | v1 cb1fc5a144eb60646521 | 2026-11-15T12:10 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Check rough geometry before equal-strain collection and preserve offset semantic |
| ae476f3339 | v1 a8c353f617bd594d1095 | 2026-11-15T11:13 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Measure Hangprinter sweeps at equal strain with a per-point sensor force |
| 0d700bade6 | v1 744b5c3dfe099376d9b0 | 2026-11-15T11:00 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Rank Hangprinter sweeps by position information so the planner shortens D |
| aae32d13a1 | v1 27e6f399ead3b527adee | 2026-11-15T10:50 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Run a point-based anchor fit beside the ellipse fit, with optional home length o |
| 1254ef00db | v1 cbce24a48e98400309aa | 2026-11-14T23:49 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Default simulated autocal to 20 cable solver iterations per catalogued scene |
| 8a00ceef1b | v1 dc2ec542315e2f632a8d | 2026-11-14T21:30 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Stop collection when a held motor drifts more than a full turn |
| 0cfc3a593a | v1 b91f8cb0f165000e1f46 | 2026-11-14T21:26 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Rebase browser motor commands on each bridge connection |
| 36cd39de18 | v1 51fc0feabe7c9619c998 | 2026-11-14T20:38 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Fix autocal timeout due to standstill bugfix in RRF |
| 3dd66bc678 | v1 89791f711ff1aaf59979 | 2026-11-13T19:23 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Add worn wheel bearings and an HP4 scene with them |
| aedacd999e | v1 a09368664bfc86792187 | 2026-11-13T15:06 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Verify cable stick/slip states against the solved step |
| 83de968add | v1 73336c1657363b67136a | 2026-11-13T12:46 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Balance moments in CubeCorners flex compensation |
| 89690122f8 | v1 364a847187410f7d066d | 2026-11-13T12:12 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | CubeCorners needs 5 solver iterations by default |
| 70d35ae6dd | v1 4a2c4b70c7e3c26190f5 | 2026-11-12T21:53 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Speed up Finish ASAP without changing physics results |
| 0579861185 | v1 83519b7dab37259265f7 | 2026-11-12T15:15 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Restyle hp-sim-3d with a graphite studio look and compact controls |
| 3bfd9fefc2 | v1 ecace39da6ab72fc0485 | 2026-11-12T13:51 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Use one HP4 substep and expose cable solver iterations |
| 6ee13986bf | v1 2966116659c05baa27c7 | 2026-11-12T13:30 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Select machine-specific physics substeps from the catalogue |
| 9f4351b9b6 | v1 8e00aad1680228445779 | 2026-11-12T12:53 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Preserve Hangprinter position across flex-mode changes |
| c73cdfaded | v1 79ea2d50d63cac112e86 | 2026-11-12T12:46 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Adds machine catalogue and defers research world selection |
| 3fcf618b23 | v1 2cccb80d6ab9a765efcc | 2026-11-12T12:33 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Fix firmware flex scaling and regenerate bundled motion streams |
| 8e2df52ba5 | v1 4f8fd37df7467a62e3ef | 2026-11-12T11:22 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Merge branch 'quality-monitor-missed-steps-and-perf' |
| b497fbab04 | v1 1e4d4ce3fd6213a5eae3 | 2026-11-12T10:21 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Merge pull request #94 from tobbelobb/remove-experimental-hp4-pinhole-gates |
| f5d4631ef2 | v1 91c6ea12ad4fb72163b0 | 2026-11-12T09:18 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Makes stepper motors stable at any holding torque; raises all scenes to 1 Nm |
| 50e826bf77 | v1 fc9ebd094d5e1d289e94 | 2026-11-11T22:29 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Uses lines-per-axis flex compensation and regenerates command files |
| 67d0e82c9f | v1 802fa8847aba31d78761 | 2026-11-11T21:06 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Updates print Quality Control feature |
| a136534500 | v1 4ba26c4e513dbd53d9dc | 2026-11-11T19:58 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Fixes some bugs. Let's motors yield whe we grab and drag the effector. |
| a92b6c45f0 | v1 cb3faebfb30a59fc1d21 | 2026-11-11T15:32 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Updates CableJoints with help of upstream implementation from Nvidia |
| bd779e93d2 | v1 d2f14db1908ae04c61fb | 2026-11-11T09:32 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Be more user friendly if user forgets to open gcode websocket in browser |
| 2739fb0404 | v1 c4fdd0b5549024026243 | 2026-11-11T08:38 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Merge pull request #92 from tobbelobb/t3/test-suite-weeding |
| 678f765911 | v1 c141c8dbdf1d5215c433 | 2026-11-06T21:28 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Fix projected encoder data selection and preserve autocal research |
| 1eaf01c1b0 | v1 a89042b4bf8c70db7762 | 2026-11-06T11:11 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Updates node version. |
| 087cdd180a | v1 00d556867efb4588d2e9 | 2026-11-05T22:16 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Merge branch 'research/bounded-research-assignment-ca60a579' into research/autoc |
| fbd2c74427 | v1 18c0644634339dec84ce | 2026-11-05T17:59 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Make cloud research sequential and recording failures non-fatal |
| 49c907a55e | v1 00ca24c0333b6c80b87c | 2026-11-04T18:25 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Merge pull request #86 from tobbelobb/codex/autocal-reliability-fixes |
| e8b520199b | v1 891a5077c85219ba938b | 2026-11-04T17:58 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Audits research program usefulness |

## hangprinter_5_pulley_reduced

| Commit | Fingerprint | Date | OK / runs | Accuracy | Precision | Converged | Total | Sweeps | Stop | Status | Subject |
|---|---|---|---:|---:|---:|---:|---:|---:|---|---|---|
| 34d659c3f5 | v2 62bafa6504c051994103 | 2026-12-30T17:51 | 1/1 | 1.34 | 1.76 | 728 | 738 | 7 | joint-validation | ok | Merge pull request #315 from tobbelobb/t3/hp5-stress-homing |
| eb7407d043 | v2 173575d70854d05feb0c | 2026-12-29T19:13 | 1/1 | 1.34 | 1.76 | 728 | 738 | 7 | joint-validation | ok | Merge pull request #313 from tobbelobb/t3/perfect-tracking-calibration-investiga |
| 976891a69a | v2 3b030696526f6b4ff269 | 2026-12-28T10:52 | 1/1 | 1.31 | 0.69 | 728 | 739 | 7 | joint-validation | ok | Merge pull request #311 from tobbelobb/t3/calibration-to-print |
| a52211216e | v2 20c876a1dc431fe0fcd7 | 2026-12-27T15:41 | 1/1 | 1.31 | 0.69 | 728 | 739 | 7 | joint-validation | ok | Merge pull request #310 from tobbelobb/t3/physics-gap-ranking |
| 6a33693c9a | v2 20c876a1dc431fe0fcd7 | 2026-12-27T15:40 | 1/1 | 1.31 | 0.69 | 728 | 739 | 7 | joint-validation | ok | Merge pull request #309 from tobbelobb/t3/collector-stop-and-gap-ranking |
| e0f08a5c11 | v2 8f25422a7ffbd92ab88f | 2026-12-27T12:10 | 1/1 | 1.31 | 0.69 | 728 | 739 | 7 | joint-validation | ok | Merge pull request #308 from tobbelobb/t3/autocal-shared-range-model |
| 2965e8cca9 | v2 59226a317c000a2091c8 | 2026-12-27T10:50 | 1/1 | 1.31 | 0.69 | 728 | 739 | 7 | joint-validation | ok | Merge pull request #306 from tobbelobb/t3/rrf-motion-memory |
| 0531261ed1 | v2 d1add53a4dad2800457b | 2026-12-27T07:51 | 1/1 | 1.31 | 0.69 | 728 | 739 | 7 | joint-validation | ok | Merge PR #304 into landing/pr-295-307 |
| bcda08e79e | v2 106dc6cf3d5ac90d8492 | 2026-12-27T07:15 | 1/1 | 1.31 | 0.69 | 728 | 739 | 7 | joint-validation | ok | Merge pull request #298 from tobbelobb/t3/autocal-probe-modules |
| c160b7a149 | v2 8b81731a2495215ad4e3 | 2026-12-27T07:14 | 1/1 | 1.31 | 0.69 | 728 | 739 | 7 | joint-validation | ok | Merge pull request #297 from tobbelobb/t3/simulator-physics-modules |
| dd5742196a | v2 2da037d90a7ad8b4ff37 | 2026-12-27T07:14 | 1/1 | 1.31 | 0.69 | 728 | 739 | 7 | joint-validation | ok | Merge pull request #296 from tobbelobb/t3/portable-kinematics |
| 4b20892361 | v2 e3a012017ed86c279024 | 2026-12-26T13:52 | 1/1 | 1.31 | 0.69 | 728 | 739 | 7 | joint-validation | ok | Merge pull request #294 from tobbelobb/t3/cross-boundary-invariants |
| 01ee9ab22f | v2 94bd0dbf7e26642ccc63 | 2026-12-26T09:03 | 1/1 | 0.56 | 0.59 | 759 | 770 | 7 | joint-validation | ok | Keep both clay printing downloads available on Pages from the pinned release |
| 914cd565b6 | v2 94bd0dbf7e26642ccc63 | 2026-12-26T08:59 | 1/1 | 0.56 | 0.59 | 759 | 770 | 7 | joint-validation | ok | Publish the tested simulator and physics dashboard directly to Pages with compre |
| bca131c3f1 | v2 94bd0dbf7e26642ccc63 | 2026-12-25T23:18 | 1/1 | 0.56 | 0.59 | 759 | 770 | 7 | joint-validation | ok | Verify slim checkout assets and builds, preserve physics history and test the st |
| 2d8e274107 | v2 94bd0dbf7e26642ccc63 | 2026-12-25T22:31 | 1/1 | 0.56 | 0.59 | 759 | 770 | 7 | joint-validation | ok | Slim repo, generate physics map, and add fast T0 semantic invariants |
| 299282320e | v2 94bd0dbf7e26642ccc63 | 2026-12-25T09:01 | 1/1 | 0.56 | 0.59 | 759 | 770 | 7 | joint-validation | ok | Merge pull request #292 from tobbelobb/t3/calibrated-copacabana-headline |
| 8de729141b | v2 94bd0dbf7e26642ccc63 | 2026-12-24T22:37 | 1/1 | 0.56 | 0.59 | 759 | 770 | 7 | joint-validation | ok | Merge pull request #291 from tobbelobb/t3/bake-scene-lifts-into-usda |
| c1a3ab2913 | v2 a3655800efaaee972add | 2026-12-24T20:37 | 1/1 | 0.57 | 0.59 | 757 | 768 | 7 | joint-validation | ok | Merge pull request #290 from tobbelobb/t3/slideprinter-rest-on-bed |
| cbde4809b6 | v2 8c661978caa9d43ba075 | 2026-12-24T14:30 | 1/1 | 0.57 | 0.59 | 757 | 768 | 7 | joint-validation | ok | Merge pull request #279 from tobbelobb/t3/compile-gcode-default-machine |
| cb44447cdc | v2 8c661978caa9d43ba075 | 2026-12-24T14:25 | 1/1 | 0.57 | 0.59 | 757 | 768 | 7 | joint-validation | ok | Merge pull request #284 from tobbelobb/t3/realistic-odrive-servos |
| c256099b60 | v2 ad45902f3151b8dfec82 | 2026-12-24T14:24 | 1/1 | 0.74 | 0.51 | 743 | 753 | 7 | joint-validation | ok | Merge pull request #283 from tobbelobb/t3/realistic-stepper-odrive-motors |
| f035dfe210 | v2 66f737e9619e15dc7f5b | 2026-12-24T14:23 | 1/1 | 0.74 | 0.51 | 743 | 753 | 7 | joint-validation | ok | Merge pull request #281 from tobbelobb/t3/interpolate-spool-motor-target |
| a6facde361 | v2 4b2cc5c5f35f88d2e4e1 | 2026-12-24T14:23 | 1/1 | 0.74 | 0.51 | 743 | 753 | 7 | joint-validation | ok | Merge pull request #282 from tobbelobb/t3/fix-homing-buildup-exact-root |
| ac74dae6cc | v2 88c16dddc7d0fafa608a | 2026-12-23T10:48 | 1/1 | 0.74 | 0.51 | 743 | 753 | 7 | joint-validation | ok | Merge pull request #274 from tobbelobb/t3/line-bed-short-rule |
| a2f0691a2d | v2 e91ccab391daeb180e68 | 2026-12-23T10:29 | 1/1 | 0.74 | 0.51 | 743 | 753 | 7 | joint-validation | ok | Merge pull request #271 from tobbelobb/t3/line-collision-bed-reach |
| fb4be8425d | v2 1ff0fbcf50c207830898 | 2026-12-23T10:28 | 1/1 | 0.74 | 0.51 | 743 | 753 | 7 | joint-validation | ok | Merge pull request #270 from tobbelobb/t3/line-collision-prints-solver |
| 5302fed099 | v2 8d8046ce34b863546cd1 | 2026-12-23T10:27 | 1/1 | 0.74 | 0.51 | 743 | 753 | 7 | joint-validation | ok | Merge pull request #273 from tobbelobb/t3/fewer-trip-wires |
| 0e96e5b4d7 | v2 8d8046ce34b863546cd1 | 2026-12-23T10:20 | 1/1 | 0.74 | 0.51 | 743 | 753 | 7 | joint-validation | ok | Merge pull request #268 from tobbelobb/t3/line-collision-prints-visual |
| 4fcd25ed79 | v2 be4037047964a9e79715 | 2026-12-23T10:18 | 1/1 | 0.74 | 0.51 | 743 | 753 | 7 | joint-validation | ok | Merge pull request #267 from tobbelobb/t3/line-collision-solver-visuals |
| 2e3f257419 | v2 506cb20df13b355ce694 | 2026-12-23T10:04 | 1/1 | 0.74 | 0.51 | 743 | 753 | 7 | joint-validation | ok | Merge pull request #272 from tobbelobb/ci/parallel-homing |
| ddc085bce8 | v2 506cb20df13b355ce694 | 2026-12-23T09:13 | 1/1 | 0.74 | 0.51 | 743 | 753 | 7 | joint-validation | ok | Merge pull request #266 from tobbelobb/perf/realistic-lines |
| 0c3cd7a883 | v2 c6dbf8f089e41f21f57a | 2026-12-22T21:38 | 1/1 | 0.74 | 0.51 | 743 | 753 | 7 | joint-validation | ok | Merge pull request #262 from tobbelobb/feat/strain-storage-tuning |
| b193ccd198 | v2 e0375f1c7f59bbd81982 | 2026-12-22T19:04 | 1/1 | 0.74 | 0.51 | 743 | 753 | 7 | joint-validation | ok | Merge pull request #260 from tobbelobb/chore/silence-coderabbit |
| e6230e1fa1 | v2 e0375f1c7f59bbd81982 | 2026-12-22T19:02 | 1/1 | 0.74 | 0.51 | 743 | 753 | 7 | joint-validation | ok | Merge pull request #259 from tobbelobb/fix/footguns |
| 2dc52674c0 | v2 7f66c4169a7f2e60c090 | 2026-12-22T18:09 | 1/1 | 0.74 | 0.51 | 743 | 753 | 7 | joint-validation | ok | Merge pull request #257 from tobbelobb/feat/g28-torque-homing |
| 373fdc583e | v2 0b575742114fc3c15575 | 2026-12-22T14:40 | 1/1 | 0.74 | 0.51 | 743 | 753 | 7 | joint-validation | ok | Merge pull request #256 from tobbelobb/feat/skipped-step-voice |
| 9190bb8122 | v2 0b575742114fc3c15575 | 2026-12-22T14:40 | 1/1 | 0.74 | 0.51 | 743 | 753 | 7 | joint-validation | ok | Merge pull request #255 from tobbelobb/fix/startup-line-tension |
| 33a8c33cd3 | v2 8af7aa0014d299047259 | 2026-12-22T13:55 | 1/1 | 0.74 | 0.51 | 743 | 753 | 7 | joint-validation | ok | Merge pull request #254 from tobbelobb/fix/hp4-junction-speed |
| 167983ec1a | v2 bdbfc9b7a281a2d770c9 | 2026-12-22T13:27 | 1/1 | 0.74 | 0.51 | 743 | 753 | 7 | joint-validation | ok | Merge pull request #252 from tobbelobb/ci/left-shift-tests |
| 69214017e7 | v2 d2afd9a5177183433c21 | 2026-12-22T11:34 | 1/1 | 0.74 | 0.51 | 743 | 753 | 7 | joint-validation | ok | Merge pull request #249 from tobbelobb/ci/fast-static-analysis |
| b6ce72ec86 | v2 765d118d6b267bf1b1ca | 2026-12-22T11:33 | 1/1 | 0.74 | 0.51 | 743 | 753 | 7 | joint-validation | ok | Merge pull request #250 from tobbelobb/fix/rrf-disconnect-crash |
| 3cddb543dd | v2 398e0d8b872c2c7386ab | 2026-12-22T11:27 | 1/1 | 0.74 | 0.51 | 743 | 753 | 7 | joint-validation | ok | Merge pull request #248 from tobbelobb/fix/rrf-host-and-compile-minor |
| 78cbf68ec0 | v2 60a1b51158b449777dd4 | 2026-12-22T11:15 | 1/1 | 0.74 | 0.51 | 743 | 753 | 7 | joint-validation | ok | Merge pull request #247 from tobbelobb/fix/contact-and-app-minor |
| 494e981242 | v2 318c586c49e125f96eed | 2026-12-22T11:03 | 1/1 | 0.75 | 0.51 | 741 | 752 | 7 | joint-validation | ok | Merge pull request #246 from tobbelobb/fix/firmware-playback-gaps |
| 32fec61cbf | v2 42973deb11e8b507127c | 2026-12-22T10:54 | 1/1 | 0.75 | 0.51 | 741 | 752 | 7 | joint-validation | ok | Merge pull request #245 from tobbelobb/fix/autocal-apply-safeguards |
| ef5e632713 | v2 8f5d3acc57790a1ccbfb | 2026-12-22T10:54 | 1/1 | 0.75 | 0.51 | 741 | 752 | 7 | joint-validation | ok | Merge pull request #244 from tobbelobb/fix/app-asap-replay-trace |
| 1e72da72bf | v2 8f5d3acc57790a1ccbfb | 2026-12-22T10:54 | 1/1 | 0.75 | 0.51 | 741 | 752 | 7 | joint-validation | ok | Merge pull request #243 from tobbelobb/fix/klipper-idle-wrap |
| 2a733420d4 | v2 30ada4bcbbc537ab4590 | 2026-12-22T10:53 | 1/1 | 0.75 | 0.51 | 741 | 752 | 7 | joint-validation | ok | Merge pull request #242 from tobbelobb/fix/rrf-live-long-moves |
| e9d70a725e | v2 1156fe97839d914ce3cd | 2026-12-22T10:53 | 1/1 | 0.75 | 0.51 | 741 | 752 | 7 | joint-validation | ok | Merge pull request #241 from tobbelobb/fix/layered-spool-drift |
| 30f348f677 | v2 8eeb20eff82e9a23d0eb | 2026-12-22T10:38 | 1/1 | 0.75 | 0.51 | 741 | 752 | 7 | joint-validation | ok | Adds config for the auto gemini code assist thing. Don't review by default... |
| 417356c6ce | v2 8eeb20eff82e9a23d0eb | 2026-12-22T10:32 | 1/1 | 0.75 | 0.51 | 741 | 752 | 7 | joint-validation | ok | Adds .coderabbit.yaml |
| 120416e4c9 | v2 8eeb20eff82e9a23d0eb | 2026-12-22T10:30 | 1/1 | 0.75 | 0.51 | 741 | 752 | 7 | joint-validation | ok | Merge pull request #240 from tobbelobb/investigate/hp3-d-recovery |
| 2817abe508 | v2 2068432cc5ba72ef9d92 | 2026-12-22T09:56 | 1/1 | 0.75 | 0.51 | 741 | 752 | 7 | joint-validation | ok | Merge pull request #239 from tobbelobb/fix/hp3-print-side-contact |
| 65b18a3662 | v2 e53c99fe48d6d52a3e2e | 2026-12-21T15:38 | 1/1 | 0.75 | 0.51 | 741 | 752 | 7 | joint-validation | ok | Check bed clearance and cable geometry across all print installations |
| f3790c093d | v2 9ab1410ecb7a1e06b9f7 | 2026-12-21T15:02 | 1/1 | 0.75 | 0.51 | 741 | 752 | 7 | joint-validation | ok | Merge pull request #238 from tobbelobb/hangprinter-org-realistic-default |
| 80b51deeb4 | v2 9ab1410ecb7a1e06b9f7 | 2026-12-21T14:54 | 1/1 | 0.75 | 0.51 | 741 | 752 | 7 | joint-validation | ok | Merge pull request #237 from tobbelobb/t3/fix-unreviewed-main-commits |
| 1704980e60 | v2 ef5f4bde99a8850a8330 | 2026-12-21T13:45 | 1/1 | 0.75 | 0.51 | 741 | 752 | 7 | joint-validation | ok | Mount folded bearing holders and ceramic guides in the rigid frame to prevent fl |
| f3650962ae | v2 4fb0e7847828d00c854a | 2026-12-17T21:21 | 1/1 | 0.75 | 0.51 | 741 | 752 | 7 | joint-validation | ok | Unify Hangprinter pages, start the intro on request and pause the embedded simul |
| 774f98d38a | v2 18a97e990f2428924355 | 2026-12-17T19:07 | 1/1 | 0.75 | 0.51 | 741 | 752 | 7 | joint-validation | ok | Show Finish ASAP progress and let users cancel or reset multi-machine prints |
| 916bbcac12 | v2 59236d79e278baf33717 | 2026-12-15T22:53 | 1/1 | 0.75 | 0.51 | 741 | 752 | 7 | joint-validation | ok | Merge pull request #235 from tobbelobb/perf/feedback-latency |
| 4b7fba2ed2 | v2 59236d79e278baf33717 | 2026-12-15T21:47 | 1/1 | 0.75 | 0.51 | 741 | 752 | 7 | joint-validation | ok | Merge pull request #230 from tobbelobb/perf/share-autocal-verification |
| 4ae6ac7c98 | v2 59236d79e278baf33717 | 2026-12-15T21:45 | 1/1 | 0.75 | 0.51 | 741 | 752 | 7 | joint-validation | ok | Merge pull request #229 from tobbelobb/perf/empirical-verification-pillar1 |
| ae6b00229e | v2 d1e016b43273af7d8617 | 2026-12-15T21:35 | 1/1 | 0.75 | 0.53 | 745 | 755 | 7 | joint-validation | ok | Merge pull request #234 from tobbelobb/perf/ci-compiler-cache |
| 893e30203b | v2 d1e016b43273af7d8617 | 2026-12-15T21:33 | 1/1 | 0.75 | 0.53 | 745 | 755 | 7 | joint-validation | ok | Merge pull request #232 from tobbelobb/perf/verification-evidence |
| 69bf71b784 | v2 d1e016b43273af7d8617 | 2026-12-15T21:29 | 1/1 | 0.75 | 0.53 | 745 | 755 | 7 | joint-validation | ok | Merge pull request #233 from tobbelobb/perf/share-batch-builds |
| 18c73761cf | v2 44a2fa5a13048de7994e | 2026-12-15T21:06 | 1/1 | 0.75 | 0.53 | 745 | 755 | 7 | joint-validation | ok | Merge pull request #231 from tobbelobb/perf/recorded-fit-cost |
| 3e1d633867 | v2 e39092c82a7107046a74 | 2026-12-15T17:09 | 1/1 | 0.75 | 0.53 | 745 | 755 | 7 | joint-validation | ok | Merge pull request #225 from tobbelobb/consolidate/retire-ellipsoid-and-legacy-t |
| a41186c6b0 | v2 db1443a4bfad02a5f86a | 2026-12-15T16:55 | 1/1 | 0.75 | 0.53 | 745 | 755 | 7 | joint-validation | ok | Merge pull request #224 from tobbelobb/consolidate/slideprinter-in-joint-closure |
| 5bbc0e3c9b | v2 9056b8d43c6d5cecdca7 | 2026-12-15T16:36 | 1/1 | 0.75 | 0.53 | 745 | 755 | 7 | joint-validation | ok | Merge pull request #227 from tobbelobb/simplify/rrf-host-stubs-and-shims |
| f49b13cc1d | v2 fcc06c9acdfdd81c84b9 | 2026-12-15T12:43 | 1/1 | 0.75 | 0.53 | 745 | 755 | 7 | joint-validation | ok | Merge pull request #220 from tobbelobb/simplify/integrations-shared-layers |
| 01de6fefb1 | v2 16bd7cb3eb742f7e4163 | 2026-12-15T12:36 | 1/1 | 0.75 | 0.53 | 745 | 755 | 7 | joint-validation | ok | Merge pull request #222 from tobbelobb/simplify/autocal-control-js |
| 24391e1e6d | v2 9fa36534386aa49f6ad7 | 2026-12-15T12:30 | 1/1 | 0.75 | 0.53 | 745 | 755 | 7 | joint-validation | ok | Merge pull request #221 from tobbelobb/simplify/research-python-and-dashboard |
| d42dd07dc8 | v2 9fa36534386aa49f6ad7 | 2026-12-15T12:26 | 1/1 | 0.75 | 0.53 | 745 | 755 | 7 | joint-validation | ok | Merge pull request #213 from tobbelobb/simplify/klipper-unified-playback |
| f9ad17f1b4 | v2 ab222a2e833a590f6664 | 2026-12-15T12:22 | 1/1 | 0.75 | 0.53 | 745 | 755 | 7 | joint-validation | ok | Merge pull request #217 from tobbelobb/simplify/hp-sim-3d-app-and-scene-loader |
| bb6898003a | v2 1e304374ea8cceb082d8 | 2026-12-15T12:16 | 1/1 | 0.75 | 0.53 | 745 | 755 | 7 | joint-validation | ok | Merge pull request #216 from tobbelobb/simplify/scripts-python-and-rrf-host-dead |
| 69a56b3201 | v2 f846b0b4a090bea78ae4 | 2026-12-15T11:59 | 1/1 | 0.75 | 0.53 | 745 | 755 | 7 | joint-validation | ok | Merge pull request #214 from tobbelobb/simplify/src-js-dead-physics-and-render |
| 38b7c3709b | v2 f615c2b60779c57f6df2 | 2026-12-14T21:53 | 1/1 | 0.75 | 0.53 | 745 | 755 | 7 | joint-validation | ok | Merge pull request #212 from tobbelobb/audit/agent-instructions-and-guards |
| 05df543e35 | v2 9cc54665715185c11004 | 2026-12-14T16:24 | 1/1 | 0.75 | 0.53 | 745 | 755 | 7 | joint-validation | ok | Merge pull request #211 from tobbelobb/codex/spool-default-gates |
| 35d7d9945d | v2 e0e28b63b4767c57e308 | 2026-12-14T09:46 | 1/1 | 0.74 | 1.12 | 746 | 757 | 7 | joint-validation | ok | Merge pull request #210 from tobbelobb/autocal/halve-joint-calibration-time |
| 46c711ccc6 | v2 b87f133b8fe7aa379482 | 2026-12-13T23:17 | 1/1 | 0.48 | 0.13 | 1535 | 1575 | 7 | joint-validation | ok | Merge pull request #209 from tobbelobb/autocal/machine-time |
| afb32c6951 | v2 36e4cb754ae5d558216d | 2026-12-13T18:20 | 1/1 | 0.54 | 0.16 | 1655 | 1695 | 7 | joint-validation | ok | Merge pull request #208 from tobbelobb/autocal/joint-consolidation |
| 75f4ee368d | v2 7224d8fe507d1227b3f8 | 2026-12-13T17:14 | 1/1 | 0.54 | 0.16 | 1655 | 1695 | 7 | joint-validation | ok | Merge pull request #207 from tobbelobb/autocal/joint-default |
| 5479a4c401 | v2 70deedfbb44755bcde91 | 2026-12-13T02:17 | 1/1 | 0.51 | 1.15 | 2142 | 2438 | 5 | good-fit | ok | Merge pull request #206 from tobbelobb/autocal/joint-load-history |
| 8f8a40722b | v2 9e66c933a69a2b8c933d | 2026-12-13T00:34 | 1/1 | 0.51 | 1.15 | 2142 | 2438 | 5 | good-fit | ok | Merge pull request #205 from tobbelobb/autocal/sparse-joint-calibration |
| 20ad2c0c52 | v2 b48b33a0821966fa7a46 | 2026-12-12T15:29 | 1/1 | 0.51 | 1.15 | 2142 | 2438 | 5 | good-fit | ok | Merge pull request #204 from tobbelobb/research/sim-failure-hunt |
| 3449333f56 | v2 13ed2ad35c3c00ab45d0 | 2026-12-11T21:34 | 1/1 | 0.50 | 1.16 | 2141 | 2439 | 5 | good-fit | ok | Merge pull request #203 from tobbelobb/autocal/hardware-observations |
| 5a1f01b181 | v2 b01868d473f6e38884e5 | 2026-12-11T17:54 | 1/1 | 0.49 | 1.14 | 2253 | 2585 | 5 | good-fit | ok | Merge pull request #202 from tobbelobb/autocal/sweep-reliability |
| 12f6364be9 | v2 744619a9d2a9ac3bd805 | 2026-12-11T11:26 | 1/1 | 0.60 | 0.97 | 2255 | 2588 | 5 | good-fit | ok | Merge pull request #200 from tobbelobb/physics/hp3-autocal-regression |
| df232dd183 | v2 744619a9d2a9ac3bd805 | 2026-12-11T11:25 | 1/1 | 0.60 | 0.97 | 2255 | 2588 | 5 | good-fit | ok | Restricts research-program skill activation to explicit user driven invocations. |
| 3a48e2d43f | v2 744619a9d2a9ac3bd805 | 2026-12-11T11:13 | 1/1 | 0.60 | 0.97 | 2255 | 2588 | 5 | good-fit | ok | Merge pull request #199 from tobbelobb/refactor/named-packed-layout |
| d47d3d087a | v2 565503ff8185d5a6560a | 2026-12-11T10:36 | 1/1 | 0.60 | 0.97 | 2255 | 2588 | 5 | good-fit | ok | Merge pull request #197 from tobbelobb/docs/post-unified-solver-staleness |
| 08803f127a | v2 7b58fc6a72a82bc0e11d | 2026-12-11T10:30 | 1/1 | 0.60 | 0.97 | 2255 | 2588 | 5 | good-fit | ok | Merge pull request #198 from tobbelobb/tooling/reliable-research-workflows |
| d60e4cdb61 | v2 039069ca6db15e2307f1 | 2026-12-10T23:18 | 1/1 | 0.60 | 0.97 | 2255 | 2588 | 5 | good-fit | ok | Updates .gitignore |
| a6d10e8324 | v2 039069ca6db15e2307f1 | 2026-12-10T23:10 | 1/1 | **0.60 ▲** | **0.97 ▲** | 2255 | 2588 | 5 | good-fit | ok | Merge pull request #196 from tobbelobb/physics/unified-cable-solver |
| 2f337256aa | v2 f01e039a2c4994076dc5 | 2026-12-10T18:45 | 1/1 | 0.32 | 0.55 | 2276 | 2585 | 5 | good-fit | ok | Merge pull request #194 from tobbelobb/physics/coupled-cable-solve |
| fceed731f9 | v2 1680839d0217f7ad9e29 | 2026-12-10T13:07 | 1/1 | 0.32 | 0.55 | 2276 | 2585 | 5 | good-fit | ok | Merge pull request #193 from tobbelobb/autocal/stiffness-acceptance |
| 805c7c760f | v2 d7207dcbf6adca5c30c1 | 2026-12-10T12:26 | 1/1 | 0.32 | 0.55 | 2276 | 2585 | 5 | good-fit | ok | Merge pull request #192 from tobbelobb/autocal/shared-range-physics |
| 42bd07f7ab | v2 13dffbd6883707f04feb | 2026-12-10T11:40 | 1/1 | 0.32 | 0.55 | 2276 | 2585 | 5 | good-fit | ok | Merge pull request #190 from tobbelobb/physics/a16-scene-initialization |
| ce2e08d486 | v2 1191167c63165a33975e | 2026-12-10T09:42 | 1/1 | 0.64 | 0.81 | 2210 | 2538 | 5 | good-fit | ok | Merge pull request #189 from tobbelobb/physics/b1-matched-contact |
| 36dd731c5c | v2 ddec298496df2346a688 | 2026-12-10T08:47 | 1/1 | 0.64 | 0.81 | 2210 | 2538 | 5 | good-fit | ok | Merge pull request #187 from tobbelobb/physics/s5s6-material-payout |
| 3230f66195 | v2 7435322fc4c8dc73c13c | 2026-12-09T16:24 | 1/1 | 0.64 | 0.81 | 2210 | 2538 | 5 | good-fit | ok | Merge pull request #185 from tobbelobb/physics/m8x3-simulator-proximal-readings |
| b42c89999d | v2 0cc46ad2663c10175cf1 | 2026-12-09T10:37 | 1/1 | 0.51 | 1.12 | 2210 | 2536 | 5 | good-fit | ok | Merge pull request #179 from tobbelobb/physics/a3-force-station |
| 6938261567 | v2 7c8131cdd372540d6029 | 2026-12-08T22:07 | 1/1 | 0.51 | 1.12 | 2210 | 2536 | 5 | good-fit | ok | Increases Claude compaction limit from 200k to 400k |
| 8b01dd5667 | v2 7c8131cdd372540d6029 | 2026-12-08T22:05 | 1/1 | 0.51 | 1.12 | 2211 | 2534 | 5 | good-fit | ok | Update RRF and klipper submodule pointers to merged L1/L3/S4 tips |
| d12873c575 | v2 53f87420752731dcda0d | 2026-12-08T22:04 | 1/1 | 0.51 | 1.12 | 2211 | 2534 | 5 | good-fit | ok | Merge pull request #176 from tobbelobb/physics/l1-l3-s4-decoupling |
| 470ead23f7 | v2 3416ead20a596381f392 | 2026-12-08T15:26 | 1/1 | 0.51 | 1.05 | 2210 | 2535 | 5 | good-fit | ok | Merge pull request #174 from tobbelobb/physics/publish-dashboard-redirect |
| f4f39d1852 | v2 3416ead20a596381f392 | 2026-12-08T14:58 | 1/1 | 0.51 | 1.05 | 2211 | 2536 | 5 | good-fit | ok | Merge pull request #173 from tobbelobb/physics/dashboard-backfill |
| 49f5d048c7 | v2 3416ead20a596381f392 | 2026-12-08T14:17 | 1/1 | 0.51 | 1.05 | 2211 | 2536 | 5 | good-fit | ok | Merge pull request #172 from tobbelobb/physics/progress-dashboard |
| db4f74258e | v2 3416ead20a596381f392 | 2026-12-08T00:43 | 1/1 | 0.51 | 1.05 | 2210 | 2535 | 5 | good-fit | ok | Merge pull request #171 from tobbelobb/physics/s5-s6-winding-history |
| 092831d9d6 | v2 0d19e4f4f627bfd12a14 | 2026-12-06T11:31 | 1/1 | 0.51 | 1.05 | 2210 | 2535 | 5 | good-fit | ok | Merge pull request #168 from tobbelobb/physics/b1-numerical-contract |
| a691c7f12e | v2 48a5f02e92703d203cfb | 2026-12-06T11:01 | 1/1 | 0.51 | 1.05 | 2210 | 2535 | 5 | good-fit | ok | Merge pull request #169 from tobbelobb/maintenance/rrf-upstream-pins |
| c71ff0b7cf | v2 ecc74db7c0091063a557 | 2026-12-06T01:50 | 1/1 | 0.51 | 1.05 | 2210 | 2535 | 5 | good-fit | ok | Merge pull request #167 from tobbelobb/physics/b1-sheave-transmission |
| c433ef5674 | v2 c7cc646a242a9f8acf36 | 2026-12-05T14:22 | 1/1 | 0.51 | 1.05 | 2210 | 2535 | 5 | good-fit | ok | Merge pull request #166 from tobbelobb/physics/force-observation-contract |
| 5a22b7c199 | v2 de4a7a692e12f81b420a | 2026-12-04T15:47 | 1/1 | 0.51 | 1.05 | 2210 | 2535 | 5 | good-fit | ok | Merge pull request #164 from tobbelobb/physics/completion-dashboard |
| ac38ea2432 | v2 de4a7a692e12f81b420a | 2026-12-04T11:40 | 1/1 | 0.51 | 1.05 | 2210 | 2535 | 5 | good-fit | ok | Merge pull request #158 from tobbelobb/cdpr/shared-kinematics-contract |
| bd4861260e | v2 de4a7a692e12f81b420a | 2026-12-04T10:39 | 1/1 | 0.51 | 1.05 | 2210 | 2535 | 5 | good-fit | ok | Merge pull request #157 from tobbelobb/fix/rrf-host-file-completion |
| 9d64034fda | v2 98d423f87c0190ccbab0 | 2026-12-03T21:56 | 1/1 | 0.51 | 1.05 | 2210 | 2535 | 5 | good-fit | ok | Merge pull request #155 from tobbelobb/cdpr/line-transforms |
| 65634fb572 | v2 f55173e6a672d348fa11 | 2026-12-03T19:29 | 1/1 | 0.51 | 1.05 | 2210 | 2535 | 5 | good-fit | ok | Merge pull request #153 from tobbelobb/physics/darus4614-circular-path |
| d2837111e1 | v2 f55173e6a672d348fa11 | 2026-12-03T18:39 | 1/1 | 0.51 | 1.05 | 2210 | 2535 | 5 | good-fit | ok | Merge pull request #154 from tobbelobb/docs/research-mcp-discovery |
| aeb9326099 | v2 f55173e6a672d348fa11 | 2026-12-03T18:02 | 1/1 | 0.51 | 1.05 | 2210 | 2535 | 5 | good-fit | ok | Merge pull request #152 from tobbelobb/t3/native-physics-generation-gc |
| d0e7d41004 | v2 49e8cf4d44d9ac2e5ba7 | 2026-12-03T16:47 | 1/1 | 0.51 | 1.05 | 2210 | 2535 | 5 | good-fit | ok | Merge pull request #151 from tobbelobb/t3/shift-left-autocal-ci |
| e99b0a154f | v2 00167fcdaa9aeb404386 | 2026-12-03T13:20 | 1/1 | 0.51 | 1.05 | 2210 | 2535 | 5 | good-fit | ok | Merge pull request #149 from tobbelobb/physics/top-three-asymmetries |
| 38a1254ec8 | v2 ae1340e65273a357d64a | 2026-12-02T20:52 | 1/1 | 1.24 | 0.53 | 2705 | 3009 | 6 | good-fit | ok | Adds research md files ownership plan to OSSIFICATION.md |
| 62d5dadc8b | v2 ae1340e65273a357d64a | 2026-12-02T20:48 | 1/1 | 1.24 | 0.53 | 2705 | 3009 | 6 | good-fit | ok | Some cleanup |
| e5fdb878f9 | v2 4200311946d25f140535 | 2026-12-02T08:31 | 1/1 | 1.24 | 0.53 | 2705 | 3009 | 6 | good-fit | ok | hangprinter.org/resources: hp-sim -> hp-sim5 |
| 1bb6fcc469 | v2 4200311946d25f140535 | 2026-12-02T08:30 | 1/1 | 1.24 | 0.53 | 2705 | 3009 | 6 | good-fit | ok | Merge pull request #145 from tobbelobb/t3/explicit-stream-origin |
| ba8da22b6e | v2 acb761a0c160fd4aa76a | 2026-12-02T07:03 | 1/1 | 1.24 | 0.53 | 2705 | 3009 | 6 | good-fit | ok | Merge pull request #146 from tobbelobb/autocal/timeseries-compliance-sysid |
| 035ae5c91c | v2 922c16b9e00324278332 | 2026-12-01T09:11 | 1/1 | 1.24 | 0.69 | 2764 | 3085 | 6 | good-fit | ok | Merge pull request #144 from tobbelobb/autocal/compliance-feedback |
| a935e89fe7 | v2 922c16b9e00324278332 | 2026-12-01T09:08 | 1/1 | 1.24 | 0.69 | 2764 | 3085 | 6 | good-fit | ok | Merge pull request #143 from tobbelobb/autocal/compliance-feedback |
| 262171dfab | v2 4c9501367f96eab6220b | 2026-11-30T19:52 | 1/1 | 1.24 | 0.70 | 2764 | 3085 | 6 | good-fit | ok | Merge pull request #142 from tobbelobb/fix/hp5-profiled-bootstrap |
| 723b0646e6 | v2 dac7d4f1993a31b0a792 | 2026-11-20T11:17 | 1/1 | 1.30 | 1.20 | 3962 | 4672 | 6 | good-fit | ok | Merge pull request #120 from tobbelobb/t3/autocal-logging-format |
| 923c2baaa0 | v2 8222d194fb8522fdfff0 | 2026-11-19T14:17 | 1/1 | 1.30 | 1.19 | 3963 | 4673 | 6 | good-fit | ok | Replaces ellipse fit with point fit |
| 73a826d1c6 | v2 9f8d355b6e49c9c5845a | 2026-11-18T23:25 | 1/1 | 1.31 | 1.17 | 3961 | 4671 | 6 | good-fit | ok | Publish illustrated HP4 autocalibration hardware research note |
| cc13e84df0 | v2 9f8d355b6e49c9c5845a | 2026-11-18T23:19 | 1/1 | 1.31 | 1.17 | 3961 | 4671 | 6 | good-fit | ok | Merge pull request #118 from tobbelobb/t3/fix-native-recording-scene-content |
| e0b0999401 | v2 9f8d355b6e49c9c5845a | 2026-11-18T23:19 | 1/1 | 1.31 | 1.17 | 3961 | 4671 | 6 | good-fit | ok | Merge pull request #111 from tobbelobb/autocal-simpler-ranking-and-score |
| c067590e8a | v2 73dd3187ee4a4d433fe6 | 2026-11-18T23:18 | 1/1 | 1.45 | 1.17 | 3961 | 4671 | 6 | good-fit | ok | Merge pull request #119 from tobbelobb/hp4-roll-slack-parallel-lines |
| 7a1b0e84c1 | v2 e461e15ee118b9f2a873 | 2026-11-18T21:19 | 1/1 | 2.57 | 0.63 | 4133 | 4202 | 6 | good-fit | ok | Merge pull request #117 from tobbelobb/t3/fix-worker-quality-history-timing |
| d0bcec359b | v2 fdb5882b6936f53ddb36 | 2026-11-18T21:18 | 1/1 | 2.57 | 0.63 | 4133 | 4202 | 6 | good-fit | ok | Merge pull request #116 from tobbelobb/t3/fix-length-telemetry |
| f0f14274f1 | v2 27a3b76de8c462d1f830 | 2026-11-18T21:17 | 1/1 | 2.57 | 0.63 | 4132 | 4201 | 6 | good-fit | ok | Merge pull request #115 from tobbelobb/t3/fix-reset-recording-generations |
| f373f1f010 | v2 27a3b76de8c462d1f830 | 2026-11-18T21:17 | 1/1 | 2.57 | 0.63 | 4133 | 4202 | 6 | good-fit | ok | Merge pull request #114 from tobbelobb/t3/isolate-recorder-failures |
| f2be134944 | v2 494a309671e53c1297b9 | 2026-11-18T21:16 | 1/1 | 2.57 | 0.63 | 4132 | 4201 | 6 | good-fit | ok | Merge pull request #113 from tobbelobb/t3/fix-noop-payload-resume |
| 20da983feb | v2 1a2005fcdd1766204c2c | 2026-11-18T18:17 | 1/1 | 2.57 | 0.63 | 4133 | 4202 | 6 | good-fit | ok | Merge pull request #109 from tobbelobb/codex/autocal-benchmark-history-review |
| e4785901fa | v1 cd2405c0977da2d289d1 | 2026-11-18T16:53 | 1/1 | 2.57 | 0.63 | 4133 | 4202 | 6 | good-fit | ok | Merge pull request #108 from tobbelobb/codex/autocal-benchmark-ci-history |
| 0623060e22 | v1 575da6ac75202ecb3332 | 2026-11-18T11:48 | 1/1 | 2.57 | 0.63 | 4130 | 4200 | 6 | good-fit | ok (legacy) | Track autocal benchmark per machine and warn on regressions |
| ce4afd7eb4 | v1 6ce673e6678886210219 | 2026-11-18T11:39 | 1/1 | 2.57 | 0.63 | 4130 | 4200 | 6 | good-fit | ok (legacy) | Merge pull request #101 from tobbelobb/t3/rrf-host-standstill-bookkeeping |
| 97091d345c | v1 d93dfc90f859c80d5de6 | 2026-11-18T11:39 | 1/1 | 2.57 | 0.63 | 4130 | 4200 | 6 | good-fit | ok (legacy) | Merge pull request #100 from tobbelobb/t3/fix-ambient-layering-plan |
| 13433a9eb5 | v1 1cd7910f8a2ebc2d00f4 | 2026-11-18T11:12 | 1/1 | 2.57 | 0.63 | 4130 | 4200 | 6 | good-fit | ok (legacy) | Keep one browser collector session across autocal sweeps |
| 99c8820d66 | v1 96f1056652ec1c8a6c20 | 2026-11-18T10:28 | 1/1 | 2.57 | 0.62 | **4130 ▲** | **4200 ▲** | 6 | good-fit | ok (legacy) | Honor equal-strain collection in fresh HP5 bootstraps |
| 0652a47b95 | v1 0c2016d2cc94f54a3d76 | 2026-11-18T10:27 | 1/1 | **2.38 ▲** | 0.75 | 2787 | 2862 | 6 | good-fit | ok (legacy) | Read the spare HP5 encoder during ordinary sweep motion |
| 6826087176 | v1 5e86bcf81da7ed00cd3d | 2026-11-17T16:57 | 1/1 | 1.64 | 0.88 | 3381 | 4583 | 6 | good-fit | ok (legacy) | Use HP5 spare ranges throughout calibration and stop after agreeing good fits |
| 089a7ad371 | v1 a2de0250610fb2db49b9 | 2026-11-17T15:26 | 0/1 | – | – | – | – | – |  | step-cap (legacy) | Measure the redundant HP5 line during profiled autocal sweeps |
| c2450975d7 | v1 1bedf42d45b134624b30 | 2026-11-17T11:00 | 1/1 | 2.36 | 0.78 | unavailable | 4640 | 7 | stable-estimate | ok (legacy) | Match firmware anchor workspaces and select gravity-side forward solutions |
| 77351be962 | v1 d8c796bb411368602015 | 2026-11-17T10:12 | 1/1 | 2.36 | 0.78 | **unavailable ▲** | 4640 | 7 | stable-estimate | ok (legacy) | Correct HP5 per-pose stretch fitting and validate guarded forward transforms |
| f7b8845863 | v1 877cc3575f4299d83885 | 2026-11-17T09:19 | 1/1 | 2.33 | 1.99 | 4816 | 6879 | 15 | patience | ok (legacy) | Fix cable initialization, stream resets, layering edits and angle unwrap (#99) |
| 84645fdc2d | v1 2890422232ba787651ad | 2026-11-16T18:08 | 1/1 | 2.33 | 2.04 | 4820 | 6885 | 15 | patience | ok (legacy) | Rigid body render edges: name the polyline, allow prim paths |
| 0ba1b72250 | v1 bf3a7498916bcfcb5254 | 2026-11-16T16:52 | 1/1 | 2.33 | **2.04 ▲** | 4820 | 6885 | 15 | patience | ok (legacy) | Fix firmware flex force solvers, harden HP5 autocal planning, sync dev repos |
| e5593f4487 | v1 f085b094d29540e67971 | 2026-11-16T15:39 | 1/1 | 2.35 | 1.16 | 4819 | 6912 | 15 | patience | ok (legacy) | Add square five-anchor Hangprinters with firmware print support |
| 876e22d2b0 | v1 f336cb2dc713594eabe5 | 2026-11-16T12:25 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Stop autocal when the estimate stops moving, keep sweeps clear of anchors, drop  |
| f0efe6cc21 | v1 a31cfb0222366b688875 | 2026-11-16T11:19 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Allow one motor step when checking that the drive reached a spool-reserve target |
| baf71e7224 | v1 897bbf122c2271370c8a | 2026-11-16T10:17 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Adds speed readout |
| 97971144ed | v1 642fea00172b9b509e6e | 2026-11-15T21:50 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Document measured workspace exploration and remove obsolete spread import |
| 5251f749b2 | v1 bd80b6d22db7eafc064e | 2026-11-15T17:36 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Verify commanded returns and abort collection on failed recovery |
| dfc0e3e3f4 | v1 a9486f4559fcbd64911d | 2026-11-15T17:23 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Learn safely rejected workspace probes and preserve feasible strain profiles |
| 8338be8f58 | v1 5bab62c4877c149b1c1d | 2026-11-15T16:54 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Probe later sweep points locally and account for reeving in force profiles |
| ecf052eba1 | v1 3178120a22d7554bc42a | 2026-11-15T16:26 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Scope reserve evidence to measured samples, intervals and preload |
| 6ab979c367 | v1 3c7636d8cafdda0482bb | 2026-11-15T16:16 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Explore successive measured workspace and verify spool reserve in production |
| 60efc2915f | v1 fd2a420aa57c26bbc8be | 2026-11-15T13:34 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Withdraw live terminal pilot and harden collection writes and interruption |
| a2f47d14fa | v1 1dda27e9f3d8cd0560d5 | 2026-11-15T13:06 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Pilot a common fresh terminal sweep for frozen candidate validation |
| 7038fa0502 | v1 87359169b10e44135418 | 2026-11-15T12:48 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Preserve interrupted status and update spool-search examples and checks |
| cbc8058185 | v1 90494bdd7af0799d4d3a | 2026-11-15T12:32 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Clarify that fit quality does not certify anchor accuracy |
| 129b50686c | v1 5cdef44dbbb40abce1bc | 2026-11-15T12:32 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Refuse unfinished bootstrap restarts and prevent mixed-model collection |
| e3568c086d | v1 8832325438b1c3fab5fd | 2026-11-15T12:16 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Add autocal sanity battery and baseline evidence |
| 3d41c608ab | v1 d9d3804716787dafabf9 | 2026-11-15T12:14 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Preserve measurement-model consistency and log final compensation decisions |
| 65e074796f | v1 45d621265f2cec2b95e0 | 2026-11-15T12:10 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Guard physical home correction with independent extension evidence |
| 2fbf80cbc7 | v1 cb1fc5a144eb60646521 | 2026-11-15T12:10 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Check rough geometry before equal-strain collection and preserve offset semantic |
| ae476f3339 | v1 a8c353f617bd594d1095 | 2026-11-15T11:13 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Measure Hangprinter sweeps at equal strain with a per-point sensor force |
| 0d700bade6 | v1 744b5c3dfe099376d9b0 | 2026-11-15T11:00 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Rank Hangprinter sweeps by position information so the planner shortens D |
| aae32d13a1 | v1 27e6f399ead3b527adee | 2026-11-15T10:50 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Run a point-based anchor fit beside the ellipse fit, with optional home length o |
| 1254ef00db | v1 cbce24a48e98400309aa | 2026-11-14T23:49 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Default simulated autocal to 20 cable solver iterations per catalogued scene |
| 8a00ceef1b | v1 dc2ec542315e2f632a8d | 2026-11-14T21:30 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Stop collection when a held motor drifts more than a full turn |
| 0cfc3a593a | v1 b91f8cb0f165000e1f46 | 2026-11-14T21:26 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Rebase browser motor commands on each bridge connection |
| 36cd39de18 | v1 51fc0feabe7c9619c998 | 2026-11-14T20:38 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Fix autocal timeout due to standstill bugfix in RRF |
| 3dd66bc678 | v1 89791f711ff1aaf59979 | 2026-11-13T19:23 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Add worn wheel bearings and an HP4 scene with them |
| aedacd999e | v1 a09368664bfc86792187 | 2026-11-13T15:06 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Verify cable stick/slip states against the solved step |
| 83de968add | v1 73336c1657363b67136a | 2026-11-13T12:46 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Balance moments in CubeCorners flex compensation |
| 89690122f8 | v1 364a847187410f7d066d | 2026-11-13T12:12 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | CubeCorners needs 5 solver iterations by default |
| 70d35ae6dd | v1 4a2c4b70c7e3c26190f5 | 2026-11-12T21:53 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Speed up Finish ASAP without changing physics results |
| 0579861185 | v1 83519b7dab37259265f7 | 2026-11-12T15:15 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Restyle hp-sim-3d with a graphite studio look and compact controls |
| 3bfd9fefc2 | v1 ecace39da6ab72fc0485 | 2026-11-12T13:51 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Use one HP4 substep and expose cable solver iterations |
| 6ee13986bf | v1 2966116659c05baa27c7 | 2026-11-12T13:30 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Select machine-specific physics substeps from the catalogue |
| 9f4351b9b6 | v1 8e00aad1680228445779 | 2026-11-12T12:53 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Preserve Hangprinter position across flex-mode changes |
| c73cdfaded | v1 79ea2d50d63cac112e86 | 2026-11-12T12:46 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Adds machine catalogue and defers research world selection |
| 3fcf618b23 | v1 2cccb80d6ab9a765efcc | 2026-11-12T12:33 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Fix firmware flex scaling and regenerate bundled motion streams |
| 8e2df52ba5 | v1 4f8fd37df7467a62e3ef | 2026-11-12T11:22 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Merge branch 'quality-monitor-missed-steps-and-perf' |
| b497fbab04 | v1 1e4d4ce3fd6213a5eae3 | 2026-11-12T10:21 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Merge pull request #94 from tobbelobb/remove-experimental-hp4-pinhole-gates |
| f5d4631ef2 | v1 91c6ea12ad4fb72163b0 | 2026-11-12T09:18 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Makes stepper motors stable at any holding torque; raises all scenes to 1 Nm |
| 50e826bf77 | v1 fc9ebd094d5e1d289e94 | 2026-11-11T22:29 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Uses lines-per-axis flex compensation and regenerates command files |
| 67d0e82c9f | v1 802fa8847aba31d78761 | 2026-11-11T21:06 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Updates print Quality Control feature |
| a136534500 | v1 4ba26c4e513dbd53d9dc | 2026-11-11T19:58 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Fixes some bugs. Let's motors yield whe we grab and drag the effector. |
| a92b6c45f0 | v1 cb3faebfb30a59fc1d21 | 2026-11-11T15:32 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Updates CableJoints with help of upstream implementation from Nvidia |
| bd779e93d2 | v1 d2f14db1908ae04c61fb | 2026-11-11T09:32 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Be more user friendly if user forgets to open gcode websocket in browser |
| 2739fb0404 | v1 c4fdd0b5549024026243 | 2026-11-11T08:38 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Merge pull request #92 from tobbelobb/t3/test-suite-weeding |
| 678f765911 | v1 c141c8dbdf1d5215c433 | 2026-11-06T21:28 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Fix projected encoder data selection and preserve autocal research |
| 1eaf01c1b0 | v1 a89042b4bf8c70db7762 | 2026-11-06T11:11 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Updates node version. |
| 087cdd180a | v1 00d556867efb4588d2e9 | 2026-11-05T22:16 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Merge branch 'research/bounded-research-assignment-ca60a579' into research/autoc |
| fbd2c74427 | v1 18c0644634339dec84ce | 2026-11-05T17:59 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Make cloud research sequential and recording failures non-fatal |
| 49c907a55e | v1 00ca24c0333b6c80b87c | 2026-11-04T18:25 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Merge pull request #86 from tobbelobb/codex/autocal-reliability-fixes |
| e8b520199b | v1 891a5077c85219ba938b | 2026-11-04T17:58 | 0/1 | – | – | – | – | – |  | unsupported (legacy) | Audits research program usefulness |

## hangprinter_3_hyst_stickslip

| Commit | Fingerprint | Date | OK / runs | Accuracy | Precision | Converged | Total | Sweeps | Stop | Status | Subject |
|---|---|---|---:|---:|---:|---:|---:|---:|---|---|---|
| 34d659c3f5 | v2 428c40305aec13758e52 | 2026-12-30T17:51 | 0/1 | – | – | – | – | – | joint-budget-exhausted | rejected (unapplied fit in mm, uncertainty 1.0490, prediction 0.0557, coordinate error 0.6120) | Merge pull request #315 from tobbelobb/t3/hp5-stress-homing |
| eb7407d043 | v2 dad5d566aa36667ae5c3 | 2026-12-29T19:13 | 0/1 | – | – | – | – | – | joint-budget-exhausted | rejected (unapplied fit in mm, uncertainty 1.0490, prediction 0.0557, coordinate error 0.6120) | Merge pull request #313 from tobbelobb/t3/perfect-tracking-calibration-investiga |
| 976891a69a | v2 c4d5a0ef7779d93c3209 | 2026-12-28T10:52 | 1/1 | 1.37 | 1.97 | 1729 | 1737 | 13 | joint-validation | ok | Merge pull request #311 from tobbelobb/t3/calibration-to-print |
| a52211216e | v2 5eb5ee211eb71ecc7681 | 2026-12-27T15:41 | 1/1 | 1.37 | 1.97 | 1729 | 1737 | 13 | joint-validation | ok | Merge pull request #310 from tobbelobb/t3/physics-gap-ranking |
| 6a33693c9a | v2 5eb5ee211eb71ecc7681 | 2026-12-27T15:40 | 1/1 | 1.37 | 1.97 | 1729 | 1737 | 13 | joint-validation | ok | Merge pull request #309 from tobbelobb/t3/collector-stop-and-gap-ranking |
| e0f08a5c11 | v2 6a07b9dc41d80b7a2e1b | 2026-12-27T12:10 | 1/1 | 1.37 | 1.97 | 1729 | 1737 | 13 | joint-validation | ok | Merge pull request #308 from tobbelobb/t3/autocal-shared-range-model |
| 2965e8cca9 | v2 f7a7a26985746b1259a7 | 2026-12-27T10:50 | 1/1 | 1.37 | 1.97 | 1729 | 1737 | 13 | joint-validation | ok | Merge pull request #306 from tobbelobb/t3/rrf-motion-memory |
| 0531261ed1 | v2 b7591ae6a62dfe9c4411 | 2026-12-27T07:51 | 1/1 | 1.37 | 1.97 | 1729 | 1737 | 13 | joint-validation | ok | Merge PR #304 into landing/pr-295-307 |
| bcda08e79e | v2 5416505f07d0934f45b8 | 2026-12-27T07:15 | 1/1 | 1.37 | 1.97 | 1729 | 1737 | 13 | joint-validation | ok | Merge pull request #298 from tobbelobb/t3/autocal-probe-modules |
| c160b7a149 | v2 c76fd9ff989aeb43d5db | 2026-12-27T07:14 | 1/1 | 1.37 | 1.97 | 1729 | 1737 | 13 | joint-validation | ok | Merge pull request #297 from tobbelobb/t3/simulator-physics-modules |
| dd5742196a | v2 7a2d41112573fb092ef1 | 2026-12-27T07:14 | 1/1 | 1.37 | 1.97 | 1729 | 1737 | 13 | joint-validation | ok | Merge pull request #296 from tobbelobb/t3/portable-kinematics |
| 4b20892361 | v2 759b167329044e4c9138 | 2026-12-26T13:52 | 1/1 | 1.37 | 1.97 | 1729 | 1737 | 13 | joint-validation | ok | Merge pull request #294 from tobbelobb/t3/cross-boundary-invariants |
| 01ee9ab22f | v2 425b0e72d907e71b0c43 | 2026-12-26T09:03 | 1/1 | 1.25 | 0.94 | 980 | 987 | 7 | joint-validation | ok | Keep both clay printing downloads available on Pages from the pinned release |
| 914cd565b6 | v2 425b0e72d907e71b0c43 | 2026-12-26T08:59 | 1/1 | 1.25 | 0.94 | 980 | 987 | 7 | joint-validation | ok | Publish the tested simulator and physics dashboard directly to Pages with compre |
| bca131c3f1 | v2 425b0e72d907e71b0c43 | 2026-12-25T23:18 | 1/1 | 1.25 | 0.94 | 980 | 987 | 7 | joint-validation | ok | Verify slim checkout assets and builds, preserve physics history and test the st |
| 2d8e274107 | v2 425b0e72d907e71b0c43 | 2026-12-25T22:31 | 1/1 | 1.25 | 0.94 | 980 | 987 | 7 | joint-validation | ok | Slim repo, generate physics map, and add fast T0 semantic invariants |
| 299282320e | v2 425b0e72d907e71b0c43 | 2026-12-25T09:01 | 1/1 | 1.25 | 0.94 | 980 | 987 | 7 | joint-validation | ok | Merge pull request #292 from tobbelobb/t3/calibrated-copacabana-headline |
| 8de729141b | v2 425b0e72d907e71b0c43 | 2026-12-24T22:37 | 1/1 | 1.25 | 0.94 | 980 | 987 | 7 | joint-validation | ok | Merge pull request #291 from tobbelobb/t3/bake-scene-lifts-into-usda |
| c1a3ab2913 | v2 de0bb21c5846593f7388 | 2026-12-24T20:37 | 1/1 | 0.90 | 0.78 | 970 | 978 | 7 | joint-validation | ok | Merge pull request #290 from tobbelobb/t3/slideprinter-rest-on-bed |
| cbde4809b6 | v2 5ea3a82338b90f7bef34 | 2026-12-24T14:30 | 1/1 | 0.90 | 0.78 | 970 | 978 | 7 | joint-validation | ok | Merge pull request #279 from tobbelobb/t3/compile-gcode-default-machine |
| cb44447cdc | v2 5ea3a82338b90f7bef34 | 2026-12-24T14:25 | 1/1 | 0.90 | 0.78 | 970 | 978 | 7 | joint-validation | ok | Merge pull request #284 from tobbelobb/t3/realistic-odrive-servos |
| c256099b60 | v2 a67967b5a95266736de6 | 2026-12-24T14:24 | 1/1 | 1.08 | 0.73 | 950 | 957 | 7 | joint-validation | ok | Merge pull request #283 from tobbelobb/t3/realistic-stepper-odrive-motors |
| f035dfe210 | v2 aed61f453680d55e95c8 | 2026-12-24T14:23 | 1/1 | 1.08 | 0.73 | 950 | 957 | 7 | joint-validation | ok | Merge pull request #281 from tobbelobb/t3/interpolate-spool-motor-target |
| a6facde361 | v2 466b4ee8170ec1312eab | 2026-12-24T14:23 | 1/1 | 1.08 | 0.73 | 950 | 957 | 7 | joint-validation | ok | Merge pull request #282 from tobbelobb/t3/fix-homing-buildup-exact-root |
| ac74dae6cc | v2 8fd64a54453b13d3302a | 2026-12-23T10:48 | 1/1 | 1.08 | 0.73 | 950 | 957 | 7 | joint-validation | ok | Merge pull request #274 from tobbelobb/t3/line-bed-short-rule |
| a2f0691a2d | v2 4523997081e8cab8d3d7 | 2026-12-23T10:29 | 1/1 | 1.08 | 0.73 | 950 | 957 | 7 | joint-validation | ok | Merge pull request #271 from tobbelobb/t3/line-collision-bed-reach |
| fb4be8425d | v2 1b3d3f2b1ddaea897624 | 2026-12-23T10:28 | 1/1 | 1.08 | 0.73 | 950 | 957 | 7 | joint-validation | ok | Merge pull request #270 from tobbelobb/t3/line-collision-prints-solver |
| 5302fed099 | v2 9b2cb4d1c1388e761dd7 | 2026-12-23T10:27 | 1/1 | 1.08 | 0.73 | 950 | 957 | 7 | joint-validation | ok | Merge pull request #273 from tobbelobb/t3/fewer-trip-wires |
| 0e96e5b4d7 | v2 9b2cb4d1c1388e761dd7 | 2026-12-23T10:20 | 1/1 | 1.08 | 0.73 | 950 | 957 | 7 | joint-validation | ok | Merge pull request #268 from tobbelobb/t3/line-collision-prints-visual |
| 4fcd25ed79 | v2 9a7132bb461e64815cd8 | 2026-12-23T10:18 | 1/1 | 1.08 | 0.73 | 950 | 957 | 7 | joint-validation | ok | Merge pull request #267 from tobbelobb/t3/line-collision-solver-visuals |
| 2e3f257419 | v2 19c12d3027fde0bc67a6 | 2026-12-23T10:04 | 1/1 | 1.08 | 0.73 | 950 | 957 | 7 | joint-validation | ok | Merge pull request #272 from tobbelobb/ci/parallel-homing |
| ddc085bce8 | v2 19c12d3027fde0bc67a6 | 2026-12-23T09:13 | 1/1 | 1.08 | 0.73 | 950 | 957 | 7 | joint-validation | ok | Merge pull request #266 from tobbelobb/perf/realistic-lines |
| 0c3cd7a883 | v2 f8dcfcfcd6b7f9143b60 | 2026-12-22T21:38 | 1/1 | 1.08 | 0.73 | 950 | 957 | 7 | joint-validation | ok | Merge pull request #262 from tobbelobb/feat/strain-storage-tuning |
| b193ccd198 | v2 25e98e3e1b84ef2b5103 | 2026-12-22T19:04 | 1/1 | 1.08 | 0.73 | 950 | 957 | 7 | joint-validation | ok | Merge pull request #260 from tobbelobb/chore/silence-coderabbit |
| e6230e1fa1 | v2 25e98e3e1b84ef2b5103 | 2026-12-22T19:02 | 1/1 | 1.08 | 0.73 | 950 | 957 | 7 | joint-validation | ok | Merge pull request #259 from tobbelobb/fix/footguns |
| 2dc52674c0 | v2 177417ada446da5c19e7 | 2026-12-22T18:09 | 1/1 | 1.08 | 0.73 | 950 | 957 | 7 | joint-validation | ok | Merge pull request #257 from tobbelobb/feat/g28-torque-homing |
| 373fdc583e | v2 8684afde85532465086a | 2026-12-22T14:40 | 1/1 | 1.08 | 0.73 | 950 | 957 | 7 | joint-validation | ok | Merge pull request #256 from tobbelobb/feat/skipped-step-voice |
| 9190bb8122 | v2 8684afde85532465086a | 2026-12-22T14:40 | 1/1 | 1.08 | 0.73 | 950 | 957 | 7 | joint-validation | ok | Merge pull request #255 from tobbelobb/fix/startup-line-tension |
| 33a8c33cd3 | v2 55ea9ef7dc4e311ec84e | 2026-12-22T13:55 | 1/1 | 1.08 | 0.73 | 950 | 957 | 7 | joint-validation | ok | Merge pull request #254 from tobbelobb/fix/hp4-junction-speed |
| 167983ec1a | v2 46e1d6249d59aa073cb6 | 2026-12-22T13:27 | 1/1 | 1.08 | 0.73 | 950 | 957 | 7 | joint-validation | ok | Merge pull request #252 from tobbelobb/ci/left-shift-tests |
| 69214017e7 | v2 4affa45a08f18d464fd6 | 2026-12-22T11:34 | 1/1 | 1.08 | 0.73 | 950 | 957 | 7 | joint-validation | ok | Merge pull request #249 from tobbelobb/ci/fast-static-analysis |
| b6ce72ec86 | v2 db36f8f95271355b1e9b | 2026-12-22T11:33 | 1/1 | 1.08 | 0.73 | 950 | 957 | 7 | joint-validation | ok | Merge pull request #250 from tobbelobb/fix/rrf-disconnect-crash |
| 3cddb543dd | v2 5187fb41cd5abae391ba | 2026-12-22T11:27 | 1/1 | 1.08 | 0.73 | 950 | 957 | 7 | joint-validation | ok | Merge pull request #248 from tobbelobb/fix/rrf-host-and-compile-minor |
| 78cbf68ec0 | v2 4bdf7cfee1924a00dcd5 | 2026-12-22T11:15 | 1/1 | 1.08 | 0.73 | 950 | 957 | 7 | joint-validation | ok | Merge pull request #247 from tobbelobb/fix/contact-and-app-minor |
| 494e981242 | v2 7872f1c3a1d8f80e32f4 | 2026-12-22T11:03 | 1/1 | 1.06 | 0.83 | 958 | 965 | 7 | joint-validation | ok | Merge pull request #246 from tobbelobb/fix/firmware-playback-gaps |
| 32fec61cbf | v2 77931116ba29674b2a2d | 2026-12-22T10:54 | 1/1 | 1.06 | 0.83 | 958 | 965 | 7 | joint-validation | ok | Merge pull request #245 from tobbelobb/fix/autocal-apply-safeguards |
| ef5e632713 | v2 58798906b6b0ce2e578d | 2026-12-22T10:54 | 1/1 | 1.06 | 0.83 | 958 | 965 | 7 | joint-validation | ok | Merge pull request #244 from tobbelobb/fix/app-asap-replay-trace |
| 1e72da72bf | v2 58798906b6b0ce2e578d | 2026-12-22T10:54 | 1/1 | 1.06 | 0.83 | 958 | 965 | 7 | joint-validation | ok | Merge pull request #243 from tobbelobb/fix/klipper-idle-wrap |
| 2a733420d4 | v2 7beefe9548a599bdd4bd | 2026-12-22T10:53 | 1/1 | 1.06 | 0.83 | 958 | 965 | 7 | joint-validation | ok | Merge pull request #242 from tobbelobb/fix/rrf-live-long-moves |
| e9d70a725e | v2 874acfbda7d8d786cac5 | 2026-12-22T10:53 | 1/1 | 1.06 | 0.83 | 958 | 965 | 7 | joint-validation | ok | Merge pull request #241 from tobbelobb/fix/layered-spool-drift |
| 30f348f677 | v2 8a202c5c41d263f26c12 | 2026-12-22T10:38 | 1/1 | 1.06 | 0.83 | 958 | 965 | 7 | joint-validation | ok | Adds config for the auto gemini code assist thing. Don't review by default... |
| 417356c6ce | v2 8a202c5c41d263f26c12 | 2026-12-22T10:32 | 1/1 | 1.06 | 0.83 | 958 | 965 | 7 | joint-validation | ok | Adds .coderabbit.yaml |
| 120416e4c9 | v2 8a202c5c41d263f26c12 | 2026-12-22T10:30 | 1/1 | 1.06 | 0.83 | 958 | 965 | 7 | joint-validation | ok | Merge pull request #240 from tobbelobb/investigate/hp3-d-recovery |
| 2817abe508 | v2 4eea55fd0e4d08e3251f | 2026-12-22T09:56 | 1/1 | 1.06 | 0.83 | 958 | 965 | 7 | joint-validation | ok | Merge pull request #239 from tobbelobb/fix/hp3-print-side-contact |
| 65b18a3662 | v2 ef041b306dc77e9d6205 | 2026-12-21T15:38 | 1/1 | 1.06 | 0.83 | 958 | 965 | 7 | joint-validation | ok | Check bed clearance and cable geometry across all print installations |
| f3790c093d | v2 6a89eb6b742a0fe0e3f6 | 2026-12-21T15:02 | 1/1 | 1.06 | 0.83 | 958 | 965 | 7 | joint-validation | ok | Merge pull request #238 from tobbelobb/hangprinter-org-realistic-default |
| 80b51deeb4 | v2 6a89eb6b742a0fe0e3f6 | 2026-12-21T14:54 | 1/1 | 1.06 | 0.83 | 958 | 965 | 7 | joint-validation | ok | Merge pull request #237 from tobbelobb/t3/fix-unreviewed-main-commits |
| 1704980e60 | v2 23b52e1018e5788b2378 | 2026-12-21T13:45 | 1/1 | 1.06 | 0.83 | 958 | 965 | 7 | joint-validation | ok | Mount folded bearing holders and ceramic guides in the rigid frame to prevent fl |
| f3650962ae | v2 ea75bc4822dc9b8a54ee | 2026-12-17T21:21 | 1/1 | 1.06 | 0.83 | 958 | 965 | 7 | joint-validation | ok | Unify Hangprinter pages, start the intro on request and pause the embedded simul |
| 774f98d38a | v2 f3a47b21031461d4b431 | 2026-12-17T19:07 | 1/1 | 1.06 | 0.83 | 958 | 965 | 7 | joint-validation | ok | Show Finish ASAP progress and let users cancel or reset multi-machine prints |
| 916bbcac12 | v2 4efca89a3af7db7fff05 | 2026-12-15T22:53 | 1/1 | 1.06 | 0.83 | 958 | 965 | 7 | joint-validation | ok | Merge pull request #235 from tobbelobb/perf/feedback-latency |
| 4b7fba2ed2 | v2 4efca89a3af7db7fff05 | 2026-12-15T21:47 | 1/1 | 1.06 | 0.83 | 958 | 965 | 7 | joint-validation | ok | Merge pull request #230 from tobbelobb/perf/share-autocal-verification |
| 4ae6ac7c98 | v2 4efca89a3af7db7fff05 | 2026-12-15T21:45 | 1/1 | 1.06 | 0.83 | 958 | 965 | 7 | joint-validation | ok | Merge pull request #229 from tobbelobb/perf/empirical-verification-pillar1 |
| ae6b00229e | v2 82202637795d383a9623 | 2026-12-15T21:35 | 1/1 | 0.65 | 1.15 | 1058 | 1065 | 7 | joint-validation | ok | Merge pull request #234 from tobbelobb/perf/ci-compiler-cache |
| 893e30203b | v2 82202637795d383a9623 | 2026-12-15T21:33 | 1/1 | 0.65 | 1.15 | 1058 | 1065 | 7 | joint-validation | ok | Merge pull request #232 from tobbelobb/perf/verification-evidence |
| 69bf71b784 | v2 82202637795d383a9623 | 2026-12-15T21:29 | 1/1 | 0.65 | 1.15 | 1058 | 1065 | 7 | joint-validation | ok | Merge pull request #233 from tobbelobb/perf/share-batch-builds |
| 18c73761cf | v2 f45a513daafb8b4349df | 2026-12-15T21:06 | 1/1 | 0.65 | 1.15 | 1058 | 1065 | 7 | joint-validation | ok | Merge pull request #231 from tobbelobb/perf/recorded-fit-cost |
| 3e1d633867 | v2 51fbccdb69d864e25f0d | 2026-12-15T17:09 | 1/1 | 0.65 | 1.15 | 1058 | 1065 | 7 | joint-validation | ok | Merge pull request #225 from tobbelobb/consolidate/retire-ellipsoid-and-legacy-t |
| a41186c6b0 | v2 3fc512f8d2800ece92dd | 2026-12-15T16:55 | 1/1 | 0.65 | 1.15 | 1058 | 1065 | 7 | joint-validation | ok | Merge pull request #224 from tobbelobb/consolidate/slideprinter-in-joint-closure |
| 5bbc0e3c9b | v2 93e6d9029cf4f98ab896 | 2026-12-15T16:36 | 1/1 | 0.65 | 1.15 | 1058 | 1065 | 7 | joint-validation | ok | Merge pull request #227 from tobbelobb/simplify/rrf-host-stubs-and-shims |
| f49b13cc1d | v2 c1c705287ab87fd39c1f | 2026-12-15T12:43 | 1/1 | 0.65 | 1.15 | 1058 | 1065 | 7 | joint-validation | ok | Merge pull request #220 from tobbelobb/simplify/integrations-shared-layers |
| 01de6fefb1 | v2 b234042448e9cf918b6c | 2026-12-15T12:36 | 1/1 | 0.65 | 1.15 | 1058 | 1065 | 7 | joint-validation | ok | Merge pull request #222 from tobbelobb/simplify/autocal-control-js |
| 24391e1e6d | v2 49df6021f1161ac0922d | 2026-12-15T12:30 | 1/1 | 0.65 | 1.15 | 1058 | 1065 | 7 | joint-validation | ok | Merge pull request #221 from tobbelobb/simplify/research-python-and-dashboard |
| d42dd07dc8 | v2 49df6021f1161ac0922d | 2026-12-15T12:26 | 1/1 | 0.65 | 1.15 | 1058 | 1065 | 7 | joint-validation | ok | Merge pull request #213 from tobbelobb/simplify/klipper-unified-playback |
| f9ad17f1b4 | v2 6719c643e793de6f3c37 | 2026-12-15T12:22 | 1/1 | 0.65 | 1.15 | 1058 | 1065 | 7 | joint-validation | ok | Merge pull request #217 from tobbelobb/simplify/hp-sim-3d-app-and-scene-loader |
| bb6898003a | v2 05e49b8629f97353cb06 | 2026-12-15T12:16 | 1/1 | 0.65 | 1.15 | 1058 | 1065 | 7 | joint-validation | ok | Merge pull request #216 from tobbelobb/simplify/scripts-python-and-rrf-host-dead |
| 69a56b3201 | v2 df3db5046ee34e6ac7b3 | 2026-12-15T11:59 | 1/1 | 0.65 | 1.15 | 1058 | 1065 | 7 | joint-validation | ok | Merge pull request #214 from tobbelobb/simplify/src-js-dead-physics-and-render |
| 38b7c3709b | v2 0a67325c0eb85d62074e | 2026-12-14T21:53 | 1/1 | 0.65 | 1.15 | 1058 | 1065 | 7 | joint-validation | ok | Merge pull request #212 from tobbelobb/audit/agent-instructions-and-guards |
| 05df543e35 | v2 0e3f66910d209ac72843 | 2026-12-14T16:24 | 1/1 | 0.65 | 1.15 | 1058 | 1065 | 7 | joint-validation | ok | Merge pull request #211 from tobbelobb/codex/spool-default-gates |
| 35d7d9945d | v2 25bd3d726b41d13490f1 | 2026-12-14T09:46 | 1/1 | 0.64 | 1.17 | 1056 | 1064 | 7 | joint-validation | ok | Merge pull request #210 from tobbelobb/autocal/halve-joint-calibration-time |
| 46c711ccc6 | v2 2f82862c8e53455be9c7 | 2026-12-13T23:17 | 1/1 | 0.46 | **3.95 ▲** | 2162 | 2168 | 8 | joint-validation | ok | Merge pull request #209 from tobbelobb/autocal/machine-time |
| afb32c6951 | v2 26feeb10f04db214a657 | 2026-12-13T18:20 | 1/1 | 0.67 | 1.55 | 2206 | 2242 | 8 | joint-validation | ok | Merge pull request #208 from tobbelobb/autocal/joint-consolidation |
| 75f4ee368d | v2 0210744e9997516cda53 | 2026-12-13T17:14 | 1/1 | 0.67 | 1.55 | 2206 | 2242 | 8 | joint-validation | ok | Merge pull request #207 from tobbelobb/autocal/joint-default |
| 5479a4c401 | v2 21578da40638a6910b5c | 2026-12-13T02:17 | 1/1 | 2.15 | 1.53 | 3233 | 4215 | 10 | bootstrap-validation | ok | Merge pull request #206 from tobbelobb/autocal/joint-load-history |
| 8f8a40722b | v2 91452bf89d04d131a054 | 2026-12-13T00:34 | 1/1 | 2.15 | 1.54 | 3233 | 4217 | 10 | bootstrap-validation | ok | Merge pull request #205 from tobbelobb/autocal/sparse-joint-calibration |
| 20ad2c0c52 | v2 34f92baca491991c103e | 2026-12-12T15:29 | 1/1 | 2.15 | 1.53 | 3233 | 4215 | 10 | bootstrap-validation | ok | Merge pull request #204 from tobbelobb/research/sim-failure-hunt |
| 3449333f56 | v2 115e2fe8ac25fe186308 | 2026-12-11T21:34 | 1/1 | 2.15 | 0.87 | 3233 | 4213 | 10 | bootstrap-validation | ok | Merge pull request #203 from tobbelobb/autocal/hardware-observations |
| 5a1f01b181 | v2 e830153c2f8fad21b5b6 | 2026-12-11T17:54 | 1/1 | 2.68 | 0.75 | unavailable | 3372 | 7 | stable-estimate | ok | Merge pull request #202 from tobbelobb/autocal/sweep-reliability |
| 12f6364be9 | v2 94ba0ae3a544a4d83131 | 2026-12-11T11:26 | 1/1 | 5.74 | 1.10 | unavailable | 5721 | 16 | stable-estimate | ok | Merge pull request #200 from tobbelobb/physics/hp3-autocal-regression |
| df232dd183 | v2 94ba0ae3a544a4d83131 | 2026-12-11T11:25 | 1/1 | 5.74 | 1.10 | unavailable | 5721 | 16 | stable-estimate | ok | Restricts research-program skill activation to explicit user driven invocations. |
| 3a48e2d43f | v2 94ba0ae3a544a4d83131 | 2026-12-11T11:13 | 1/1 | 5.74 | 1.10 | unavailable | 5721 | 16 | stable-estimate | ok | Merge pull request #199 from tobbelobb/refactor/named-packed-layout |
| d47d3d087a | v2 e76e0abf134ec8ba4cee | 2026-12-11T10:36 | 1/1 | 5.74 | 1.10 | unavailable | 5721 | 16 | stable-estimate | ok | Merge pull request #197 from tobbelobb/docs/post-unified-solver-staleness |
| 08803f127a | v2 5f57529584fbc651c134 | 2026-12-11T10:30 | 1/1 | 5.74 | 1.10 | unavailable | 5721 | 16 | stable-estimate | ok | Merge pull request #198 from tobbelobb/tooling/reliable-research-workflows |
| d60e4cdb61 | v2 16711bc41c0286ad5882 | 2026-12-10T23:18 | 1/1 | 5.74 | 1.10 | unavailable | 5721 | 16 | stable-estimate | ok | Updates .gitignore |
| a6d10e8324 | v2 16711bc41c0286ad5882 | 2026-12-10T23:10 | 1/1 | **5.74 ▲** | **1.10 ▲** | unavailable | **5721 ▲** | 16 | stable-estimate | ok | Merge pull request #196 from tobbelobb/physics/unified-cable-solver |
| 2f337256aa | v2 32a972396d05abd64381 | 2026-12-10T18:45 | 1/1 | 3.19 | 0.39 | unavailable | 2985 | 6 | stable-estimate | ok | Merge pull request #194 from tobbelobb/physics/coupled-cable-solve |
| fceed731f9 | v2 dab982c5a0caf1e7bd10 | 2026-12-10T13:07 | 1/1 | 3.43 | 0.25 | unavailable | 2991 | 6 | stable-estimate | ok | Merge pull request #193 from tobbelobb/autocal/stiffness-acceptance |
| 805c7c760f | v2 5b14b82c8ba1c757a171 | 2026-12-10T12:26 | 1/1 | 3.43 | 0.25 | unavailable | 2991 | 6 | stable-estimate | ok | Merge pull request #192 from tobbelobb/autocal/shared-range-physics |
| 42bd07f7ab | v2 7d9ebff6eee2730e7d97 | 2026-12-10T11:40 | 1/1 | 3.19 | 0.39 | unavailable | 2985 | 6 | stable-estimate | ok | Merge pull request #190 from tobbelobb/physics/a16-scene-initialization |
| ce2e08d486 | v2 5d789e2b9f6ee0a0f78f | 2026-12-10T09:42 | 1/1 | 3.19 | 0.39 | unavailable | 2985 | 6 | stable-estimate | ok | Merge pull request #189 from tobbelobb/physics/b1-matched-contact |
| 36dd731c5c | v2 352e766b43bde7747e3a | 2026-12-10T08:47 | 1/1 | 3.43 | 0.25 | unavailable | 2991 | 6 | stable-estimate | ok | Merge pull request #187 from tobbelobb/physics/s5s6-material-payout |
| 3230f66195 | v2 3b545e17b9c95f68ccba | 2026-12-09T16:24 | 1/1 | 3.19 | 0.40 | unavailable | 2984 | 6 | stable-estimate | ok | Merge pull request #185 from tobbelobb/physics/m8x3-simulator-proximal-readings |
| b42c89999d | v2 e5a12216027b6918a059 | 2026-12-09T10:37 | 1/1 | 2.00 | 1.25 | unavailable | 3980 | 9 | stable-estimate | ok | Merge pull request #179 from tobbelobb/physics/a3-force-station |
| 6938261567 | v2 76d79805a2fa7564fceb | 2026-12-08T22:07 | 1/1 | 2.00 | 1.25 | **unavailable ▲** | 3980 | 9 | stable-estimate | ok | Increases Claude compaction limit from 200k to 400k |
| 8b01dd5667 | v2 76d79805a2fa7564fceb | 2026-12-08T22:05 | 1/1 | **5.52 ▲** | **1.52 ▲** | 3885 | **5278 ▲** | 14 | stable-estimate | ok | Update RRF and klipper submodule pointers to merged L1/L3/S4 tips |
| d12873c575 | v2 e6c5edc5b850f2f66ded | 2026-12-08T22:04 | 1/1 | 2.00 | 1.25 | unavailable | 3980 | 9 | stable-estimate | ok | Merge pull request #176 from tobbelobb/physics/l1-l3-s4-decoupling |
| 470ead23f7 | v2 81434ed29212cee744ca | 2026-12-08T15:26 | 1/1 | 5.76 | 1.47 | unavailable | 5282 | 14 | stable-estimate | ok | Merge pull request #174 from tobbelobb/physics/publish-dashboard-redirect |
| f4f39d1852 | v2 81434ed29212cee744ca | 2026-12-08T14:58 | 1/1 | 5.76 | 1.47 | unavailable | 5282 | 14 | stable-estimate | ok | Merge pull request #173 from tobbelobb/physics/dashboard-backfill |
| 49f5d048c7 | v2 81434ed29212cee744ca | 2026-12-08T14:17 | 1/1 | 5.76 | 1.47 | unavailable | 5282 | 14 | stable-estimate | ok | Merge pull request #172 from tobbelobb/physics/progress-dashboard |
| db4f74258e | v2 81434ed29212cee744ca | 2026-12-08T00:43 | 1/1 | 5.76 | 1.47 | unavailable | 5282 | 14 | stable-estimate | ok | Merge pull request #171 from tobbelobb/physics/s5-s6-winding-history |
| 092831d9d6 | v2 022a47503b226ddba80e | 2026-12-06T11:31 | 1/1 | 5.76 | 1.46 | unavailable | 5289 | 14 | stable-estimate | ok | Merge pull request #168 from tobbelobb/physics/b1-numerical-contract |
| a691c7f12e | v2 43dd0df08945b2e635aa | 2026-12-06T11:01 | 1/1 | 5.76 | 1.46 | unavailable | 5289 | 14 | stable-estimate | ok | Merge pull request #169 from tobbelobb/maintenance/rrf-upstream-pins |
| c71ff0b7cf | v2 e67662393bb9c9311b36 | 2026-12-06T01:50 | 1/1 | 5.75 | 1.45 | unavailable | 5290 | 14 | stable-estimate | ok | Merge pull request #167 from tobbelobb/physics/b1-sheave-transmission |
| c433ef5674 | v2 ddc3b07c7ac3955284f1 | 2026-12-05T14:22 | 1/1 | 5.76 | 1.46 | unavailable | 5289 | 14 | stable-estimate | ok | Merge pull request #166 from tobbelobb/physics/force-observation-contract |
| 5a22b7c199 | v2 88af85bbeb9b125d411d | 2026-12-04T15:47 | 1/1 | 5.75 | 1.45 | unavailable | 5290 | 14 | stable-estimate | ok | Merge pull request #164 from tobbelobb/physics/completion-dashboard |
| ac38ea2432 | v2 88af85bbeb9b125d411d | 2026-12-04T11:40 | 1/1 | 5.76 | 1.46 | unavailable | 5289 | 14 | stable-estimate | ok | Merge pull request #158 from tobbelobb/cdpr/shared-kinematics-contract |
| bd4861260e | v2 88af85bbeb9b125d411d | 2026-12-04T10:39 | 1/1 | 5.76 | 1.46 | unavailable | 5289 | 14 | stable-estimate | ok | Merge pull request #157 from tobbelobb/fix/rrf-host-file-completion |
| 9d64034fda | v2 a7d2414a645374c2a507 | 2026-12-03T21:56 | 1/1 | 5.76 | 1.46 | unavailable | 5289 | 14 | stable-estimate | ok | Merge pull request #155 from tobbelobb/cdpr/line-transforms |
| 65634fb572 | v2 2a48dfd588de10014939 | 2026-12-03T19:29 | 1/1 | 5.76 | 1.46 | unavailable | 5289 | 14 | stable-estimate | ok | Merge pull request #153 from tobbelobb/physics/darus4614-circular-path |
| d2837111e1 | v2 2a48dfd588de10014939 | 2026-12-03T18:39 | 1/1 | 5.76 | 1.46 | unavailable | 5289 | 14 | stable-estimate | ok | Merge pull request #154 from tobbelobb/docs/research-mcp-discovery |
| aeb9326099 | v2 2a48dfd588de10014939 | 2026-12-03T18:02 | 1/1 | 5.76 | 1.46 | unavailable | 5289 | 14 | stable-estimate | ok | Merge pull request #152 from tobbelobb/t3/native-physics-generation-gc |
| d0e7d41004 | v2 2ac64170b8e4aa7618a6 | 2026-12-03T16:47 | 1/1 | 5.75 | 1.45 | unavailable | 5290 | 14 | stable-estimate | ok | Merge pull request #151 from tobbelobb/t3/shift-left-autocal-ci |
| e99b0a154f | v2 76dffb3bb1f77fb535f2 | 2026-12-03T13:20 | 1/1 | 5.76 | 1.46 | unavailable | 5289 | 14 | stable-estimate | ok | Merge pull request #149 from tobbelobb/physics/top-three-asymmetries |
| 38a1254ec8 | v2 c10ff9116c5a5ef1aec3 | 2026-12-02T20:52 | 1/1 | 1.36 | 0.89 | 3257 | 4440 | 11 | stable-estimate | ok | Adds research md files ownership plan to OSSIFICATION.md |
| 62d5dadc8b | v2 c10ff9116c5a5ef1aec3 | 2026-12-02T20:48 | 1/1 | 1.36 | 0.89 | 3257 | 4440 | 11 | stable-estimate | ok | Some cleanup |
| e5fdb878f9 | v2 1c227ea74c08196fe883 | 2026-12-02T08:31 | 1/1 | 1.36 | 0.89 | 3257 | 4440 | 11 | stable-estimate | ok | hangprinter.org/resources: hp-sim -> hp-sim5 |
| 1bb6fcc469 | v2 1c227ea74c08196fe883 | 2026-12-02T08:30 | 1/1 | 1.36 | 0.89 | 3257 | 4440 | 11 | stable-estimate | ok | Merge pull request #145 from tobbelobb/t3/explicit-stream-origin |
| ba8da22b6e | v2 569e99c169b4f55715ff | 2026-12-02T07:03 | 1/1 | 1.36 | 0.89 | 3257 | 4440 | 11 | stable-estimate | ok | Merge pull request #146 from tobbelobb/autocal/timeseries-compliance-sysid |
| 035ae5c91c | v2 5e8e3f360429d3fde00a | 2026-12-01T09:11 | 1/1 | 1.06 | 1.03 | 3021 | 4580 | 11 | stable-estimate | ok | Merge pull request #144 from tobbelobb/autocal/compliance-feedback |
| a935e89fe7 | v2 5e8e3f360429d3fde00a | 2026-12-01T09:08 | 1/1 | 1.06 | 1.03 | 3021 | 4580 | 11 | stable-estimate | ok | Merge pull request #143 from tobbelobb/autocal/compliance-feedback |
| 262171dfab | v2 7ab527197a86a384cc68 | 2026-11-30T19:52 | 1/1 | 1.18 | 0.84 | 3364 | 4593 | 11 | stable-estimate | ok | Merge pull request #142 from tobbelobb/fix/hp5-profiled-bootstrap |

## hangprinter_5_pulley_reduced_hyst_stickslip

| Commit | Fingerprint | Date | OK / runs | Accuracy | Precision | Converged | Total | Sweeps | Stop | Status | Subject |
|---|---|---|---:|---:|---:|---:|---:|---:|---|---|---|
| 34d659c3f5 | v2 290c5492893e4cde3c13 | 2026-12-30T17:51 | 0/1 | – | – | – | – | – | joint-budget-exhausted | rejected (unapplied fit in mm, uncertainty 1.5068, prediction 0.0465, coordinate error 0.7129) | Merge pull request #315 from tobbelobb/t3/hp5-stress-homing |
| 34d659c3f5 | v2 290c5492893e4cde3c13 | 2026-12-30T17:51 | 0/1 | – | – | – | – | – | joint-budget-exhausted | rejected (unapplied fit in mm, uncertainty 1.5068, prediction 0.0465, coordinate error 0.7129) | Merge pull request #315 from tobbelobb/t3/hp5-stress-homing |
| eb7407d043 | v2 a92a09e972cfbc4aa4d3 | 2026-12-29T19:13 | 0/1 | – | – | – | – | – | joint-budget-exhausted | rejected (unapplied fit in mm, uncertainty 1.5068, prediction 0.0465, coordinate error 0.7129) | Merge pull request #313 from tobbelobb/t3/perfect-tracking-calibration-investiga |
| 976891a69a | v2 0c31870d8d1468148e17 | 2026-12-28T10:52 | 0/1 | – | – | – | – | – |  | failed | Merge pull request #311 from tobbelobb/t3/calibration-to-print |
| 067086bade | v2 4a753a7e23948fc4a65b | 2026-12-28T09:15 | 0/1 | – | – | – | – | – |  | failed | Merge pull request #312 from tobbelobb/t3/quality-monitor-lag-and-resync |
| a52211216e | v2 4a753a7e23948fc4a65b | 2026-12-27T15:41 | 0/1 | – | – | – | – | – |  | failed | Merge pull request #310 from tobbelobb/t3/physics-gap-ranking |
| 6a33693c9a | v2 4a753a7e23948fc4a65b | 2026-12-27T15:40 | 0/1 | – | – | – | – | – |  | failed | Merge pull request #309 from tobbelobb/t3/collector-stop-and-gap-ranking |
| e0f08a5c11 | v2 b1250b43c5e620c55ad6 | 2026-12-27T12:10 | 0/1 | – | – | – | – | – |  | failed | Merge pull request #308 from tobbelobb/t3/autocal-shared-range-model |
| 2965e8cca9 | v2 ea5128def099ad89ed0b | 2026-12-27T10:50 | 0/1 | – | – | – | – | – |  | failed | Merge pull request #306 from tobbelobb/t3/rrf-motion-memory |
| 0531261ed1 | v2 41990ae976c2591ce782 | 2026-12-27T07:51 | 0/1 | – | – | – | – | – |  | failed | Merge PR #304 into landing/pr-295-307 |
| bcda08e79e | v2 93b67dc251082e2f6639 | 2026-12-27T07:15 | 0/1 | – | – | – | – | – |  | failed | Merge pull request #298 from tobbelobb/t3/autocal-probe-modules |
| c160b7a149 | v2 1c65c5178ac2ce91a441 | 2026-12-27T07:14 | 0/1 | – | – | – | – | – |  | failed | Merge pull request #297 from tobbelobb/t3/simulator-physics-modules |
| dd5742196a | v2 0a7314baf3d818d62e08 | 2026-12-27T07:14 | 0/1 | – | – | – | – | – |  | failed | Merge pull request #296 from tobbelobb/t3/portable-kinematics |
| 84e2e63f3a | v2 807d66a03caee960b212 | 2026-12-27T07:13 | 0/1 | – | – | – | – | – |  | failed | Merge pull request #299 from tobbelobb/t3/deterministic-force-trial-test |
| 4b20892361 | v2 807d66a03caee960b212 | 2026-12-26T13:52 | 0/1 | – | – | – | – | – |  | failed | Merge pull request #294 from tobbelobb/t3/cross-boundary-invariants |
| 01ee9ab22f | v2 b30260bdef07ddbf6fdc | 2026-12-26T09:03 | 1/1 | 1.21 | 0.32 | 742 | 753 | 8 | joint-validation | ok | Keep both clay printing downloads available on Pages from the pinned release |
| 914cd565b6 | v2 b30260bdef07ddbf6fdc | 2026-12-26T08:59 | 1/1 | 1.21 | 0.32 | 742 | 753 | 8 | joint-validation | ok | Publish the tested simulator and physics dashboard directly to Pages with compre |
| bca131c3f1 | v2 b30260bdef07ddbf6fdc | 2026-12-25T23:18 | 1/1 | 1.21 | 0.32 | 742 | 753 | 8 | joint-validation | ok | Verify slim checkout assets and builds, preserve physics history and test the st |
| 2d8e274107 | v2 b30260bdef07ddbf6fdc | 2026-12-25T22:31 | 1/1 | 1.21 | 0.32 | 742 | 753 | 8 | joint-validation | ok | Slim repo, generate physics map, and add fast T0 semantic invariants |
| 299282320e | v2 b30260bdef07ddbf6fdc | 2026-12-25T09:01 | 1/1 | 1.21 | 0.32 | 742 | 753 | 8 | joint-validation | ok | Merge pull request #292 from tobbelobb/t3/calibrated-copacabana-headline |
| 8de729141b | v2 b30260bdef07ddbf6fdc | 2026-12-24T22:37 | 1/1 | 1.21 | 0.32 | 742 | 753 | 8 | joint-validation | ok | Merge pull request #291 from tobbelobb/t3/bake-scene-lifts-into-usda |
| c1a3ab2913 | v2 76f0c8dbf3ff3ba62f46 | 2026-12-24T20:37 | 1/1 | 1.32 | 0.87 | 811 | 822 | 9 | joint-validation | ok | Merge pull request #290 from tobbelobb/t3/slideprinter-rest-on-bed |
| cbde4809b6 | v2 2aa23f0a43e20c9fa972 | 2026-12-24T14:30 | 1/1 | 1.32 | 0.87 | 811 | 822 | 9 | joint-validation | ok | Merge pull request #279 from tobbelobb/t3/compile-gcode-default-machine |
| cb44447cdc | v2 2aa23f0a43e20c9fa972 | 2026-12-24T14:25 | 1/1 | 1.32 | 0.87 | 811 | 822 | 9 | joint-validation | ok | Merge pull request #284 from tobbelobb/t3/realistic-odrive-servos |
| c256099b60 | v2 f674871cacea05f11186 | 2026-12-24T14:24 | 1/1 | 2.15 | 0.98 | unavailable | 664 | 7 | joint-validation | ok | Merge pull request #283 from tobbelobb/t3/realistic-stepper-odrive-motors |
| f035dfe210 | v2 68a4234901aa0727c116 | 2026-12-24T14:23 | 1/1 | 2.15 | 0.98 | unavailable | 664 | 7 | joint-validation | ok | Merge pull request #281 from tobbelobb/t3/interpolate-spool-motor-target |
| a6facde361 | v2 1c26c56110b1b6f67e13 | 2026-12-24T14:23 | 1/1 | 2.15 | 0.98 | unavailable | 664 | 7 | joint-validation | ok | Merge pull request #282 from tobbelobb/t3/fix-homing-buildup-exact-root |
| ac74dae6cc | v2 8e1096d4d8aefa57a596 | 2026-12-23T10:48 | 1/1 | 2.15 | 0.98 | unavailable | 664 | 7 | joint-validation | ok | Merge pull request #274 from tobbelobb/t3/line-bed-short-rule |
| a2f0691a2d | v2 f6207e4da53b701e1918 | 2026-12-23T10:29 | 1/1 | 2.15 | 0.98 | unavailable | 664 | 7 | joint-validation | ok | Merge pull request #271 from tobbelobb/t3/line-collision-bed-reach |
| fb4be8425d | v2 4e016f8648d2ca660484 | 2026-12-23T10:28 | 1/1 | 2.15 | 0.98 | unavailable | 664 | 7 | joint-validation | ok | Merge pull request #270 from tobbelobb/t3/line-collision-prints-solver |
| 5302fed099 | v2 12ce79c9ca1765b88884 | 2026-12-23T10:27 | 1/1 | 2.15 | 0.98 | unavailable | 664 | 7 | joint-validation | ok | Merge pull request #273 from tobbelobb/t3/fewer-trip-wires |
| 0e96e5b4d7 | v2 12ce79c9ca1765b88884 | 2026-12-23T10:20 | 1/1 | 2.15 | 0.98 | unavailable | 664 | 7 | joint-validation | ok | Merge pull request #268 from tobbelobb/t3/line-collision-prints-visual |
| 4fcd25ed79 | v2 6f5bdbbf7b3f25404dd4 | 2026-12-23T10:18 | 1/1 | 2.15 | 0.98 | unavailable | 664 | 7 | joint-validation | ok | Merge pull request #267 from tobbelobb/t3/line-collision-solver-visuals |
| 2e3f257419 | v2 31895e34000568e72d6d | 2026-12-23T10:04 | 1/1 | 2.15 | 0.98 | unavailable | 664 | 7 | joint-validation | ok | Merge pull request #272 from tobbelobb/ci/parallel-homing |
| ddc085bce8 | v2 31895e34000568e72d6d | 2026-12-23T09:13 | 1/1 | 2.15 | 0.98 | unavailable | 664 | 7 | joint-validation | ok | Merge pull request #266 from tobbelobb/perf/realistic-lines |
| 0c3cd7a883 | v2 4b08fae9cf07f77d7660 | 2026-12-22T21:38 | 1/1 | 2.15 | 0.98 | unavailable | 664 | 7 | joint-validation | ok | Merge pull request #262 from tobbelobb/feat/strain-storage-tuning |
| b193ccd198 | v2 c34fb3207b95f7b72850 | 2026-12-22T19:04 | 1/1 | 2.15 | 0.98 | unavailable | 664 | 7 | joint-validation | ok | Merge pull request #260 from tobbelobb/chore/silence-coderabbit |
| e6230e1fa1 | v2 c34fb3207b95f7b72850 | 2026-12-22T19:02 | 1/1 | 2.15 | 0.98 | unavailable | 664 | 7 | joint-validation | ok | Merge pull request #259 from tobbelobb/fix/footguns |
| 2dc52674c0 | v2 6ae9d4686bffb0de11a6 | 2026-12-22T18:09 | 1/1 | 2.15 | 0.98 | unavailable | 664 | 7 | joint-validation | ok | Merge pull request #257 from tobbelobb/feat/g28-torque-homing |
| 373fdc583e | v2 0fca99f9889fb2fbc4de | 2026-12-22T14:40 | 1/1 | 2.15 | 0.98 | unavailable | 664 | 7 | joint-validation | ok | Merge pull request #256 from tobbelobb/feat/skipped-step-voice |
| 9190bb8122 | v2 0fca99f9889fb2fbc4de | 2026-12-22T14:40 | 1/1 | 2.15 | 0.98 | unavailable | 664 | 7 | joint-validation | ok | Merge pull request #255 from tobbelobb/fix/startup-line-tension |
| 33a8c33cd3 | v2 4063bd800f6497685e86 | 2026-12-22T13:55 | 1/1 | 2.15 | 0.98 | unavailable | 664 | 7 | joint-validation | ok | Merge pull request #254 from tobbelobb/fix/hp4-junction-speed |
| 167983ec1a | v2 faea44605cc9ad5bd1c8 | 2026-12-22T13:27 | 1/1 | 2.15 | 0.98 | unavailable | 664 | 7 | joint-validation | ok | Merge pull request #252 from tobbelobb/ci/left-shift-tests |
| 69214017e7 | v2 7da8fbb778df5e40ddb6 | 2026-12-22T11:34 | 1/1 | 2.15 | 0.98 | unavailable | 664 | 7 | joint-validation | ok | Merge pull request #249 from tobbelobb/ci/fast-static-analysis |
| b6ce72ec86 | v2 7f69fb46b1d4c3ad6be4 | 2026-12-22T11:33 | 1/1 | 2.15 | 0.98 | unavailable | 664 | 7 | joint-validation | ok | Merge pull request #250 from tobbelobb/fix/rrf-disconnect-crash |
| 3cddb543dd | v2 ed253587fd24b36f2707 | 2026-12-22T11:27 | 1/1 | 2.15 | 0.98 | unavailable | 664 | 7 | joint-validation | ok | Merge pull request #248 from tobbelobb/fix/rrf-host-and-compile-minor |
| 78cbf68ec0 | v2 b12dda307db86671baf7 | 2026-12-22T11:15 | 1/1 | **2.15 ▲** | 0.98 | **unavailable ▲** | 664 | 7 | joint-validation | ok | Merge pull request #247 from tobbelobb/fix/contact-and-app-minor |
| 494e981242 | v2 c635a45cc418752b5a08 | 2026-12-22T11:03 | 1/1 | 1.93 | 0.93 | 650 | 661 | 7 | joint-validation | ok | Merge pull request #246 from tobbelobb/fix/firmware-playback-gaps |
| 32fec61cbf | v2 838a9c9a77924954e5f6 | 2026-12-22T10:54 | 1/1 | 1.93 | 0.93 | 650 | 661 | 7 | joint-validation | ok | Merge pull request #245 from tobbelobb/fix/autocal-apply-safeguards |
| ef5e632713 | v2 81d4697470372cb1b297 | 2026-12-22T10:54 | 1/1 | 1.93 | 0.93 | 650 | 661 | 7 | joint-validation | ok | Merge pull request #244 from tobbelobb/fix/app-asap-replay-trace |
| 1e72da72bf | v2 81d4697470372cb1b297 | 2026-12-22T10:54 | 1/1 | 1.93 | 0.93 | 650 | 661 | 7 | joint-validation | ok | Merge pull request #243 from tobbelobb/fix/klipper-idle-wrap |
| 2a733420d4 | v2 f99d796f04b3adfda51a | 2026-12-22T10:53 | 1/1 | 1.93 | 0.93 | 650 | 661 | 7 | joint-validation | ok | Merge pull request #242 from tobbelobb/fix/rrf-live-long-moves |
| e9d70a725e | v2 5c508c6839d994dd4bc3 | 2026-12-22T10:53 | 1/1 | 1.93 | 0.93 | 650 | 661 | 7 | joint-validation | ok | Merge pull request #241 from tobbelobb/fix/layered-spool-drift |
| 417356c6ce | v2 9d213e59cd4f7e373f15 | 2026-12-22T10:32 | 1/1 | 1.93 | 0.93 | 650 | 661 | 7 | joint-validation | ok | Adds .coderabbit.yaml |
| 120416e4c9 | v2 9d213e59cd4f7e373f15 | 2026-12-22T10:30 | 1/1 | 1.93 | 0.93 | 650 | 661 | 7 | joint-validation | ok | Merge pull request #240 from tobbelobb/investigate/hp3-d-recovery |
| 2817abe508 | v2 1c5f5d5808d043ebedd5 | 2026-12-22T09:56 | 1/1 | 1.93 | 0.93 | 650 | 661 | 7 | joint-validation | ok | Merge pull request #239 from tobbelobb/fix/hp3-print-side-contact |
| 65b18a3662 | v2 b35cc716821fdb944523 | 2026-12-21T15:38 | 1/1 | 1.93 | 0.93 | 650 | 661 | 7 | joint-validation | ok | Check bed clearance and cable geometry across all print installations |
| f3790c093d | v2 9c02f7f6361e33031d7c | 2026-12-21T15:02 | 1/1 | 1.93 | 0.93 | 650 | 661 | 7 | joint-validation | ok | Merge pull request #238 from tobbelobb/hangprinter-org-realistic-default |
| 80b51deeb4 | v2 9c02f7f6361e33031d7c | 2026-12-21T14:54 | 1/1 | 1.93 | 0.93 | 650 | 661 | 7 | joint-validation | ok | Merge pull request #237 from tobbelobb/t3/fix-unreviewed-main-commits |
| 1704980e60 | v2 6944071498f5dee36d2d | 2026-12-21T13:45 | 1/1 | 1.93 | 0.93 | 650 | 661 | 7 | joint-validation | ok | Mount folded bearing holders and ceramic guides in the rigid frame to prevent fl |
| f3650962ae | v2 66d901572b94f5d9acaa | 2026-12-17T21:21 | 1/1 | 1.93 | 0.93 | 650 | 661 | 7 | joint-validation | ok | Unify Hangprinter pages, start the intro on request and pause the embedded simul |
| 774f98d38a | v2 04cb0adedcd37ad37281 | 2026-12-17T19:07 | 1/1 | 1.93 | 0.93 | 650 | 661 | 7 | joint-validation | ok | Show Finish ASAP progress and let users cancel or reset multi-machine prints |
| 916bbcac12 | v2 3c336549fc8db57d19e6 | 2026-12-15T22:53 | 1/1 | 1.93 | 0.93 | 650 | 661 | 7 | joint-validation | ok | Merge pull request #235 from tobbelobb/perf/feedback-latency |
| 4b7fba2ed2 | v2 3c336549fc8db57d19e6 | 2026-12-15T21:47 | 1/1 | 1.93 | 0.93 | 650 | 661 | 7 | joint-validation | ok | Merge pull request #230 from tobbelobb/perf/share-autocal-verification |
| 4ae6ac7c98 | v2 3c336549fc8db57d19e6 | 2026-12-15T21:45 | 1/1 | 1.93 | 0.93 | 650 | 661 | 7 | joint-validation | ok | Merge pull request #229 from tobbelobb/perf/empirical-verification-pillar1 |
| ae6b00229e | v2 252330bc2f7263ba6dfc | 2026-12-15T21:35 | 1/1 | 1.87 | 0.78 | 659 | 670 | 7 | joint-validation | ok | Merge pull request #234 from tobbelobb/perf/ci-compiler-cache |
| 893e30203b | v2 252330bc2f7263ba6dfc | 2026-12-15T21:33 | 1/1 | 1.87 | 0.78 | 659 | 670 | 7 | joint-validation | ok | Merge pull request #232 from tobbelobb/perf/verification-evidence |
| 69bf71b784 | v2 252330bc2f7263ba6dfc | 2026-12-15T21:29 | 1/1 | 1.87 | 0.78 | 659 | 670 | 7 | joint-validation | ok | Merge pull request #233 from tobbelobb/perf/share-batch-builds |
| 18c73761cf | v2 cf139a5b4083f5a8dd8d | 2026-12-15T21:06 | 1/1 | 1.87 | 0.78 | 659 | 670 | 7 | joint-validation | ok | Merge pull request #231 from tobbelobb/perf/recorded-fit-cost |
| 3e1d633867 | v2 151f7dc0766771b893e1 | 2026-12-15T17:09 | 1/1 | 1.87 | 0.78 | 659 | 670 | 7 | joint-validation | ok | Merge pull request #225 from tobbelobb/consolidate/retire-ellipsoid-and-legacy-t |
| a41186c6b0 | v2 72132e762945d6f1dcca | 2026-12-15T16:55 | 1/1 | 1.87 | 0.78 | 659 | 670 | 7 | joint-validation | ok | Merge pull request #224 from tobbelobb/consolidate/slideprinter-in-joint-closure |
| 5bbc0e3c9b | v2 c87e0ae10b30195b90c2 | 2026-12-15T16:36 | 1/1 | 1.87 | 0.78 | 659 | 670 | 7 | joint-validation | ok | Merge pull request #227 from tobbelobb/simplify/rrf-host-stubs-and-shims |
| f49b13cc1d | v2 43f57d4d3777a256a4b6 | 2026-12-15T12:43 | 1/1 | 1.87 | 0.78 | 659 | 670 | 7 | joint-validation | ok | Merge pull request #220 from tobbelobb/simplify/integrations-shared-layers |
| 01de6fefb1 | v2 2d48d04bd70201a4078c | 2026-12-15T12:36 | 1/1 | 1.87 | 0.78 | 659 | 670 | 7 | joint-validation | ok | Merge pull request #222 from tobbelobb/simplify/autocal-control-js |
| 24391e1e6d | v2 1df0013678b2381a0ec7 | 2026-12-15T12:30 | 1/1 | 1.87 | 0.78 | 659 | 670 | 7 | joint-validation | ok | Merge pull request #221 from tobbelobb/simplify/research-python-and-dashboard |
| d42dd07dc8 | v2 1df0013678b2381a0ec7 | 2026-12-15T12:26 | 1/1 | 1.87 | 0.78 | 659 | 670 | 7 | joint-validation | ok | Merge pull request #213 from tobbelobb/simplify/klipper-unified-playback |
| f9ad17f1b4 | v2 cfea1875d734c992b953 | 2026-12-15T12:22 | 1/1 | 1.87 | 0.78 | 659 | 670 | 7 | joint-validation | ok | Merge pull request #217 from tobbelobb/simplify/hp-sim-3d-app-and-scene-loader |
| bb6898003a | v2 39108a1fe340b2c08dd7 | 2026-12-15T12:16 | 1/1 | 1.87 | 0.78 | 659 | 670 | 7 | joint-validation | ok | Merge pull request #216 from tobbelobb/simplify/scripts-python-and-rrf-host-dead |
| 69a56b3201 | v2 bfab0fe8616d400f852c | 2026-12-15T11:59 | 1/1 | 1.87 | 0.78 | 659 | 670 | 7 | joint-validation | ok | Merge pull request #214 from tobbelobb/simplify/src-js-dead-physics-and-render |
| 38b7c3709b | v2 af3c98bab22d6973459a | 2026-12-14T21:53 | 1/1 | 1.87 | 0.78 | 659 | 670 | 7 | joint-validation | ok | Merge pull request #212 from tobbelobb/audit/agent-instructions-and-guards |
| 05df543e35 | v2 add808ee3476188ce190 | 2026-12-14T16:24 | 1/1 | 1.87 | 0.78 | 659 | 670 | 7 | joint-validation | ok | Merge pull request #211 from tobbelobb/codex/spool-default-gates |
| 35d7d9945d | v2 6c580b7ce3cec0e4c6be | 2026-12-14T09:46 | 1/1 | 1.37 | 1.13 | 658 | 669 | 7 | joint-validation | ok | Merge pull request #210 from tobbelobb/autocal/halve-joint-calibration-time |
| 46c711ccc6 | v2 238ca08bdc187501ad20 | 2026-12-13T23:17 | 1/1 | 1.17 | 0.50 | 1490 | 1530 | 7 | joint-validation | ok | Merge pull request #209 from tobbelobb/autocal/machine-time |
| afb32c6951 | v2 0a65709dc52ab8240693 | 2026-12-13T18:20 | 1/1 | 1.16 | 0.55 | 1606 | 1646 | 7 | joint-validation | ok | Merge pull request #208 from tobbelobb/autocal/joint-consolidation |
| 75f4ee368d | v2 64d0b06245505626e97b | 2026-12-13T17:14 | 1/1 | 1.16 | 0.55 | 1606 | 1646 | 7 | joint-validation | ok | Merge pull request #207 from tobbelobb/autocal/joint-default |
| 5479a4c401 | v2 344a3ba7524d5b2ad37e | 2026-12-13T02:17 | 1/1 | 1.86 | 1.47 | 2089 | 2365 | 5 | good-fit | ok | Merge pull request #206 from tobbelobb/autocal/joint-load-history |
| 8f8a40722b | v2 9acb971c949d81dd7ea5 | 2026-12-13T00:34 | 1/1 | 1.86 | 1.47 | 2089 | 2365 | 5 | good-fit | ok | Merge pull request #205 from tobbelobb/autocal/sparse-joint-calibration |
| 20ad2c0c52 | v2 e6f2397a31506a3acad1 | 2026-12-12T15:29 | 1/1 | 1.86 | 1.47 | 2089 | 2363 | 5 | good-fit | ok | Merge pull request #204 from tobbelobb/research/sim-failure-hunt |
| 3449333f56 | v2 4fd46af77ac71731865a | 2026-12-11T21:34 | 1/1 | 1.86 | 1.47 | 2089 | 2363 | 5 | good-fit | ok | Merge pull request #203 from tobbelobb/autocal/hardware-observations |
| 5a1f01b181 | v2 274808a65cf563b6af3b | 2026-12-11T17:54 | 1/1 | 3.10 | 1.69 | unavailable | 2482 | 5 | good-fit | ok | Merge pull request #202 from tobbelobb/autocal/sweep-reliability |
| 12f6364be9 | v2 7ce06938559e9d982ec6 | 2026-12-11T11:26 | 1/1 | 3.36 | 1.79 | unavailable | 2480 | 5 | good-fit | ok | Merge pull request #200 from tobbelobb/physics/hp3-autocal-regression |
| df232dd183 | v2 7ce06938559e9d982ec6 | 2026-12-11T11:25 | 1/1 | 3.36 | 1.79 | unavailable | 2480 | 5 | good-fit | ok | Restricts research-program skill activation to explicit user driven invocations. |
| 3a48e2d43f | v2 7ce06938559e9d982ec6 | 2026-12-11T11:13 | 1/1 | 3.36 | 1.79 | unavailable | 2480 | 5 | good-fit | ok | Merge pull request #199 from tobbelobb/refactor/named-packed-layout |
| d47d3d087a | v2 24fbf51072ed27115995 | 2026-12-11T10:36 | 1/1 | 3.36 | 1.79 | unavailable | 2480 | 5 | good-fit | ok | Merge pull request #197 from tobbelobb/docs/post-unified-solver-staleness |
| 08803f127a | v2 4eaba4f5f463d716dd0e | 2026-12-11T10:30 | 1/1 | 3.36 | 1.79 | unavailable | 2480 | 5 | good-fit | ok | Merge pull request #198 from tobbelobb/tooling/reliable-research-workflows |
| d60e4cdb61 | v2 8a08eb4bbdde7160cabb | 2026-12-10T23:18 | 1/1 | 3.36 | 1.79 | unavailable | 2480 | 5 | good-fit | ok | Updates .gitignore |
| a6d10e8324 | v2 8a08eb4bbdde7160cabb | 2026-12-10T23:10 | 1/1 | 3.36 | 1.79 | unavailable | 2480 | 5 | good-fit | ok | Merge pull request #196 from tobbelobb/physics/unified-cable-solver |
| 2f337256aa | v2 9ae3e957ab0b7e7156b7 | 2026-12-10T18:45 | 1/1 | 3.61 | **1.61 ▲** | unavailable | 2382 | 5 | good-fit | ok | Merge pull request #194 from tobbelobb/physics/coupled-cable-solve |
| fceed731f9 | v2 d567c48f1073b22a0b6b | 2026-12-10T13:07 | 1/1 | 4.65 | 1.38 | unavailable | 2382 | 5 | good-fit | ok | Merge pull request #193 from tobbelobb/autocal/stiffness-acceptance |
| 805c7c760f | v2 336ff1fd4510bf21d778 | 2026-12-10T12:26 | 1/1 | 4.65 | 1.38 | unavailable | 2382 | 5 | good-fit | ok | Merge pull request #192 from tobbelobb/autocal/shared-range-physics |
| 42bd07f7ab | v2 7801f35cf3914051a771 | 2026-12-10T11:40 | 1/1 | **4.65 ▲** | 1.38 | unavailable | 2382 | 5 | good-fit | ok | Merge pull request #190 from tobbelobb/physics/a16-scene-initialization |
| ce2e08d486 | v2 471ccc7bc30ea3a715e0 | 2026-12-10T09:42 | 1/1 | 3.61 | 1.61 | unavailable | 2382 | 5 | good-fit | ok | Merge pull request #189 from tobbelobb/physics/b1-matched-contact |
| 36dd731c5c | v2 d0e477316408e606215a | 2026-12-10T08:47 | 1/1 | 4.65 | 1.38 | unavailable | 2382 | 5 | good-fit | ok | Merge pull request #187 from tobbelobb/physics/s5s6-material-payout |
| 3230f66195 | v2 2cba5028ca6fa3aef31c | 2026-12-09T16:24 | 1/1 | 4.64 | 1.39 | unavailable | 2381 | 5 | good-fit | ok | Merge pull request #185 from tobbelobb/physics/m8x3-simulator-proximal-readings |
| b42c89999d | v2 fabe085f1c164dcd1687 | 2026-12-09T10:37 | 1/1 | 3.39 | 1.21 | unavailable | 2633 | 6 | good-fit | ok | Merge pull request #179 from tobbelobb/physics/a3-force-station |
| 6938261567 | v2 8649c9ae99583fe14ebe | 2026-12-08T22:07 | 1/1 | 3.39 | 1.21 | unavailable | 2633 | 6 | good-fit | ok | Increases Claude compaction limit from 200k to 400k |
| 8b01dd5667 | v2 8649c9ae99583fe14ebe | 2026-12-08T22:05 | 1/1 | 3.39 | 1.21 | unavailable | 2633 | 6 | good-fit | ok | Update RRF and klipper submodule pointers to merged L1/L3/S4 tips |
| d12873c575 | v2 db9383f7d7a0e0b800e0 | 2026-12-08T22:04 | 1/1 | 3.39 | 1.21 | unavailable | 2633 | 6 | good-fit | ok | Merge pull request #176 from tobbelobb/physics/l1-l3-s4-decoupling |
| 470ead23f7 | v2 ab524cba5771c8eb9fb0 | 2026-12-08T15:26 | 1/1 | 3.48 | 1.72 | unavailable | 2623 | 6 | good-fit | ok | Merge pull request #174 from tobbelobb/physics/publish-dashboard-redirect |
| f4f39d1852 | v2 ab524cba5771c8eb9fb0 | 2026-12-08T14:58 | 1/1 | 3.45 | 1.69 | unavailable | 2625 | 6 | good-fit | ok | Merge pull request #173 from tobbelobb/physics/dashboard-backfill |
| 49f5d048c7 | v2 ab524cba5771c8eb9fb0 | 2026-12-08T14:17 | 1/1 | 3.45 | 1.69 | unavailable | 2625 | 6 | good-fit | ok | Merge pull request #172 from tobbelobb/physics/progress-dashboard |
| db4f74258e | v2 ab524cba5771c8eb9fb0 | 2026-12-08T00:43 | 1/1 | 3.48 | 1.72 | unavailable | 2623 | 6 | good-fit | ok | Merge pull request #171 from tobbelobb/physics/s5-s6-winding-history |
| 092831d9d6 | v2 6e6fdbbb6ce6d616f729 | 2026-12-06T11:31 | 1/1 | 3.35 | 1.38 | unavailable | 2631 | 6 | good-fit | ok | Merge pull request #168 from tobbelobb/physics/b1-numerical-contract |
| a691c7f12e | v2 2c4f24a1dc4abeee2385 | 2026-12-06T11:01 | 1/1 | 3.35 | 1.38 | unavailable | 2631 | 6 | good-fit | ok | Merge pull request #169 from tobbelobb/maintenance/rrf-upstream-pins |
| c71ff0b7cf | v2 b485fa8aa973f55715ea | 2026-12-06T01:50 | 1/1 | 3.35 | 1.38 | unavailable | 2631 | 6 | good-fit | ok | Merge pull request #167 from tobbelobb/physics/b1-sheave-transmission |
| c433ef5674 | v2 0b00eb9aaf8b146ab1af | 2026-12-05T14:22 | 1/1 | 3.04 | 1.70 | unavailable | 2627 | 6 | good-fit | ok | Merge pull request #166 from tobbelobb/physics/force-observation-contract |
| 5a22b7c199 | v2 f8e55ddabd0c0c67094c | 2026-12-04T15:47 | 1/1 | 3.35 | 1.38 | unavailable | 2631 | 6 | good-fit | ok | Merge pull request #164 from tobbelobb/physics/completion-dashboard |
| ac38ea2432 | v2 f8e55ddabd0c0c67094c | 2026-12-04T11:40 | 1/1 | 3.35 | 1.38 | unavailable | 2631 | 6 | good-fit | ok | Merge pull request #158 from tobbelobb/cdpr/shared-kinematics-contract |
| bd4861260e | v2 f8e55ddabd0c0c67094c | 2026-12-04T10:39 | 1/1 | 3.35 | 1.38 | unavailable | 2631 | 6 | good-fit | ok | Merge pull request #157 from tobbelobb/fix/rrf-host-file-completion |
| 9d64034fda | v2 e8e98d674c4cac7cc6d7 | 2026-12-03T21:56 | 1/1 | **3.35 ▲** | 1.38 | unavailable | 2631 | 6 | good-fit | ok | Merge pull request #155 from tobbelobb/cdpr/line-transforms |
| 65634fb572 | v2 4394477a2f4465e6a3af | 2026-12-03T19:29 | 1/1 | 3.04 | **1.70 ▲** | unavailable | 2627 | 6 | good-fit | ok | Merge pull request #153 from tobbelobb/physics/darus4614-circular-path |
| d2837111e1 | v2 4394477a2f4465e6a3af | 2026-12-03T18:39 | 1/1 | **3.35 ▲** | 1.38 | unavailable | 2631 | 6 | good-fit | ok | Merge pull request #154 from tobbelobb/docs/research-mcp-discovery |
| aeb9326099 | v2 4394477a2f4465e6a3af | 2026-12-03T18:02 | 1/1 | 3.04 | **1.70 ▲** | unavailable | 2627 | 6 | good-fit | ok | Merge pull request #152 from tobbelobb/t3/native-physics-generation-gc |
| d0e7d41004 | v2 78a9a782cde11b484d6b | 2026-12-03T16:47 | 1/1 | 3.35 | 1.38 | unavailable | 2631 | 6 | good-fit | ok | Merge pull request #151 from tobbelobb/t3/shift-left-autocal-ci |
| e99b0a154f | v2 d6afe492b559129687fc | 2026-12-03T13:20 | 1/1 | 3.35 | 1.38 | unavailable | 2631 | 6 | good-fit | ok | Merge pull request #149 from tobbelobb/physics/top-three-asymmetries |
| 38a1254ec8 | v2 c8a575ff79ff0a73229c | 2026-12-02T20:52 | 1/1 | **2.98 ▲** | 0.93 | **unavailable ▲** | 3031 | 6 | good-fit | ok | Adds research md files ownership plan to OSSIFICATION.md |
| 62d5dadc8b | v2 c8a575ff79ff0a73229c | 2026-12-02T20:48 | 1/1 | 1.81 | 0.85 | 3975 | 4489 | 11 | stable-estimate | ok | Some cleanup |
| e5fdb878f9 | v2 83917ec61c0dd4e816b8 | 2026-12-02T08:31 | 1/1 | 1.81 | 0.85 | 3975 | **4489 ▲** | 11 | stable-estimate | ok | hangprinter.org/resources: hp-sim -> hp-sim5 |
| 1bb6fcc469 | v2 83917ec61c0dd4e816b8 | 2026-12-02T08:30 | 1/1 | 2.98 | 0.93 | unavailable | 3031 | 6 | good-fit | ok | Merge pull request #145 from tobbelobb/t3/explicit-stream-origin |
| ba8da22b6e | v2 8e4c8038f15178865c96 | 2026-12-02T07:03 | 1/1 | 2.98 | 0.93 | unavailable | 3031 | 6 | good-fit | ok | Merge pull request #146 from tobbelobb/autocal/timeseries-compliance-sysid |
| 035ae5c91c | v2 9079d3978ed551c9941e | 2026-12-01T09:11 | 1/1 | 1.81 | **1.47 ▲** | 4077 | **4388 ▲** | 10 | stable-estimate | ok | Merge pull request #144 from tobbelobb/autocal/compliance-feedback |
| a935e89fe7 | v2 9079d3978ed551c9941e | 2026-12-01T09:08 | 1/1 | 2.97 | 1.04 | unavailable | 3116 | 6 | good-fit | ok | Merge pull request #143 from tobbelobb/autocal/compliance-feedback |
| 262171dfab | v2 6ae36ec9a61e93745068 | 2026-11-30T19:52 | 1/1 | 2.78 | 0.80 | unavailable | 3031 | 6 | good-fit | ok | Merge pull request #142 from tobbelobb/fix/hp5-profiled-bootstrap |

## slideprinter

| Commit | Fingerprint | Date | OK / runs | Accuracy | Precision | Converged | Total | Sweeps | Stop | Status | Subject |
|---|---|---|---:|---:|---:|---:|---:|---:|---|---|---|
| 34d659c3f5 | v2 ef65cec68780428fc161 | 2026-12-30T17:51 | 1/1 | 0.83 | 1.41 | 1004 | 1009 | 7 | joint-validation | ok | Merge pull request #315 from tobbelobb/t3/hp5-stress-homing |
| eb7407d043 | v2 80531275e9ea80fd9741 | 2026-12-29T19:13 | 1/1 | 0.83 | 1.41 | 1004 | 1009 | 7 | joint-validation | ok | Merge pull request #313 from tobbelobb/t3/perfect-tracking-calibration-investiga |
| 976891a69a | v2 062e71c3d3f9a26d14b3 | 2026-12-28T10:52 | 1/1 | 0.70 | 0.54 | 997 | 1003 | 7 | joint-validation | ok | Merge pull request #311 from tobbelobb/t3/calibration-to-print |
| a52211216e | v2 8e9aeadb026c603d7915 | 2026-12-27T15:41 | 1/1 | 0.70 | 0.54 | 997 | 1003 | 7 | joint-validation | ok | Merge pull request #310 from tobbelobb/t3/physics-gap-ranking |
| 6a33693c9a | v2 8e9aeadb026c603d7915 | 2026-12-27T15:40 | 1/1 | 0.70 | 0.54 | 997 | 1003 | 7 | joint-validation | ok | Merge pull request #309 from tobbelobb/t3/collector-stop-and-gap-ranking |
| e0f08a5c11 | v2 518ee468712adcb446be | 2026-12-27T12:10 | 1/1 | 0.70 | 0.54 | 997 | 1003 | 7 | joint-validation | ok | Merge pull request #308 from tobbelobb/t3/autocal-shared-range-model |
| 2965e8cca9 | v2 daa32c27c29ba255a8f1 | 2026-12-27T10:50 | 1/1 | 0.70 | 0.54 | 997 | 1003 | 7 | joint-validation | ok | Merge pull request #306 from tobbelobb/t3/rrf-motion-memory |
| 0531261ed1 | v2 2b266130efd115c40bc9 | 2026-12-27T07:51 | 1/1 | 0.70 | 0.54 | 997 | 1003 | 7 | joint-validation | ok | Merge PR #304 into landing/pr-295-307 |
| bcda08e79e | v2 94f70460782a3ce0e42b | 2026-12-27T07:15 | 1/1 | 0.70 | 0.54 | 997 | 1003 | 7 | joint-validation | ok | Merge pull request #298 from tobbelobb/t3/autocal-probe-modules |
| c160b7a149 | v2 88584ef4d38141f70b75 | 2026-12-27T07:14 | 1/1 | 0.70 | 0.54 | 997 | 1003 | 7 | joint-validation | ok | Merge pull request #297 from tobbelobb/t3/simulator-physics-modules |
| dd5742196a | v2 7f118fcae9d30408aa0f | 2026-12-27T07:14 | 1/1 | 0.70 | 0.54 | 997 | 1003 | 7 | joint-validation | ok | Merge pull request #296 from tobbelobb/t3/portable-kinematics |
| 4b20892361 | v2 ec9adba025f0796c073a | 2026-12-26T13:52 | 1/1 | 0.70 | 0.54 | 997 | 1003 | 7 | joint-validation | ok | Merge pull request #294 from tobbelobb/t3/cross-boundary-invariants |
| 01ee9ab22f | v2 4df8ddbe73f42dc4bcf9 | 2026-12-26T09:03 | 1/1 | 0.30 | 1.81 | 973 | 983 | 6 | joint-validation | ok | Keep both clay printing downloads available on Pages from the pinned release |
| 914cd565b6 | v2 4df8ddbe73f42dc4bcf9 | 2026-12-26T08:59 | 1/1 | 0.30 | 1.81 | 973 | 983 | 6 | joint-validation | ok | Publish the tested simulator and physics dashboard directly to Pages with compre |
| bca131c3f1 | v2 4df8ddbe73f42dc4bcf9 | 2026-12-25T23:18 | 1/1 | 0.30 | 1.81 | 973 | 983 | 6 | joint-validation | ok | Verify slim checkout assets and builds, preserve physics history and test the st |
| 2d8e274107 | v2 4df8ddbe73f42dc4bcf9 | 2026-12-25T22:31 | 1/1 | 0.30 | 1.81 | 973 | 983 | 6 | joint-validation | ok | Slim repo, generate physics map, and add fast T0 semantic invariants |
| 299282320e | v2 4df8ddbe73f42dc4bcf9 | 2026-12-25T09:01 | 1/1 | 0.30 | 1.81 | 973 | 983 | 6 | joint-validation | ok | Merge pull request #292 from tobbelobb/t3/calibrated-copacabana-headline |
| 8de729141b | v2 4df8ddbe73f42dc4bcf9 | 2026-12-24T22:37 | 1/1 | 0.30 | 1.81 | 973 | 983 | 6 | joint-validation | ok | Merge pull request #291 from tobbelobb/t3/bake-scene-lifts-into-usda |
| c1a3ab2913 | v2 da6aa6e6a49549658be1 | 2026-12-24T20:37 | 1/1 | 0.30 | 1.81 | 973 | 983 | 6 | joint-validation | ok | Merge pull request #290 from tobbelobb/t3/slideprinter-rest-on-bed |
| cbde4809b6 | v2 27bcacea57c68d0cb209 | 2026-12-24T14:30 | 1/1 | 0.30 | 1.81 | 973 | 983 | 6 | joint-validation | ok | Merge pull request #279 from tobbelobb/t3/compile-gcode-default-machine |
| cb44447cdc | v2 27bcacea57c68d0cb209 | 2026-12-24T14:25 | 1/1 | 0.30 | 1.81 | 973 | 983 | 6 | joint-validation | ok | Merge pull request #284 from tobbelobb/t3/realistic-odrive-servos |
| c256099b60 | v2 e51b167151564d74a0e4 | 2026-12-24T14:24 | 1/1 | 0.30 | 1.81 | 973 | 983 | 6 | joint-validation | ok | Merge pull request #283 from tobbelobb/t3/realistic-stepper-odrive-motors |
| f035dfe210 | v2 fc3d63b47bbc8f5cc081 | 2026-12-24T14:23 | 1/1 | 0.30 | 1.81 | 973 | 983 | 6 | joint-validation | ok | Merge pull request #281 from tobbelobb/t3/interpolate-spool-motor-target |
| a6facde361 | v2 15c32fb91e11690fd318 | 2026-12-24T14:23 | 1/1 | 0.30 | 1.81 | 973 | 983 | 6 | joint-validation | ok | Merge pull request #282 from tobbelobb/t3/fix-homing-buildup-exact-root |
| ac74dae6cc | v2 97b534242ad511c09f02 | 2026-12-23T10:48 | 1/1 | 0.30 | 1.81 | 973 | 983 | 6 | joint-validation | ok | Merge pull request #274 from tobbelobb/t3/line-bed-short-rule |
| a2f0691a2d | v2 b060b90fbda70fba673d | 2026-12-23T10:29 | 1/1 | 0.30 | 1.81 | 973 | 983 | 6 | joint-validation | ok | Merge pull request #271 from tobbelobb/t3/line-collision-bed-reach |
| fb4be8425d | v2 7923e640e00a73c3d4f3 | 2026-12-23T10:28 | 1/1 | 0.30 | 1.81 | 973 | 983 | 6 | joint-validation | ok | Merge pull request #270 from tobbelobb/t3/line-collision-prints-solver |
| 5302fed099 | v2 f0ec318383eda5712dc2 | 2026-12-23T10:27 | 1/1 | 0.30 | 1.81 | 973 | 983 | 6 | joint-validation | ok | Merge pull request #273 from tobbelobb/t3/fewer-trip-wires |
| 0e96e5b4d7 | v2 f0ec318383eda5712dc2 | 2026-12-23T10:20 | 1/1 | 0.30 | 1.81 | 973 | 983 | 6 | joint-validation | ok | Merge pull request #268 from tobbelobb/t3/line-collision-prints-visual |
| 4fcd25ed79 | v2 74e237959c13ad2f3609 | 2026-12-23T10:18 | 1/1 | 0.30 | 1.81 | 973 | 983 | 6 | joint-validation | ok | Merge pull request #267 from tobbelobb/t3/line-collision-solver-visuals |
| 2e3f257419 | v2 c9e399e834df2a0d02ae | 2026-12-23T10:04 | 1/1 | 0.30 | 1.81 | 973 | 983 | 6 | joint-validation | ok | Merge pull request #272 from tobbelobb/ci/parallel-homing |
| ddc085bce8 | v2 c9e399e834df2a0d02ae | 2026-12-23T09:13 | 1/1 | 0.30 | 1.81 | 973 | 983 | 6 | joint-validation | ok | Merge pull request #266 from tobbelobb/perf/realistic-lines |
| 0c3cd7a883 | v2 168cd501ca9d0823397c | 2026-12-22T21:38 | 1/1 | 0.30 | 1.81 | 973 | 983 | 6 | joint-validation | ok | Merge pull request #262 from tobbelobb/feat/strain-storage-tuning |
| b193ccd198 | v2 8a5639e526f974e2f1bb | 2026-12-22T19:04 | 1/1 | 0.30 | 1.81 | 973 | 983 | 6 | joint-validation | ok | Merge pull request #260 from tobbelobb/chore/silence-coderabbit |
| e6230e1fa1 | v2 8a5639e526f974e2f1bb | 2026-12-22T19:02 | 1/1 | 0.30 | 1.81 | 973 | 983 | 6 | joint-validation | ok | Merge pull request #259 from tobbelobb/fix/footguns |
| 2dc52674c0 | v2 bc62eeb2004d9fff5278 | 2026-12-22T18:09 | 1/1 | 0.30 | 1.81 | 973 | 983 | 6 | joint-validation | ok | Merge pull request #257 from tobbelobb/feat/g28-torque-homing |
| 373fdc583e | v2 5aef53d66ab355721288 | 2026-12-22T14:40 | 1/1 | 0.30 | 1.81 | 973 | 983 | 6 | joint-validation | ok | Merge pull request #256 from tobbelobb/feat/skipped-step-voice |
| 9190bb8122 | v2 5aef53d66ab355721288 | 2026-12-22T14:40 | 1/1 | 0.30 | 1.81 | 973 | 983 | 6 | joint-validation | ok | Merge pull request #255 from tobbelobb/fix/startup-line-tension |
| 33a8c33cd3 | v2 47a6d0cb63705a10a9a0 | 2026-12-22T13:55 | 1/1 | 0.30 | 1.81 | 973 | 983 | 6 | joint-validation | ok | Merge pull request #254 from tobbelobb/fix/hp4-junction-speed |
| 167983ec1a | v2 576a8c12aec0926364d5 | 2026-12-22T13:27 | 1/1 | 0.30 | 1.81 | 973 | 983 | 6 | joint-validation | ok | Merge pull request #252 from tobbelobb/ci/left-shift-tests |
| 69214017e7 | v2 e33ffb2a66d7d9620853 | 2026-12-22T11:34 | 1/1 | 0.30 | 1.81 | 973 | 983 | 6 | joint-validation | ok | Merge pull request #249 from tobbelobb/ci/fast-static-analysis |
| b6ce72ec86 | v2 f81e5f1aad82454c4ab5 | 2026-12-22T11:33 | 1/1 | 0.30 | 1.81 | 973 | 983 | 6 | joint-validation | ok | Merge pull request #250 from tobbelobb/fix/rrf-disconnect-crash |
| 3cddb543dd | v2 012b33e988f56a49cca6 | 2026-12-22T11:27 | 1/1 | 0.30 | 1.81 | 973 | 983 | 6 | joint-validation | ok | Merge pull request #248 from tobbelobb/fix/rrf-host-and-compile-minor |
| 78cbf68ec0 | v2 281538b5662fd719bfa4 | 2026-12-22T11:15 | 1/1 | 0.30 | 1.81 | 973 | 983 | 6 | joint-validation | ok | Merge pull request #247 from tobbelobb/fix/contact-and-app-minor |
| 494e981242 | v2 5c6bb7acd1a31b99f204 | 2026-12-22T11:03 | 1/1 | 0.30 | 1.81 | 973 | 983 | 6 | joint-validation | ok | Merge pull request #246 from tobbelobb/fix/firmware-playback-gaps |
| 32fec61cbf | v2 922b174ff9fea09577bb | 2026-12-22T10:54 | 1/1 | 0.30 | 1.81 | 973 | 983 | 6 | joint-validation | ok | Merge pull request #245 from tobbelobb/fix/autocal-apply-safeguards |
| ef5e632713 | v2 f543461b51652f180891 | 2026-12-22T10:54 | 1/1 | 0.30 | 1.81 | 973 | 983 | 6 | joint-validation | ok | Merge pull request #244 from tobbelobb/fix/app-asap-replay-trace |
| 1e72da72bf | v2 f543461b51652f180891 | 2026-12-22T10:54 | 1/1 | 0.30 | 1.81 | 973 | 983 | 6 | joint-validation | ok | Merge pull request #243 from tobbelobb/fix/klipper-idle-wrap |
| 2a733420d4 | v2 dbdc15ddfffe341727eb | 2026-12-22T10:53 | 1/1 | 0.30 | 1.81 | 973 | 983 | 6 | joint-validation | ok | Merge pull request #242 from tobbelobb/fix/rrf-live-long-moves |
| e9d70a725e | v2 7f80d94c0251a510e4a7 | 2026-12-22T10:53 | 1/1 | 0.30 | 1.81 | 973 | 983 | 6 | joint-validation | ok | Merge pull request #241 from tobbelobb/fix/layered-spool-drift |
| 417356c6ce | v2 244b5ba91fbf3bd315b3 | 2026-12-22T10:32 | 1/1 | 0.30 | 1.81 | 973 | 983 | 6 | joint-validation | ok | Adds .coderabbit.yaml |
| 120416e4c9 | v2 244b5ba91fbf3bd315b3 | 2026-12-22T10:30 | 1/1 | 0.30 | 1.81 | 973 | 983 | 6 | joint-validation | ok | Merge pull request #240 from tobbelobb/investigate/hp3-d-recovery |
| 2817abe508 | v2 5e8248a26f6a3c8591c7 | 2026-12-22T09:56 | 1/1 | 0.30 | 1.81 | 973 | 983 | 6 | joint-validation | ok | Merge pull request #239 from tobbelobb/fix/hp3-print-side-contact |
| 65b18a3662 | v2 17769504bc10f95f5594 | 2026-12-21T15:38 | 1/1 | 0.30 | 1.81 | 973 | 983 | 6 | joint-validation | ok | Check bed clearance and cable geometry across all print installations |
| f3790c093d | v2 6a31a8b96365559bc41c | 2026-12-21T15:02 | 1/1 | 0.30 | 1.81 | 973 | 983 | 6 | joint-validation | ok | Merge pull request #238 from tobbelobb/hangprinter-org-realistic-default |
| 80b51deeb4 | v2 6a31a8b96365559bc41c | 2026-12-21T14:54 | 1/1 | 0.30 | 1.81 | 973 | 983 | 6 | joint-validation | ok | Merge pull request #237 from tobbelobb/t3/fix-unreviewed-main-commits |
| 1704980e60 | v2 e09f5265dcde8df53e78 | 2026-12-21T13:45 | 1/1 | 0.30 | 1.81 | 973 | 983 | 6 | joint-validation | ok | Mount folded bearing holders and ceramic guides in the rigid frame to prevent fl |
| f3650962ae | v2 c7d4087899a22d9e48f2 | 2026-12-17T21:21 | 1/1 | 0.30 | 1.81 | 973 | 983 | 6 | joint-validation | ok | Unify Hangprinter pages, start the intro on request and pause the embedded simul |
| 774f98d38a | v2 aa1537dbd1ea2adcea54 | 2026-12-17T19:07 | 1/1 | 0.30 | 1.81 | 973 | 983 | 6 | joint-validation | ok | Show Finish ASAP progress and let users cancel or reset multi-machine prints |
| 916bbcac12 | v2 f7d9ba4597f499391e63 | 2026-12-15T22:53 | 1/1 | 0.30 | 1.81 | 973 | 983 | 6 | joint-validation | ok | Merge pull request #235 from tobbelobb/perf/feedback-latency |
| 4b7fba2ed2 | v2 f7d9ba4597f499391e63 | 2026-12-15T21:47 | 1/1 | 0.30 | 1.81 | 973 | 983 | 6 | joint-validation | ok | Merge pull request #230 from tobbelobb/perf/share-autocal-verification |
| 4ae6ac7c98 | v2 f7d9ba4597f499391e63 | 2026-12-15T21:45 | 1/1 | 0.30 | 1.81 | 973 | 983 | 6 | joint-validation | ok | Merge pull request #229 from tobbelobb/perf/empirical-verification-pillar1 |
| ae6b00229e | v2 50245029376ae7e4dc85 | 2026-12-15T21:35 | 1/1 | 0.17 | 0.64 | 969 | 979 | 6 | joint-validation | ok | Merge pull request #234 from tobbelobb/perf/ci-compiler-cache |
| 893e30203b | v2 50245029376ae7e4dc85 | 2026-12-15T21:33 | 1/1 | 0.17 | 0.64 | 969 | 979 | 6 | joint-validation | ok | Merge pull request #232 from tobbelobb/perf/verification-evidence |
| 69bf71b784 | v2 50245029376ae7e4dc85 | 2026-12-15T21:29 | 1/1 | 0.17 | 0.64 | 969 | 979 | 6 | joint-validation | ok | Merge pull request #233 from tobbelobb/perf/share-batch-builds |
| 18c73761cf | v2 59ba9656e1f7d16ae760 | 2026-12-15T21:06 | 1/1 | 0.17 | 0.64 | 969 | 979 | 6 | joint-validation | ok | Merge pull request #231 from tobbelobb/perf/recorded-fit-cost |
| 3e1d633867 | v2 ff73fce5e105e488118e | 2026-12-15T17:09 | 1/1 | 0.17 | 0.64 | 969 | 979 | 6 | joint-validation | ok | Merge pull request #225 from tobbelobb/consolidate/retire-ellipsoid-and-legacy-t |
| a41186c6b0 | v2 4a5eb4d1396e2c46c18f | 2026-12-15T16:55 | 1/1 | 0.17 | 0.64 | 969 | 979 | 6 | joint-validation | ok | Merge pull request #224 from tobbelobb/consolidate/slideprinter-in-joint-closure |
