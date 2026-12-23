# Static analysis

Run `npm run lint` before the longer suites. See [setup](../README.md#set-up-a-clone-or-worktree).
The [runner](../scripts/lint.sh) uses Git to find tracked and new non-ignored
files, including local edits. Submodules, archived research runs, reference
code and documentation examples stay out of the scan. Clippy builds the
solver's targets, including examples and tests, without running them.

| Check | What to look for |
| --- | --- |
| [Oxlint](../.oxlintrc.json) | Undefined names, unused bindings, missing exports, expressions with no effect, focused Jest tests, incomplete assertions and rethrown errors that lose their cause |
| [Type-aware JavaScript checks](../tsconfig.lint.json) | Unhandled promises in the app, site, integrations, Autocal control code and scripts. Inference can miss calls through untyped callbacks. Node test registration intentionally returns a promise that the runner manages. |
| [Ruff](../ruff.toml) | Pyflakes, Pylint errors and Bugbear checks for problems such as unbound names, mutable defaults, loop variables overwriting their input and asyncio tasks that nothing holds |
| Actionlint | GitHub workflow syntax and expressions, and ShellCheck warnings in `run` steps |
| ShellCheck | Warnings and errors in shell scripts, including unchecked directory changes and accidental word splitting |
| Clippy | Correctness and suspicious code in the Rust cable solver |

## Why these checks

We ran the rules on both sides of two historical fixes.

* Before `fe980823a`, four inner declarations of `sA` and `sB` discarded
  computed arc lengths. Oxlint reported all four as unused. The warnings
  disappeared when the code assigned the outer variables.
* Before `cbecb077f`, the sweep read lengths before waiting for stable
  encoders. Type-aware lint flagged the dropped promise on line 656.
  Awaiting the call cleared that finding.

The changed files in the stacked PRs #241–246 at `9f05800e7` had two findings,
both already on main at `30f348f67`. A preset button dropped a promise and a
regular expression escaped a literal dot inside a character class. The checks
did not detect the underlying spool drift, timing, replay or firmware problems.
Keep the behavioral regressions and [kinematics checks](../scripts/test_kinematics.sh).

## Maintaining the rules

Prefer a local correction. Await work that the next step depends on. For
independent UI work, handle failures where they can be reported. If a
diagnostic is intentional, suppress that rule on the affected line with a
short reason, as in the sparse-coordinate test. Keep exceptions for dynamic
Python namespaces in the Ruff configuration.

When upgrading tools or enabling rules, scan the whole working tree first.
Check representative findings before applying automated fixes. For example,
several Python modules re-export imports used by other modules, and trimming
those imports can break callers. Keep formatting changes separate from
correctness fixes so a reviewer can see any behavior changes.
