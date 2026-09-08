# Actionable review fixes

## Plan

1. CFD result identity and retries (findings 1, 3, 4): invalidate completed-result references when prepared hashes change; verify embedded FGFLOW identity; accept only completed steady statuses with readable artifacts; stamp retained captures with their own solve/capture identity so a separate prepare cannot relabel old files; use solver-complete runtime recapture for capture changes.
2. Collector transactions (finding 2): preserve the live collector and its build state for unchanged generations; invalidate replaced generations before installing their snapshots.
3. Native persistence and ownership (findings 5, 6): serialize face source mappings with archived geometry, restore them on load, and close registered XCAF documents through shared ownership and scope cleanup, including failures and temporary exports.
4. Transient metrics (finding 7): compute gross flow from signed net and reverse magnitudes.
5. Verification: add focused regression tests for all seven findings, then run managed CAD/CFD suites and native CAD/im3d CTest. Record actual validation and remaining acceptance limits here.

## Implementation

All seven findings are addressed. The original audit remains in [CODE_REVIEW.md](CODE_REVIEW.md).

| Finding | Implemented change | Regression evidence |
| --- | --- | --- |
| 1. Stale CFD results relabeled during preparation | Preparation clears result references when their mesh, solve, capture, or storage inputs change. FGFLOW cache reads check embedded solve/capture hashes. | Changed inputs followed by prepare, save, reload, and prepare again cannot restore old results; embedded identity mismatches are rejected. |
| 2. Detached collector build state | Transactions preserve live collectors at unchanged generations and retire build state for replaced or removed collectors. | An unrelated transaction preserves a build completing before or after commit; an edited collector rejects publication from its old request. |
| 3. Failed steady runs cached | Only completed steady statuses with readable result artifacts qualify for reuse; failed or incomplete caches fall through to execution. | Failed/cancelled statuses and missing/malformed artifacts are rejected, while completed statuses remain reusable. |
| 4. Retained captures reused after angle changes | Successful capture copies receive a separate solve/capture identity file. Reuse requires both identities to match; otherwise the existing WSL solver checkpoint can recapture. | Changed output angles fail reuse even after repeated preparation; compression-only changes preserve reuse. |
| 5. Lost face provenance on XCAF reload | XCAF archives store and restore face-to-source mappings for runners, hidden collector members, and collectors. | Managed tests compare complete face source mappings across two save/load cycles; native tests check restored hidden-member and collector sources. |
| 6. Registered OCCT documents leaked | Shared owners close imported/archive documents when their final dependent part is released; scoped owners close export and CFD documents, including failures. | A native test checks OCCT's registered document count through repeated exports, shared archives, replacements, disposal, CFD imports, and failed operations. |
| 7. Incorrect transient backflow fraction | Gross flow uses signed net flow plus twice the reverse-flow magnitude. | Fully reversed flow gives 1; mixed, forward-only, and zero-flow cases cover both inlet and outlet metrics. |

Failure-path testing also found that OCCT can report a successful XCAF save when the parent directory does not exist. The native save API now rejects that path and directory targets, while still releasing its temporary document.

Compatibility: the exact-builder version now invalidates old archived geometry that lacks provenance, so it rebuilds. The CFD postprocessing version advances to 10 so cached summaries do not retain the old metric. Retained transient captures without an identity file are recaptured before reuse.

## Validation

- Release managed CAD suite: 98/98 passed, including native integration tests.
- Release CFD suite: 56/56 passed.
- Release native CAD build and CTest: 3/3 passed.
- Release native im3d CTest: 1/1 passed.
- `git diff --check`: passed.

The managed test builds include the application and its project dependencies. No full WSL/OpenFOAM solve, interactive viewport session, or GPU CFD acceptance run was performed. CFD cache and numerical fixes are covered by regression tests and control-flow inspection; those are not end-to-end solver acceptance.
