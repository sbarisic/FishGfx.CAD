# Source review — 2026-09-08

Reviewed revision: `5f7bb1b0480f18b4cc083f9e60bf3539d592490f`.

Seven actionable findings: one P1 and six P2. Four were reproduced with focused programs against the built libraries; three follow directly from the CFD cache control flow. This records the original audit before implementation; the fixes and validation are tracked in [FIX_PLAN.md](FIX_PLAN.md).

## Findings

### 1. [P1] Preparing a case gives old results the new computation hashes

Location: [Program.cs:1122](E:/Projects/FishGfx.CAD/FishGfx.CFD/Program.cs:1122).

`PrepareCore` replaces `MeshHash`, `SolveHash`, `CaptureHash`, and `ResultHash`, retains `Results`, and saves that combination before any solve or result ingestion. The public `prepare` command therefore associates an existing result with the newly prepared problem. The next `run` compares the freshly saved hashes and can return a cache hit for the old result. The transient cache verifies the file checksum and frame count, but does not compare the FGFLOW header's solve/capture hashes to the case.

A concrete trigger is a solved case followed by a solver/template/toolchain change, `prepare`, and `run`. Directly editing numerical settings in a case file has the same effect. An interrupted run after preparation also leaves this association persisted. This can silently present an earlier simulation as the result of the new configuration.

Keep prepared-input identity separate from completed-result identity. When input hashes change, invalidate the corresponding result references before persisting the new preparation. Verify result-embedded hashes when accepting a cache hit.

Evidence: traced `Prepare`, `PrepareCore`, steady `Run`, and `RunTransient`. A full OpenFOAM solve was not run for this finding.

### 2. [P2] Collector transactions detach unrelated in-flight build state

Location: [ManifoldProject.cs:584](E:/Projects/FishGfx.CAD/FishGfx.CadKernel/ManifoldProject.cs:584).

Every collector transaction replaces all collectors with deep clones, including collectors that the transaction did not edit. `DeepClone` also creates a new `CadExactBuildState`. Meanwhile, regeneration requests retain the original state object, and both worker publication and UI completion publish through that retained object.

Creating or editing collector B while collector A is building can therefore leave A's current project state permanently `Building`, even though its worker committed the native geometry and the UI displayed completion. Save/export sees A as non-current and unnecessarily rebuilds it. Transactions during other asynchronous outcomes can similarly leave stale status and diagnostics.

Preserve the live state identity of unchanged collectors, or resolve and validate the current owner when applying build results. Do not copy mutable build coordination state as if it were graph snapshot data.

Focused reproduction: create a collector, mark its state requested/building, commit another collector transaction, then publish through the worker's retained state. Output:

```text
COLLECTOR STATE: worker=Current, current project=Building, same object=False
```

This reproduces the state-ownership failure without depending on GUI timing.

### 3. [P2] A failed steady run cannot be retried with unchanged settings

Location: [Program.cs:535](E:/Projects/FishGfx.CAD/FishGfx.CFD/Program.cs:535).

The cache condition accepts any non-null `Results.Steady`, including `FatalError` and `Cancelled`. Those outcomes are persisted by the normal run path. On a retry with matching hashes, the application attempts to verify old VTK output instead of starting OpenFOAM. A failure before VTK generation consequently produces another exception and never reaches the solver. If older VTK files remain, the failed summary can instead remain cached.

Only accept reusable completed statuses with verified matching artifacts. Failed, cancelled, missing, or invalid caches should fall through to a new run.

Evidence: traced the failed-summary write and subsequent retry branch. No live solver failure was induced.

### 4. [P2] Retained capture reuse ignores changes to capture settings

Location: [Program.cs:637](E:/Projects/FishGfx.CAD/FishGfx.CFD/Program.cs:637).

`reuseCapture` checks only `SolveHash` and the presence of retained output. Capture settings intentionally have their own `CaptureHash`, so changing `RetainedOutputAngleDegrees` leaves `SolveHash` unchanged. The application re-ingests the previous VTK capture instead of rerunning capture from the retained solver states. For example, changing retained output from 4 degrees to 2 degrees selects the old 180-frame capture, then fails verification because 360 frames are required.

Require matching capture identity for VTK reuse. When only the capture changes, use the existing solver-complete runtime to regenerate the requested capture. Retain the current reuse behavior for storage/compression-only changes.

Evidence: traced hash construction, retained-capture selection, and `VerifyTransientFrames`' expected-frame-count check. No live recapture was run.

### 5. [P2] Save/reopen discards the face provenance used for selection

Location: [CadKernel.Persistence.inl:425](E:/Projects/FishGfx.CAD/FishGfx.CadKernel.Native/src/CadKernel.Persistence.inl:425).

The archive stores shapes, gas openings, names, and membership, but does not persist or restore `runner_record.sources` or the corresponding collector face sources. Reloaded tessellation consequently has no face-to-node references. `OpenProject` displays this geometry and can regard it as current; restoring evaluations does not rebuild native provenance.

After reopening, clicking a standalone runner face cannot select its generating graph node. Collector meshes also lose the source information that routes a click to the member runner or collector inlet. Rebuild Exact restores the references, but reopening a current project should preserve selection behavior.

Persist stable source mappings against the archived faces, or explicitly restore them before exposing loaded geometry as fully current.

Focused reproduction: build the default runner, tessellate, save XCAF, reload into the document, and tessellate again:

```text
PICKING: faces with sources before=8, after=0, total faces=8
```

### 6. [P2] Native document destruction leaves imported XCAF documents registered

Location: [CadKernel.Documents.inl:17](E:/Projects/FishGfx.CAD/FishGfx.CadKernel.Native/src/CadKernel.Documents.inl:17); allocation at [CadKernel.cpp:554](E:/Projects/FishGfx.CAD/FishGfx.CadKernel.Native/src/CadKernel.cpp:554).

STEP import creates an application-registered XCAF document. Destroying `fgcad_document` only deletes its C++ records; it never closes the imported document through the Open CASCADE application. Replacing parts and reopening projects also release records without closing the registered source documents. Repeated operations retain documents and their geometry for the process lifetime. The STEP export paths likewise create temporary XCAF documents without the close performed by successful XCAF saves.

Give registered XCAF documents explicit ownership and close them on replacement, final release, and exception paths. Multiple parts can share one loaded source document, so cleanup must account for shared ownership.

Focused native reproduction: import the flange fixture and destroy the CAD document three times, querying `XCAFApp_Application::NbDocuments()`:

```text
documents before=0
after import/destroy 1: status=0, documents=1
after import/destroy 2: status=0, documents=2
after import/destroy 3: status=0, documents=3
```

### 7. [P2] Reverse-flow fractions understate net-reversed flow

Location: [CfdMetrics.cs:29](E:/Projects/FishGfx.CAD/FishGfx.CFD/CfdMetrics.cs:29).

Gross flow is calculated as `Abs(net) + 2 * reverse`. With forward magnitude F and reverse magnitude R, net flow is F-R and gross magnitude is F+R, which equals `net + 2 * reverse`. Taking the absolute value of net double-counts the negative-net contribution. An entirely reversed patch is reported as one-third backflow instead of 100%, affecting both inlet and outlet transient diagnostics.

Accumulate forward and reverse magnitudes explicitly, or use signed net plus twice reverse magnitude for the denominator. Cover entirely reversed and mixed-but-net-reversed patches.

Focused reproduction with triangular inlet/outlet patches whose velocities are entirely reversed:

```text
REVERSE: inlet=0.3333333333333333, outlet=0.3333333333333333, expected=1 for entirely reversed flow
```

## Validation and scope

- Managed CAD suite: 94 passed, 0 failed, 0 skipped, Release.
- Managed CFD suite: 39 passed, 0 failed, 0 skipped, Release.
- Native CAD CTest: 2/2 passed, Release.
- Native im3d CTest: 1/1 passed, Release.
- Managed tests built their referenced application/library projects and native CAD/im3d targets.
- Focused managed and native repro programs were built outside the repository in `C:/Users/cartm/AppData/Local/Temp/fishgfx-cad-review-20260908`.

The review covered the first-party CAD model and worker, graph/collector transactions, persistence and export, native geometry lifecycle, editor regeneration and selection, im3d integration, and CFD preparation/result/cache paths. Review depth was concentrated on state ownership, persistence, and result correctness. The pinned FishGfx/FishUI and vendored im3d implementations were treated as dependencies; this is not an exhaustive audit of their upstream source.

No interactive graphical acceptance session or full WSL CPU/GPU CFD solve was performed. Passing suites do not establish those acceptance results. The seven findings above distinguish executed reproductions from control-flow evidence.
