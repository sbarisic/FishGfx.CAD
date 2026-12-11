# FishGfx.CAD

FishGfx.CAD is a Windows x64/.NET 10 parametric CAD application for designing exhaust runners and collector systems. FishGfx and FishUI provide the viewport and desktop interface, while Open CASCADE owns exact STEP/XCAF geometry, B-rep construction, validation, tessellation, and export.

![FishGfx.CAD editing a cubic Bezier exhaust runner](images/bezier_example.png)

## Examples

| Imported STEP flange | Parametric loft transitions |
| --- | --- |
| ![An imported four-port flange with detected mate profiles](images/imported_flange.png) | ![Four runners with editable loft-transition nodes](images/loft_example.png) |
| **Assembled four-runner manifold** | **Collector and outlet geometry** |
| ![A completed four-runner exhaust manifold](images/manifold_example.png) | ![The manifold collector and outlet viewed from below](images/holes_example.png) |

## Repository layout

- `FishGfx.CadKernel` — managed CAD contracts, document worker, persistence, diagnostics, and native ownership.
- `FishGfx.CadKernel.Native` — C++17/Open CASCADE implementation and native tests.
- `FishGfx.Im3d` — managed im3d interaction and FishGfx rendering adapter.
- `FishGfx.Im3d.Native` — pinned C++17 im3d bridge and native tests.
- `FishGfx.ManifoldCad` — desktop application, runner graph, collector model, viewport, and editor.
- `FishGfx.ManifoldCad.Tests` — managed, persistence, relationship, and graphical acceptance tests.
- `external/FishGfx` — pinned renderer repository submodule, including its FishUI submodule.

## Prerequisites

- Windows x64.
- Visual Studio 2022 with Desktop development with C++ and CMake tools.
- .NET 10 SDK.
- Git with submodule support.

Open CASCADE is restored from the manifest-pinned vcpkg baseline into ignored local build directories. It does not need to be installed globally.

## Clone and build

Clone recursively, then run the bootstrap script from PowerShell:

```powershell
git clone --recursive https://github.com/sbarisic/FishGfx.CAD.git
Set-Location FishGfx.CAD
.\tools\bootstrap-manifold-cad.ps1 -Configuration Release
```

For an existing checkout:

```powershell
git submodule update --init --recursive
.\tools\bootstrap-manifold-cad.ps1 -Configuration Release
```

The script bootstraps the ignored `.tools/vcpkg` checkout, builds and runs CTest for both native projects, runs the managed test suite, and builds `FishGfx.CAD.sln` for x64 Release.

## Usage

Run the application after building:

```powershell
dotnet run --project .\FishGfx.ManifoldCad\FishGfx.ManifoldCad.csproj -c Release
```

### Build in the viewport

1. Choose **File > Import STEP** and open `data/corsa_flange.step`. The Runner tool highlights the four large openings facing the camera. Press **H** to include smaller holes.
2. Click a port, pull along its axis, and click to place the first point. **F** flips the starting direction. Change the outside diameter, wall and loft length in **Inspector**.
3. Click to add smooth sections. **Tab** cycles the XY, XZ and YZ work planes. Hold **Shift** and move vertically to adjust height. **Backspace** removes the last point. **Enter** commits placed points and **Esc** discards the draft. The cursor reading estimates length and minimum centerline radius. Red marks a local bend radius at or below the outside pipe radius.
4. Press **3** and select two or more free ends. **C** cycles the collector layouts. Press **Enter** for a preview, move the mouse to position it, and press **R** to roll it. Click or press **Enter** to connect.
5. Press **1** to select a section and drag its handles. Double-click a smooth section to split it. **Delete** removes the selected endpoint when another smooth section follows. Press **4** to move parts or collector frames and **R** to switch between translation and rotation. Moving the collector gizmo carries its inlets with it. Numeric placement moves the entire Radial collector. In the other layouts, numeric outlet edits keep the inlets fixed. Press **2** to start another runner.

### Compact collector

**Radial** groups the selected tips on a ring with 2 mm between the closest outside walls. Four equal tubes form a square. The inlets open into a shared chamber that ends at a round outlet. The tool reshapes the final Bézier on each runner. When a runner ends in a straight or a bend, it adds a connector beyond that tip. Move the collector if a terminal bend turns red.

New radial collectors default to **G25-550 V-band**. The lobes taper directly to a 54 mm bore. The outlet frame is the mounting face, with a 60 mm pilot projecting 1 mm beyond it and a 76.2 mm clamp rim. The nominal mating profile follows [Ace Race Parts 27160](https://www.aceraceparts.com/pages/turbo-inlet-flange-garrett-gt30-gtx30-gt35-gtx35-g25-550-and-g25-660-dimensions) for the [Garrett G25 V-band housing](https://www.garrettmotion.com/wp-content/uploads/2021/08/G25-550_G25-660_flange-diagram.pdf). Verify fit, tolerances and clamp clearance on the actual housing before manufacture.

Select the collector and open **Inspector** to switch outlets. **Plain - combined area** keeps the sum of the inlet bore areas. Four 38.4 mm bores give a 76.8 mm plain outlet. The G25 version reduces the area from 4,632 to 2,290 mm2. The Inspector shows the area change, and the placement preview checks for a restriction below the smaller end area.

Set **Length** in millimetres from the inlet plane to the mounting face. Enter **0** for automatic length, one equivalent combined-area pipe outside diameter (80.8 mm for four 42.4 mm pipes with 2 mm walls). The flange fits within this length except for the pilot. Changing length keeps the inlet plane fixed. Clearance and merge wall thickness are editable.

Saved collectors retain their layout. To convert one, select it and apply **Circular** in the advanced controls. **Row** and **Staggered** remain available.

### Edit a rebuilt runner

Press **5** or click **Curve Edit**. The flange stays visible while centerlines and handles replace the pipe solids. Drag a large square to move an endpoint or a small square to change the tangent. Select **Inspector** for numeric controls. Grey handles follow their collector inlet. Double-click a centerline to split a section.

**Runner lengths** shows the total centerline length of each runner in millimetres, from the flange through the loft and all pipe sections to the free end or collector inlet. The merge is excluded. The amber marker identifies the active runner. **Max - min** shows the difference between the longest and shortest runners. A tilde marks an estimate while dragging or extending, including the cursor position. Invalid curves retain a red estimate when their path can be recovered. A dash pair indicates an unavailable measurement.

Select a curve line or its large end square, then press **Delete** or click **Delete section** above the tool bar. At a free end this trims the section, including a red invalid bend, and returns the **+** marker to the previous valid endpoint. At an intermediate joint it merges the adjoining curves. Collector-bound ends are protected. To remove an entire runner, use **Model > Delete Runner**.

If a bend fails the kernel's curvature check, the rejected section and its handles turn red. Drag the handles to correct it. Subsequent sections are approximate until the runner validates. You can use **Save Draft** and reopen the project to continue editing. Exact rebuild and export require a valid runner.

Click **+** beside a free end to extend it. The preview adjusts new handles to give tight bends more room while keeping the placed points fixed. A red section shows where the estimated bend radius is too small for the current pipe. Use **Backspace** and place the point farther away. The exact curvature check runs on **Enter**. Click to place points, use **Tab** to change planes and hold **Shift** to adjust height. **Backspace** removes the last new point. **Enter** commits the extension to the same runner. **Esc** cancels the current drag or extension. Press **Esc** again or **1** to return to solid view. Rebuilding keeps Curve Edit active.

Right-drag orbits, middle-drag pans, and the wheel zooms. **Model** opens the part tree and manual mate controls. **Graph** opens the parametric graph with its straight and constant-radius bend nodes. **Advanced** exposes additional graph and collector actions.

The shaded previews approximate the outside surfaces. They do not establish clearance or manufacturability. Use **Rebuild** to generate exact Open CASCADE geometry. Saving a full project or exporting also builds any stale geometry. **Save Project** writes a current `.fgcad` archive. **Save Draft** preserves editable graph state with the previous exact result marked stale.

**Export Gas** writes an AP242 assembly containing only the published closed gas volumes. Each collector and its member runners is exported as one named flow-path solid, while standalone runners remain separate paths; imported parts and metal wall geometry are excluded.

### Using a scan as a reference

Use **File > Import Reference Mesh** to link one binary little-endian triangle PLY. The reader accepts float XYZ, optional float normals and optional byte RGB, in that order. The scan starts centered in the current view at a provisional scale. **UNCALIBRATED** means the displayed size is for viewing only.

- Open **Reference** to adjust opacity, switch between Ghost, Solid and X-ray, or cycle the quality button. Adaptive reduces detail during interaction. **V** toggles visibility. **Fit Scan** frames the reference.
- **Match Points** alternates between a scan landmark and its matching CAD point. Cyan squares mark CAD centers. Use three or more well-separated pairs away from a single line. **Preview** shows the root mean square fit error in mm. Use **Undo** or choose a pair number and **Delete pair** to correct a match. **Apply** accepts and locks placement. **Esc** restores the previous placement.
- If matching features are hidden, use **Set Scale**, pick two points on the scan, enter **Known mm** and click **Apply**. The first point stays fixed. Use **Unlock** followed by **Move** or **Rotate** to line up the scan manually. **Measure** checks a second distance against the original triangles.
- Projects and drafts store a link and placement. Keep the PLY with the project when moving it, or use **Relink** to restore a missing source. **Remove** detaches the scan. CAD rebuilds and STEP, gas and CFD exports omit the scan.

For a real scan check, add `--reference-ply "path-to-scan.ply"` to the `--auto-draw`, `--auto-builder` or `--benchmark` commands below. The check compares projected scan pixels, exercises source picking and saves screenshots under `artifacts`. The builder and benchmark also reopen the linked project and exercise exports.

Automated graphical acceptance can be run with:

```powershell
dotnet run --project .\FishGfx.ManifoldCad\FishGfx.ManifoldCad.csproj -c Release -- --auto
```

Run the Corsa acceptance checks from the repository root with a graphical desktop available.

```powershell
dotnet run --project FishGfx.ManifoldCad -c Release -- --auto-import
dotnet run --project FishGfx.ManifoldCad -c Release -- --auto-draw
dotnet run --project FishGfx.ManifoldCad -c Release -- --auto-curves
dotnet run --project FishGfx.ManifoldCad -c Release -- --auto-builder
dotnet run --project FishGfx.ManifoldCad -c Release -- --benchmark
```

The import check opens File > Import STEP from an empty workspace and captures the first frame of the file picker. The drawing check captures the live tube preview. The curve check extends four rebuilt runners, splits and merges a section, moves a handle and verifies persistence after saving and reopening. The builder check exercises port picking, cancellation, curve edits, collector placement and movement, exact rebuild, save/reopen and all three exports. It writes the sample project and exports under `artifacts/builder`. The benchmark runs scripted orbit, drawing, solid-view handle movement and Curve Edit picking and dragging at 1920x1080 with a four-runner collector. Each phase discards 60 warm-up frames and reports frame-time percentiles and UI-thread allocations for 360 frames. Timings include presentation and exclude initial CAD construction.

## Project files and persistence

`.fgcad` files are versioned ZIP archives containing the project manifest, runner and collector graph data, view state, and an XCAF document with exact geometry and placements. Original STEP paths are metadata; reopening a saved project does not depend on the source STEP files.

Generated `.fgcad` archives, native build trees, local vcpkg content, logs, transient `screenshots/` captures, and binaries are intentionally ignored. Curated application examples used by this README live in `images/` and are tracked.

## Licensing

This repository is licensed under the MIT License. Runtime distributions also include the applicable third-party notices:

- Open CASCADE Technology is dynamically linked under LGPL-2.1 with the OCCT exception. See `FishGfx.CadKernel.Native/THIRD_PARTY_NOTICES.md`.
- im3d is vendored at the pinned revision recorded in `FishGfx.Im3d.Native/thirdparty/im3d/PROVENANCE.md`; its MIT license is retained beside the source.
- FishGfx and FishUI licensing is retained in the `external/FishGfx` submodule.
