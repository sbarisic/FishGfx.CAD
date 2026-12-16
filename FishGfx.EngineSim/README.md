# FishGfx.EngineSim

Windows x64, .NET 10 Desktop Runtime. Build from the repository root with the .NET SDK and the FishGfx submodule present. The simulator does not build ManifoldCad or the native CAD kernel.

```powershell
dotnet run --project FishGfx.EngineSim -c Release
dotnet test FishGfx.EngineSim.Tests -c Release
```

## A14NET whole-engine baseline

The app starts in **Engine** with four synchronized sections. Cylinder 1 is at overlap TDC at 0°. Cylinders 1 and 4 travel together, opposite 2 and 3. Each cylinder's four bars show the paired intake and exhaust lifts. The **Piston** graph shows both piston pairs. Other angle plots and the existing per-bank CSV use cylinder 1. **Crank** enlarges one cylinder. The sections are spaced for readability and do not specify bore pitch.

Use **I4** for block and valve dimensions, **Rod** for chamber inputs and **Cam** for timing. **Restore A14NET dimensions** resets the engine and cams while retaining both A/B assemblies for each bank. Existing projects load their saved values. The separate demo retains the illustrative geometry.

| Input | Baseline and evidence |
| --- | --- |
| Block and crank | The [Astra J LUJ workshop specifications](https://workshop-manuals.com/vauxhall/astra-j/engine/engine_mechanics_1.4l_%28ldd_ldu_llu_luh_luj%29/specifications/engine_mechanical_specifications_1.4l_luj/) give 72.5 mm bore, 82.6 mm stroke, 9.5 compression ratio and 16 valves. Piston OD and journal diameters use the midpoints of standard ranges. [A14NET firing order](https://opel2015.wordpress.com/2016/02/07/opel-zafira-c-1-4i-16v-silnik-a14nel-luj-pl5-oraz-a14net-luj/) is 1-3-4-2. |
| Rod and piston | 130.3 mm between centres follows E78_14T/engine_assembly/rotating_assembly.txt and [A14NET rod fitment data](https://www.car.gr/parts/view/45591163-bieles-opel-turbo-a14net-h-beam-hq-series). The [Nüral 87-437400-00 catalogue, page 159](https://www.ferodo.com/content/dam/marketing/emea/fmmp/ecat/EMEA_CAT_NU_PISTON%20ASSEMBLIES_CATNU1601_2017-2019_EN_HQ.pdf#page=159) supplies a stock-size replacement piston with 25.87 mm compression height, 44.18 mm height, 18 mm pin and a 54.78 × 2.90 mm dish. |
| Cylinder head | The workshop data gives 92.9 / 92.7 mm intake / exhaust lengths. The model uses nominal head diameters of 28 / 25 mm, stem diameter midpoints of 4.9575 / 4.9375 mm and 39 mm guides. Guide placement and head contours are schematic. |
| Cams | [E78 engine notes](https://github.com/sbarisic/E78_14T#engine-specs) and [reported 1.4T zero-lash measurements](https://www.sonicownersforum.com/forum/threads/performance-cams-1-4-1-8.21842/page-5) give 8.382 / 6.2738 mm lift and 180° / 165° duration at 1.27 mm. The generated profiles fit those targets. Peaks at 110° / 610° and zero VVT offsets are editable assumptions. Actual lobe profiles and phaser maps are unverified. |

Instantaneous cylinder volume uses swept volume and compression ratio, which already account for total TDC clearance volume. It cannot determine the local valve gap. Inclination, closed TDC gap and pocket dimensions start unknown. The two catalogue relief depths of 2.10 and 1.87 mm are reference values only, with no verified intake/exhaust assignment.

## Compare the two retainers

1. Choose **Compare A/B** and **Retainers** to see the sections at the same scale. Setup A starts with the original spring and retainer. B starts with the rounded replacement and dbilas spring.
2. Select the bank and setup at left. The **Parts** tab changes the spring, retainer and lower locator individually. **Seat offset** is a what-if value in mm. Positive moves the upper seat toward the head and reduces installed height. Enter the measured distance between spring contact faces under **Height override mm** to override it. Delete the measurement to return to the offset. Editing the offset clears the override.
3. Choose **Valves** and type 10 in the static lift field. At the assumed 29 mm installed height both springs are 19 mm tall. Their compressions are 23.7 and 26.7 mm. Static mode overrides the live readings. The plots and cycle summary still describe the cam cycle.
4. Choose **Load** to enter a spring rate or bench data and the masses in grams. A retainer mass overrides density times CAD volume. Enter effective follower mass reflected to the valve. The spring fraction defaults to one third. kgf affects display only. **Load demo** replaces the setup with labelled, arbitrary illustration values. Save any edits first.
5. Under **Gaps**, enter coil-bind height and the measured closed distances from the retainer to the seal and guide. Limits are user inputs. Changing a part clears measurements tied to that part. Recheck all assembly-dependent inputs after a change.

Select a section in the drawing to choose its setup. Use the wheel to zoom, middle drag to pan, and **Fit** to recenter. Click a value and type, Enter to apply, Escape to cancel, Delete then Enter to clear an optional value. Decimal comma or point works in the editor.

## Timing and traces

- **In / Exhaust** compares the two banks of the same setup. **Compare A/B** uses one bank's identical cam motion for both setups. The first column uses a solid trace and the second a dashed trace. Pale amber marks selections and red marks faults.
- Crank angles increase from overlap TDC at 0 through firing TDC at 360 to 720 degrees. The header shows the unphased cam reference at half speed. Positive VVT advances the profile in crank degrees. The **Cam** tab edits each bank independently. Generated motion is an illustrative piecewise quintic curve. Shape controls warp each flank while preserving its endpoints.
- Space toggles playback. The speed multiplier scales wall time independently of the RPM used for the calculations. Left and right step 0.1 degree. Drag along a graph to scrub the cycle or along the RPM sweep to change RPM. The sweep shows minimum and maximum required opening forces at 81 speeds.
- Timing uses lift strictly above the selected threshold. Open and close times are measured from overlap TDC, so closing can wrap to an earlier displayed time. Duration and overlap interpolate threshold crossings between samples. For multiple separate events the single opening and closing entries are blank.
- **Crank** shows a centered slider crank. **Rod** edits stroke and rod length. **Chamber** shows one bank's local 2D section. Input the vertical TDC distance from the lowest edge of the closed valve to the unrecessed crown. Inclination is from the cylinder axis. Pocket centre is the horizontal offset from the closed valve centre, positive toward the opening direction. **Gap** is the remaining axial travel to first contact. The geometric model uses a flat valve face and a rectangular pocket in this section only. Without a pocket width only the floor is checked. A specified width requires head diameter. It does not resolve 3D pocket shape, off-axis contact, dynamic deflection or thermal expansion.

## Data

**Save** and **Open** use versioned JSON `.engsim` files containing both banks, both setups, imported samples and the demo flag. An existing project path can also be passed on the command line. The selected graph and camera are transient. **Export** writes the complete cycle in SI-derived units for the four combinations, with a row per combination every 0.1 degree and empty cells for unknowns.

Use two-column CSVs with decimal points and these headers.

| Import | Header | Requirements |
| --- | --- | --- |
| Cam | `crank_deg,lift_mm` | One full cycle of **valve** lift, increasing angles from 0 to below 720. A matching 720 endpoint is accepted. Include base-circle samples. |
| Spring | `height_mm,force_n` | At least two positive heights with nonnegative force decreasing or constant as height increases. Either row order works. |

The cam interpolator periodically joins the last sample to the first. Lift uses monotone cubic Hermite segments. Velocity and acceleration use a five-point local quadratic fit over the selected angular radius. Sparse or noisy data can distort derivatives. The lift graph overlays the raw samples with VVT applied. Spring curves use linear interpolation without extrapolation. Provide points covering the full operating range for the RPM sweep.

## Interpretation

The built-in profiles follow `retainer_and_spring_dimensions.md` dated 16 December 2026. A–E are diameters. F–H share the top datum. Original dimensions are caliper values with assumed model edges. Replacement dimensions are CAD nominal. The original installed height is estimated from 36.5 minus 1.2 minus 3.9 minus 2.4 mm. The replacement collet seating is unmeasured. Equal height is an explicit assumption. Neither 10 mm lift nor the default cam events are confirmed engine data.

- The root gap assumes a square spring end at the measured inside diameter. A negative value on the original CAD profile highlights the assumed R1 fillet. It does not establish physical interference. Flat width is the available annular land. Actual ground-end support is unknown.
- The full stem, collets, guides, coil turns and head outlines are schematic. Coil count in the drawing does not determine rate or bind. Only entered clearances drive clearance warnings.
- Positive acceleration opens the valve. Required force is spring load plus equivalent mass times acceleration, reported while lifted. Retainer ma is just its inertial contribution. Negative required force suggests contact loss. Motion remains prescribed. Base-circle follower force is unknown. The model omits gas loads, friction, lash, bounce, flexible dynamics and spring surge.
- The simulator provides estimates for comparing configurations. It does not qualify engine speed, fit, retainer stress, fatigue life or material strength.

To capture a rendered frame and exit, pass a PNG output path. Optional starting views include `--valves`, `--compare`, `--detail`, `--demo`, `--loads`, `--sweep`, `--piston` and `--chamber`. Use `--setup-b` to select the replacement setup and `--size=1939x1038` to specify the capture window size.
