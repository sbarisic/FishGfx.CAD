using System.Numerics;
using FishGfx.Cad;
using FishGfx.Graphics;

namespace FishGfx.ManifoldCad;

internal sealed partial class ManifoldCadApplication
{
	private ReferenceMeshRenderer loadingScan, currentScan;
	private bool initializeScan;
	private readonly List<CadPoint3> scanPoints = new(), cadPoints = new();
	private ReferenceMeshState beforeScanEdit;
	private string previewResult;
	private bool ChoosingCad => viewport.ScanTool == ReferenceTool.Match && scanPoints.Count > cadPoints.Count;

	private void StartScan(string path, bool relink)
	{
		path = Path.GetFullPath(path);
		var state = relink && project.View.Reference != null
			? project.View.Reference with { SourcePath = path, RelativePath = "" }
			: new ReferenceMeshState { SourcePath = path };
		if (!state.Position.IsFinite || !state.Rotation.IsFinite || state.Scale <= 0 ||
			!float.IsFinite((float)state.Scale) || !Enum.IsDefined(state.Display) || !Enum.IsDefined(state.Quality))
			throw new InvalidDataException("Invalid reference placement.");
		state.Rotation = state.Rotation.Normalized();
		state.Opacity = Math.Clamp(state.Opacity,0,1);
		CancelScanLoad();
		initializeScan = !relink;
		loadingScan = new ReferenceMeshRenderer(state);
		if (!relink) ui.ShowReference(true);
		ui.SetStatus("Loading " + Path.GetFileName(path));
	}

	private void CancelScanLoad()
	{
		viewport.Reference = currentScan;
		loadingScan?.Dispose();
		loadingScan = null;
	}

	private void RemoveScan()
	{
		EndScanEdit(false);
		CancelScanLoad();
		currentScan?.Dispose();
		viewport.Reference = currentScan = null;
		project.View.Reference = null;
	}

	private void RestoreScan(string projectPath)
	{
		var state = project.View.Reference;
		if (state == null) return;
		string relative = string.IsNullOrEmpty(state.RelativePath) ? null :
			Path.GetFullPath(state.RelativePath, Path.GetDirectoryName(Path.GetFullPath(projectPath)));
		string path = File.Exists(relative) ? relative : state.SourcePath;
		if (File.Exists(path)) StartScan(path, true);
		else
		{
			ui.ShowReference(true);
			ui.SetStatus("Reference missing. Use Relink to locate the PLY.", true);
		}
	}

	private void PumpScan()
	{
		if (loadingScan != null)
		{
			try
			{
				loadingScan.Pump(window.Graphics);
				if (loadingScan.Usable)
				{
					if (initializeScan)
					{
						viewport.InitialPlacement(loadingScan);
						initializeScan = false;
					}
					viewport.Reference = loadingScan;
					if (loadingScan.Loaded)
					{
						currentScan?.Dispose();
						currentScan = loadingScan;
						loadingScan = null;
						project.View.Reference = currentScan.State;
						ui.SetStatus(currentScan.State.Calibrated ? "Reference restored." : "Uncalibrated scan. Match landmarks or set a known distance.");
					}
				}
			}
			catch (Exception e)
			{
				CancelScanLoad();
				ui.SetStatus("Scan import failed. " + e.Message, true);
				if (autoMode) throw;
			}
		}
		if (!ui.ReferenceOpen) return;
		var state = loadingScan?.State ?? currentScan?.State ?? project.View.Reference;
		string info = loadingScan?.Progress ?? (currentScan == null ? state == null ? "Import a triangle PLY" : "Missing - Relink source" :
			$"{currentScan.Source.FaceCount:N0} tris   {(state.Calibrated ? "Calibrated" : "UNCALIBRATED")}");
		ui.RefreshReference(state, info, ScanPrompt(), viewport.ScanTool, loadingScan != null, currentScan != null && loadingScan == null);
	}

	private string ScanPrompt()
	{
		if (previewResult != null) return previewResult;
		return viewport.ScanTool switch
		{
			ReferenceTool.Match when ChoosingCad => $"Pick CAD landmark {scanPoints.Count}",
			ReferenceTool.Match => $"Pick scan point {scanPoints.Count+1}" + (scanPoints.Count >= 3 ? " or Preview" : ""),
			ReferenceTool.Scale when scanPoints.Count == 2 => "Enter known mm, then Preview",
			ReferenceTool.Measure when scanPoints.Count == 2 => currentScan.State.Calibrated
				? $"Distance {(scanPoints[1]-scanPoints[0]).Length*currentScan.State.Scale:F3} mm"
				: $"Distance {(scanPoints[1]-scanPoints[0]).Length:G6} scan units",
			ReferenceTool.Scale or ReferenceTool.Measure => $"Pick scan point {scanPoints.Count+1} of 2",
			ReferenceTool.Move or ReferenceTool.Rotate => "Drag gizmo or edit values",
			_ => "Position (mm) / rotation (deg)",
		};
	}

	private void BeginScanEdit(ReferenceTool tool)
	{
		if (builder.Active || viewport.PointerBusy) throw new InvalidOperationException("Finish the current edit first.");
		if (!viewport.EditingScan)
		{
			beforeScanEdit = currentScan.State with { };
			currentScan.State.Visible = true;
			if (tool == ReferenceTool.Match) currentScan.State.Display = ReferenceDisplay.Ghost;
			if (ui.ModelOpen) ui.ToggleModel();
			builder.GraphOpen = false;
		}
		viewport.ScanTool = tool;
	}

	private void EndScanEdit(bool apply)
	{
		if (!viewport.EditingScan) return;
		viewport.CancelActiveIm3dManipulation();
		if (!apply) currentScan.State = beforeScanEdit;
		else
		{
			if (viewport.ScanTool == ReferenceTool.Match) currentScan.State.Display = beforeScanEdit.Display;
			currentScan.State.Locked = true;
		}
		project.View.Reference = currentScan.State;
		viewport.ScanTool = ReferenceTool.None;
		beforeScanEdit = null;
		scanPoints.Clear();
		cadPoints.Clear();
		previewResult = null;
	}

	private void ScanCommand(string command)
	{
		var state = currentScan?.State;
		switch (command)
		{
			case "Import": ui.Execute("Import Reference Mesh"); break;
			case "Relink": ui.Execute("Relink"); break;
			case "Remove": RemoveScan(); ui.SetStatus("Reference removed."); break;
			case "Fit Scan": state.Visible = true; viewport.FitScan(); break;
			case "Visible": state.Visible = !state.Visible; break;
			case "Lock": state.Locked = !state.Locked; break;
			case "Quality": state.Quality = (ReferenceQuality)(((int)state.Quality + 1) % 4); break;
			case "Ghost": state.Display = ReferenceDisplay.Ghost; break;
			case "Solid": state.Display = ReferenceDisplay.Solid; break;
			case "X-ray": state.Display = ReferenceDisplay.XRay; break;
			case "Move": BeginScanEdit(ReferenceTool.Move); break;
			case "Rotate": BeginScanEdit(ReferenceTool.Rotate); break;
			case "Measure": BeginScanEdit(ReferenceTool.Measure); break;
			case "Match Points": BeginScanEdit(ReferenceTool.Match); break;
			case "Set Scale": BeginScanEdit(ReferenceTool.Scale); break;
			case "Flip X": case "Flip Y": case "Flip Z":
				if (state == null || state.Locked || loadingScan != null ||
					viewport.ScanTool is not (ReferenceTool.None or ReferenceTool.Move or ReferenceTool.Rotate)) return;
				if (!viewport.EditingScan) BeginScanEdit(ReferenceTool.Move);
				if (command == "Flip X") state.FlipX = !state.FlipX;
				else if (command == "Flip Y") state.FlipY = !state.FlipY;
				else state.FlipZ = !state.FlipZ;
				currentScan.Motion();
				break;
			case "Reset":
				BeginScanEdit(ReferenceTool.Move);
				viewport.InitialPlacement(currentScan);
				break;
			case "Undo":
			case "Delete pair":
				int index = command == "Undo" ? scanPoints.Count - 1 : ui.PairNumber - 1;
				if ((uint)index >= scanPoints.Count) break;
				ClearScanPreview();
				scanPoints.RemoveAt(index);
				if (index < cadPoints.Count) cadPoints.RemoveAt(index);
				break;
			case "Apply":
			case "Preview":
				if (viewport.ScanTool == ReferenceTool.Match)
				{
					var fit = ReferenceAlignment.Fit(beforeScanEdit, scanPoints, cadPoints);
					currentScan.State = fit.State with { Visible = true, Display = ReferenceDisplay.Ghost };
					previewResult = $"RMS {fit.Rms:F3} mm  /  {scanPoints.Count} pairs";
				}
				if (viewport.ScanTool == ReferenceTool.Scale)
				{
					if (scanPoints.Count != 2) throw new ArgumentException("Pick two points on the scan first.");
					currentScan.State = ReferenceAlignment.Calibrate(beforeScanEdit, scanPoints[0], scanPoints[1], ui.KnownLength);
					currentScan.State.Visible = true;
					previewResult = $"Scale {currentScan.State.Scale:G7} mm/unit";
				}
				if (command == "Apply")
				{
					if (previewResult != null) ui.SetStatus(previewResult);
					EndScanEdit(true);
				}
				break;
			case "Cancel":
				if (loadingScan != null) { CancelScanLoad(); ui.SetStatus("Reference load cancelled."); }
				else EndScanEdit(false);
				break;
		}
	}

	private void ClearScanPreview()
	{
		if (previewResult == null) return;
		currentScan.State = beforeScanEdit with { Visible = true, Display = currentScan.State.Display };
		previewResult = null;
	}

	private void ScanField(int field, float value)
	{
		if (currentScan == null || loadingScan != null) return;
		var state = currentScan.State;
		if (field == 7) { state.Opacity = value / 100; return; }
		if (state.Locked || viewport.ScanTool is ReferenceTool.Match or ReferenceTool.Scale or ReferenceTool.Measure) return;
		if (!viewport.EditingScan) BeginScanEdit(ReferenceTool.Move);
		if (field == 0) { state.Scale = value; state.Calibrated = false; }
		else
		{
			var v = field <= 3 ? state.Position : state.Rotation.ToEulerDegrees();
			v = ((field - 1) % 3) switch { 0 => v with { X = value }, 1 => v with { Y = value }, _ => v with { Z = value } };
			if (field <= 3) state.Position = v;
			else state.Rotation = CadQuaternion.FromEulerDegrees(v);
		}
		currentScan.Motion();
	}

	private void PickReference(CadRect bounds, Vector2 mouse)
	{
		if (viewport.ScanTool is ReferenceTool.Move or ReferenceTool.Rotate) return;
		if (ChoosingCad)
		{
			if (viewport.PickAnchor(bounds, mouse, out var cad)) cadPoints.Add(cad);
			else ui.SetStatus("Pick a CAD surface or a highlighted center.", true);
			return;
		}
		if (!currentScan.State.Visible) { ui.SetStatus("Press V to show the scan first.", true); return; }
		if (!viewport.PickScan(bounds, mouse, out var scan))
		{
			ui.SetStatus("No source triangle here. Pick a point on the scan.", true);
			return;
		}
		ClearScanPreview();
		if (viewport.ScanTool != ReferenceTool.Match && scanPoints.Count == 2) scanPoints.Clear();
		scanPoints.Add(scan);
	}

	private void DrawLandmarks(RenderPass pass, CadRect bounds)
	{
		if (ChoosingCad) viewport.DrawAnchors(pass, bounds);
		void Mark(CadPoint3 p, int i, bool cad)
		{
			var projected = viewport.Project(p);
			if (!CadViewport.IsProjectedPointInClip(projected)) return;
			Vector2 pos = CadViewport.FromCameraPoint(bounds, new(projected.X,projected.Y));
			Color color = (i % 3) switch { 0 => Accent, 1 => new Color(90,224,255), _ => new Color(177,239,99) };
			pass.FillRectangle(pos.X-4,pos.Y-4,8,8,color);
			pos += cad ? new Vector2(6,5) : new Vector2(-30,-20);
			pass.FillRectangle(pos.X-2,pos.Y-2,28,18,Ink);
			pass.DrawText(font,pos,(cad ? "C" : "S") + (i+1),color,14);
		}
		var state = currentScan.State;
		for (int i = 0; i < scanPoints.Count; i++)
			Mark(state.ToWorld(scanPoints[i]), i, false);
		for (int i = 0; i < cadPoints.Count; i++) Mark(cadPoints[i],i,true);
	}
}
