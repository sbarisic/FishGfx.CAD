using System.Diagnostics;
using System.Numerics;
using FishGfx.Cad;
using FishGfx.Graphics;

namespace FishGfx.ManifoldCad;

internal sealed partial class ManifoldCadApplication
{
	private void ValidateAutomaticFrame()
	{
		bool exerciseAllProfiles = !string.IsNullOrWhiteSpace(
			Environment.GetEnvironmentVariable("FISHGFX_MANIFOLD_AUTO_ALL_PROFILES"));
		if (!ui.InteractionEnabled)
		{
			throw new InvalidOperationException("FishUI input must remain enabled in the CAD workspace.");
		}

		if (!autoFrameCaptured || autoVisibleSamples < 4)
		{
			throw new InvalidOperationException("Automatic graphical validation captured an empty frame.");
		}

		if (autoTurbo && currentScan?.State.Visible==true && viewport.TurboHits is not [{Preview:false},..]) throw new InvalidOperationException("Missing scan result.");
		if (autoRoute || autoTurbo) return;
		if (autoImport)
		{
			// The light file list must cover the dark viewport on the opening frame.
			Color center = window.GetPixel(window.Width / 2, window.Height / 2);
			if (!ui.Modal || center.R < 128 || center.G < 128 || center.B < 128)
				throw new InvalidOperationException("Import STEP did not draw the file picker on the opening frame.");
			Console.WriteLine($"MANIFOLD_CAD_IMPORT_OK frames={autoRenderedFrames} screenshot={autoScreenshotPath}");
			return;
		}

		if (!exerciseAllProfiles
			&& !string.IsNullOrWhiteSpace(Environment.GetEnvironmentVariable("FISHGFX_MANIFOLD_AUTO_STEP"))
			&& viewport.MateCandidateCount == 0)
		{
			throw new InvalidOperationException("Automatic STEP validation found no visible mate candidates.");
		}

		if (!exerciseAllProfiles
			&& !string.IsNullOrWhiteSpace(Environment.GetEnvironmentVariable("FISHGFX_MANIFOLD_AUTO_STEP"))
			&& !viewport.CanPickMateCandidate(CadLayout.Viewport(window.Width, window.Height)))
		{
			throw new InvalidOperationException("Automatic rotated-view validation could not pick a mate candidate.");
		}

		if (nodeCanvas.SelectedNode?.DefinitionId == RunnerNodes.CubicBezier
			&& (viewport.DisplayedCurveOverlay == null
				|| viewport.DisplayedCurveOverlay.Identity.OwnerKind
					!= CurveDisplayOwnerKind.RunnerBezier
				|| viewport.DisplayedCurveOverlay.Identity.ElementId
					!= nodeCanvas.SelectedNode.Id))
		{
			throw new InvalidOperationException(
				"Automatic exact-mesh validation lost the selected Bézier overlay.");
		}

		Console.WriteLine(
			$"MANIFOLD_CAD_AUTO_OK renderer={window.Graphics.Capabilities.Renderer} "
			+ $"fishUiInput=enabled vertices={(autoDraw ? "draft" : "exact-runner")} visibleSamples={autoVisibleSamples} "
			+ $"frames={autoRenderedFrames} "
			+ $"mateCandidates={viewport.MateCandidateCount} "
			+ $"screenshot={autoScreenshotPath}"
		);
		if (autoBuilder && !autoDraw && !autoCurves) CheckNewProject();
	}

	private void CheckNewProject()
	{
		var previous = project;
		var priorDocument = document;
		var scan = currentScan;
		if (scan != null)
		{
			scan.State.FlipX = true;
			scan.State.Rotation = CadQuaternion.FromEulerDegrees(new(13,42,-8));
			scan.State.Scale = 70;
			scan.State.Calibrated = true;
			scan.State.Position = new(84,-16,68);
		}
		var expected = scan == null ? null : scan.State with { };
		Activate("File");
		Activate("New Project");
		if (!ui.Modal) throw new InvalidOperationException("Missing new project confirmation.");
		ui.BeginFrame();
		ui.Update(0,0,false);
		Render(0,0,"artifacts/new-project-dialog.png");
		ui.CloseNewProject(false);
		if (ui.Modal || project != previous || document != priorDocument || project.Runners.Count != 4)
			throw new InvalidOperationException("Cancelling New Project lost the manifold.");
		Activate("New Project");
		ui.CloseNewProject(true);
		if (ui.Modal || project.Id == previous.Id || document == priorDocument || project.Parts.Count != 0 ||
			project.Mates.Count != 0 || project.Runners.Count != 0 || project.CollectorSystems.Count != 0 ||
			evaluation != null || evaluations.Count != 0 || selectedPart != null || selectedMate != null ||
			viewport.MateCandidateCount != 0 || viewport.Routes.Length != 0 || viewport.CurveCount != 0)
			throw new InvalidOperationException("New Project retained CAD geometry. " + ui.Status);
		if (currentScan != scan || viewport.Reference != scan || project.View.Reference != expected ||
			!ReferenceEquals(currentScan?.State,project.View.Reference))
			throw new InvalidOperationException("New Project lost the reference mesh or its placement.");
		Render(0,0,"artifacts/new-project.png");
		var file = Path.GetFullPath("artifacts/builder/new-project.fgcad");
		SaveProject(file);
		if (ui.Error) throw new InvalidOperationException(ui.Status);
		var loaded = CadProjectArchive.Load(file).Project;
		if (loaded.Id != project.Id || loaded.Parts.Count != 0 || loaded.Runners.Count != 0 ||
			loaded.View.Reference != project.View.Reference)
			throw new InvalidOperationException("Fresh project did not round-trip.");
		ImportStep(Path.GetFullPath("data/corsa_flange.step"));
		if (project.Parts.Count != 1 || builder.Tool != BuildTool.Runner || currentScan != scan || ui.Error)
			throw new InvalidOperationException("Fresh flange import failed. " + ui.Status);
		Console.WriteLine($"NEW_PROJECT_OK scan={scan != null}");
	}

	private void CheckFlangePreviews()
	{
		foreach (var runner in project.Runners)
		{
			var result = evaluations[runner.Id];
			var loft = result.Chain.Features[0];
			var center = loft.EntryFrame.Origin.ToVector3();
			var mesh = viewport.PreviewMesh([result]);
			var radii = mesh.Vertices.Take(PortOutline.Sides)
				.Select(v => Vector3.Distance(center, new Vector3(v.X, v.Y, v.Z))).ToArray();
			if (mesh.Faces[0].IndexCount != PortOutline.Sides * 6 || radii.Max() - radii.Min() < 5)
				throw new InvalidOperationException($"Missing slotted inlet for {runner.Name}.");
		}
	}

	private void WaitForSearch()
	{
		var wait=System.Diagnostics.Stopwatch.StartNew();
		while(optimization!=null)
		{
			if(wait.Elapsed.TotalSeconds>30) throw new TimeoutException("Length search timed out.");
			if (mainThreadActions.TryDequeue(out var next)) next();
			else Thread.Sleep(2);
		}
	}

	private void CheckCurveOrbit(CadRect bounds)
	{
		// Replay through the normal HUD capture and viewport update path.
		void Frame(Vector2 mouse, RightButton right)
		{
			ui.BeginFrame();
			Update(1f / 60, (float)timer.Elapsed.TotalSeconds, mouse, right);
		}
		var before = new ManifoldViewState();
		var after = new ManifoldViewState();
		viewport.CaptureView(before);
		var projected = viewport.Project(evaluation.Chain.EndFrame.Origin);
		var point = bounds.Minimum + new Vector2(projected.X, projected.Y);
		var press = new RightButton(true, true, false);
		var hold = new RightButton(true, false, false);
		var release = new RightButton(false, false, true);

		Frame(point, press);
		Frame(point + new Vector2(1, 1), hold);
		Frame(point, release);
		viewport.CaptureView(after);
		if (menu != "Curve" || after.YawDegrees != before.YawDegrees || after.PitchDegrees != before.PitchDegrees)
			throw new InvalidOperationException("Right-click must open the curve menu without orbiting.");
		menu = null;
		Frame(point, press);
		Frame(point + new Vector2(24, 12), hold);
		viewport.CaptureView(after);
		if (after.YawDegrees == before.YawDegrees || after.PitchDegrees == before.PitchDegrees)
			throw new InvalidOperationException("Right-drag did not orbit the camera in Curve Edit.");
		Frame(point, hold);
		Frame(point, release);
		if (menu != null) throw new InvalidOperationException("Returning to the drag origin opened the curve menu.");
		viewport.RestoreView(before);
		viewport.VisiblePorts(bounds);
		nodeCanvas.ClearSelection();
		Console.WriteLine("CURVE_ORBIT_OK");
	}

	private void CheckCurveEditing(CadRect bounds)
	{
		Directory.CreateDirectory("artifacts");
		Activate("Select");
		CheckFlangePreviews();
		var draftPath = Path.GetFullPath("artifacts/flange-preview.fgcad");
		SaveDraft(draftPath);
		if (ui.Error) throw new InvalidOperationException(ui.Status);
		OpenProject(draftPath);
		if (ui.Error) throw new InvalidOperationException(ui.Status);
		CheckFlangePreviews();
		Activate("Curve Edit");
		nodeCanvas.SelectBySource(evaluation.Chain.Features[^1].NodeId,ActiveGraph);
		var beforeSplit=evaluation.Chain.Features.ToArray();
		var early=beforeSplit.First(f=>f.Kind==RunnerFeatureKind.CubicBezier);
		nodeCanvas.SelectBySource(early.NodeId,ActiveGraph);
		EditWaypoint(nodeCanvas.SelectedNode,true,CubicSpan.From(early).At(0.41321));
		WaitForRegeneration();
		if((evaluation.Chain.EndFrame.Origin-beforeSplit[^1].ExitFrame.Origin).Length>0.0001)
			throw new InvalidOperationException("Split displaced a downstream waypoint.");
		EditWaypoint(nodeCanvas.SelectedNode,false);
		WaitForRegeneration();
		if((evaluation.Chain.EndFrame.Origin-beforeSplit[^1].ExitFrame.Origin).Length>0.0001)
			throw new InvalidOperationException("Merge displaced a downstream waypoint.");
		HistoryStep(false);
		WaitForRegeneration();
		HistoryStep(false);
		WaitForRegeneration();
		nodeCanvas.SelectBySource(beforeSplit[^1].NodeId,ActiveGraph);
		var lengths=project.Runners.Select(r=>evaluations[r.Id].LengthMillimetres).ToArray();
		project.CurveSettings=new(TargetLength:lengths.Max()+6);
		StartOptimization(true);
		CancelProposal();
		StartOptimization(true);
		WaitForSearch();
		if(proposal?.Changes.Length!=4) throw new InvalidOperationException("Missing multi-runner preview.");
		AcceptProposal();
		WaitForRegeneration();
		if(project.Runners.Any(r=>Math.Abs(CurrentLength(r).Millimetres-project.CurveSettings.TargetLength)>2))
			throw new InvalidOperationException("Four-runner length search missed its target.");
		HistoryStep(false);
		WaitForRegeneration();
		if(project.Runners.Where((r,i)=>Math.Abs(CurrentLength(r).Millimetres-lengths[i])>0.001).Any())
			throw new InvalidOperationException("Multi-runner undo failed.");
		project.CurveSettings=new();
		Activate("Select");
		viewport.SetOrbit(-40, 20, false);
		Render(0, 0, "artifacts/flange-preview.png");
		viewport.SetOrbit(35, 24, false);
		EnsureExactSnapshotCurrent();
		viewport.Fit();
		viewport.VisiblePorts(bounds);
		Activate("Curve Edit");
		if (viewport.CurveCount != 4 || viewport.FreeEndCount != 4)
			throw new InvalidOperationException("Expected four editable paths after rebuilding.");
		CheckCurveOrbit(bounds);
		foreach (var runner in project.Runners)
		{
			var frame = evaluations[runner.Id].Chain.EndFrame;
			var p = viewport.Project(frame.Origin);
			Vector2 end = new(p.X, p.Y);
			Vector2 marker = end + new Vector2(21, 21);
			if (viewport.PickCurve(end) is not { Handle: RunnerPathPointKind.End } handle || handle.Runner != runner.Id)
				throw new InvalidOperationException("Could not select the rebuilt endpoint.");
			SelectCurveHit(handle, end, end);
			if (viewport.Dragging?.NodeId != handle.Node) throw new InvalidOperationException("Failed to start dragging.");
			viewport.Dragging.MoveWorldPoint(RunnerPathPointKind.End,frame.Origin+frame.Tangent*25);
			var dragged = CurrentLength(runner);
			if (!dragged.Estimated || Math.Abs(dragged.Millimetres-evaluations[runner.Id].LengthMillimetres) < 1)
				throw new InvalidOperationException("Dragging an endpoint did not update its total.");
			viewport.CancelBezierDraft();
			if (viewport.PickCurve(marker) is not { Extend: true } hit || hit.Runner != runner.Id)
				throw new InvalidOperationException("Missing free-end marker.");
			int count = runner.Graph.Nodes.Count;
			SelectCurveHit(hit, marker, marker);
			double committed = evaluations[runner.Id].LengthMillimetres;
			builder.Draft.Points.Add(frame.TransformLocalPoint(new(85, 0, 0)));
			builder.Draft.Cursor = frame.TransformLocalPoint(new(125, 0, 0));
			builder.Draft.Smooth(true);
			var live = CurrentLength(runner);
			if (!live.Estimated || Math.Abs(live.Millimetres-committed-125) > 0.01)
				throw new InvalidOperationException("Extension length must include the cursor and placed points once.");
			CancelExtension();
			if (runner.Graph.Nodes.Count != count || !runner.ExactBuild.IsCurrent || CurrentLength(runner).Millimetres != committed)
				throw new InvalidOperationException("Cancellation modified the runner.");
			SelectCurveHit(hit, marker, marker);
			// Include a turn that needs longer handles and verify the resulting solid on rebuild.
			var target = frame.TransformLocalPoint(runner == project.Runners[0] ? new(18, 119, 0) : new(85, 0, 0));
			builder.Draft.Points.Add(target);
			FinishExtension();
			WaitForRegeneration();
			if (runner.Graph.Nodes.Count != count + 1 || runner.ExactBuild.IsCurrent ||
				(evaluations[runner.Id].Chain.EndFrame.Origin - target).Length > 1e-5)
				throw new InvalidOperationException("Extension was not evaluated as a draft.");
		}
		CheckInvalidCurveRecovery();
		// Exercise hit testing on a curve, away from its endpoints and tangent handles.
		var terminal = evaluation.Chain.Features[^1];
		var middle = viewport.Project(CubicSpan.From(terminal).At(0.5));
		var local = new Vector2(middle.X, middle.Y);
		if (viewport.PickCurve(local) is not { Extend: false, Handle: null } segment || segment.Node != terminal.NodeId)
			throw new InvalidOperationException("Centerline picking failed.");
		SelectCurveHit(segment, local, local);
		SelectCurveHit(segment, local, local);
		WaitForRegeneration();
		if (evaluation.Chain.Features.Count != 5) throw new InvalidOperationException("Curve split failed.");
		EditWaypoint(nodeCanvas.SelectedNode, false);
		WaitForRegeneration();
		if (evaluation.Chain.Features.Count != 4) throw new InvalidOperationException("Endpoint merge failed.");
		var projected = viewport.Project(evaluation.Chain.EndFrame.Origin);
		local = new Vector2(projected.X, projected.Y);
		SelectCurveHit(viewport.PickCurve(local).Value, local, local);
		viewport.UpdateBezierDrag(bounds, local + new Vector2(3, 5));
		if (viewport.Dragging?.IsDirty != true) throw new InvalidOperationException("Handle did not move.");
		var moved = viewport.Dragging.End;
		viewport.CompleteBezierDrag();
		WaitForRegeneration();
		if ((evaluation.Chain.EndFrame.Origin - moved).Length > 1e-5)
			throw new InvalidOperationException("Handle movement was not committed.");
		var selected = nodeCanvas.SelectedNode.Id;
		HistoryStep(false);
		WaitForRegeneration();
		if ((evaluation.Chain.EndFrame.Origin-terminal.ExitFrame.Origin).Length > 1e-5)
			throw new InvalidOperationException("Undo did not restore the waypoint.");
		HistoryStep(true);
		WaitForRegeneration();
		if ((evaluation.Chain.EndFrame.Origin-moved).Length > 1e-5)
			throw new InvalidOperationException("Redo did not restore the waypoint.");
		RequestExactRebuild();
		WaitForRegeneration();
		if (builder.Tool != BuildTool.CurveEdit || nodeCanvas.SelectedNode?.Id != selected ||
			project.Runners.Any(r => !r.ExactBuild.IsCurrent)) throw new InvalidOperationException("Rebuild lost curve selection.");
		viewport.Fit();
		Directory.CreateDirectory("artifacts");
		string archive = Path.GetFullPath("artifacts/builder-curves.fgcad");
		SaveArchive(archive);
		OpenProject(archive);
		if (ui.Error || viewport.FreeEndCount != 4 || evaluations.Values.Any(e => e.Chain.Features.Count != 4))
			throw new InvalidOperationException("Reopening lost extended curves.");
		Activate("Select");
		Activate("Curve Edit");
		CheckSectionDeletion(bounds);
		OpenProject(archive);
		if (ui.Error) throw new InvalidOperationException(ui.Status);
		Activate("Select");
		Activate("Curve Edit");
		var last=evaluation.Chain.Features[^1];
		nodeCanvas.SelectBySource(last.NodeId,ActiveGraph);
		viewport.SelectedHandle=RunnerPathPointKind.End;
		ui.Inspect(true);
		ui.CurvePage=0;
		ui.BeginFrame();
		UpdatePrecision(default);
		ui.Update(0,0,false);
		viewport.Update(bounds,input,Vector2.Zero,0,true);
		Render(0,0,"artifacts/curve-point.png");
		var origin=last.ExitFrame.Origin;
		SetCurveNumber(0,origin.X+0.123);
		WaitForRegeneration();
		if ((evaluation.Chain.EndFrame.Origin-(origin+new CadPoint3(0.123,0,0))).Length>0.0001)
			throw new InvalidOperationException("Numeric field lost precision.");
		HistoryStep(false);
		WaitForRegeneration();
		// The long first extension deliberately crosses a neighboring runner.
		var routes=viewport.Routes;
		var crossing=RunnerClearanceService.Measure(routes.Single(r=>r.Id==project.Runners[0].Id),routes,viewport.Surfaces(),true);
		if(crossing.Object!="Runner" || crossing.Gap>=0) throw new InvalidOperationException("Missed the extension collision.");
		SelectRunner(project.Runners[1].Id);
		nodeCanvas.SelectBySource(evaluation.Chain.Features[^1].NodeId,ActiveGraph);
		ui.Inspect(true);
		var initialLength=evaluation.LengthMillimetres;
		ui.CurvePage=2;
		SetCurveNumber(0,initialLength+5);
		StartOptimization(false);
		WaitForSearch();
		if(proposal==null || evaluation.LengthMillimetres!=initialLength)
			throw new InvalidOperationException("Search changed the live model.");
		UpdatePrecision(default);
		ui.Update(0,0,false);
		viewport.Update(bounds,input,Vector2.Zero,0,true);
		Render(0,0,"artifacts/curve-length-preview.png");
		AcceptProposal();
		WaitForRegeneration();
		if(Math.Abs(evaluation.LengthMillimetres-project.CurveSettings.TargetLength)>project.CurveSettings.Tolerance)
			throw new InvalidOperationException("Length fit missed the target.");
		HistoryStep(false);
		WaitForRegeneration();
		if(Math.Abs(evaluation.LengthMillimetres-initialLength)>0.001)
			throw new InvalidOperationException("Undo lost the initial runner length.");
		ui.Inspect(false);
		viewport.SetQuad(true);
		Render(0,0,"artifacts/curve-quad.png");
		viewport.SetQuad(false);
		Console.WriteLine("CURVE_EDIT_OK extended=4 reopened=4");
	}

	private void CheckSectionDeletion(CadRect bounds)
	{
		var runner = ActiveRunner;
		var features = evaluation.Chain.Features;
		var tail = features[^1];
		var previous = features[^2];
		nodeCanvas.SelectBySource(tail.NodeId, runner.Graph);
		var draft = BezierDraftState.Create(viewport.DisplayedCurveOverlay);
		draft.MoveWorldPoint(RunnerPathPointKind.Control2, tail.EntryFrame.TransformLocalPoint(new(-90,35,0)));
		CommitBezierDraft(draft);
		WaitForRegeneration();
		if (evaluation.Success || evaluation.EditFeatures?.Count != features.Count)
			throw new InvalidOperationException("Expected an editable invalid end section.");

		nodeCanvas.ClearSelection();
		viewport.VisiblePorts(bounds);
		var end = viewport.Project(tail.ExitFrame.Origin);
		var local = new Vector2(end.X, end.Y);
		if (viewport.PickCurve(local) is not { Handle: RunnerPathPointKind.End } hit || hit.Node != tail.NodeId)
			throw new InvalidOperationException("Cannot select the invalid end.");
		SelectCurveHit(hit, local, local);
		viewport.CompleteBezierDrag();
		LayoutHud();
		if (!buttons.Any(b => b.Name == "Delete section")) throw new InvalidOperationException("Missing section delete action.");
		Render(0,0,"artifacts/section-selected.png");
		Activate("Delete section");
		WaitForRegeneration();
		if (!evaluation.Success || runnerBuildErrors.ContainsKey(runner.Id) || nodeCanvas.SelectedNode != null ||
			evaluation.Chain.Features.Count != features.Count - 1 || viewport.FreeEndCount != 4 ||
			(evaluation.Chain.EndFrame.Origin - previous.ExitFrame.Origin).Length > 1e-5 ||
			runner.Graph.Nodes.Any(n => n.Id == tail.NodeId) ||
			project.Runners.Where(r => r != runner).Any(r => evaluations[r.Id].Chain.Features.Count != 4))
			throw new InvalidOperationException("Deleting an invalid section did not restore the previous end. " + ui.Status);
		Render(0,0,"artifacts/section-deleted.png");
		var saved = Path.GetFullPath("artifacts/section-deleted.fgcad");
		SaveDraft(saved);
		if (ui.Error) throw new InvalidOperationException(ui.Status);
		OpenProject(saved);
		if (ui.Error || evaluations[runner.Id].Chain.Features.Count != features.Count - 1)
			throw new InvalidOperationException("Section deletion was lost on reopen.");
		Console.WriteLine("CURVE_DELETE_OK invalid-tail=removed remaining=3 reopened=3");
	}

	private void CheckInvalidCurveRecovery()
	{
		var runner = ActiveRunner;
		var original = evaluation.Chain.Features.First(f => f.Kind == RunnerFeatureKind.CubicBezier);
		var rejected = original.EntryFrame.TransformLocalPoint(new(-90, 35, 0));
		nodeCanvas.SelectBySource(original.NodeId, runner.Graph);
		var draft = BezierDraftState.Create(viewport.DisplayedCurveOverlay);
		draft.MoveWorldPoint(RunnerPathPointKind.Control2, rejected);
		CommitBezierDraft(draft);
		WaitForRegeneration();
		if (evaluation.Success || evaluation.Chain != null || !runnerBuildErrors.ContainsKey(runner.Id))
			throw new InvalidOperationException("The invalid curve must fail geometry validation.");
		if (CanExportProject(project, evaluations, runnerBuildErrors))
			throw new InvalidOperationException("Invalid control geometry was eligible for export.");
		Directory.CreateDirectory("artifacts");
		if (CurrentLength(runner) is not { Invalid: true, Estimated: true, Available: true })
			throw new InvalidOperationException("The invalid curve lost its estimated length.");
		Render(0, 0, "artifacts/invalid-curve.png");
		var archive = Path.GetFullPath("artifacts/invalid-curve.fgcad");
		SaveDraft(archive);
		if (ui.Error) throw new InvalidOperationException(ui.Status);
		OpenProject(archive);
		if (ui.Error || evaluation.Success || evaluation.EditFeatures?.Count != 4)
			throw new InvalidOperationException("Reopening lost the editable draft.");
		Activate("Select");
		Activate("Curve Edit");
		nodeCanvas.ClearSelection();
		var screen = viewport.Project(rejected);
		var local = new Vector2(screen.X, screen.Y);
		if (viewport.CurveCount != 4 || viewport.FreeEndCount != 3 ||
			viewport.PickCurve(local) is not { Handle: RunnerPathPointKind.Control2 } hit || hit.Node != original.NodeId)
			throw new InvalidOperationException("The rejected control point disappeared.");
		SelectCurveHit(hit, local, local);
		if (viewport.DisplayedCurveOverlay?.IsInvalid != true || viewport.Dragging == null ||
			(viewport.Dragging.Control2 - rejected).Length > 1e-5)
			throw new InvalidOperationException("The invalid curve could not be edited at its rejected position.");
		viewport.Dragging.MoveWorldPoint(RunnerPathPointKind.Control2, original.Control2);
		viewport.CompleteBezierDrag();
		WaitForRegeneration();
		if (!evaluation.Success || runnerBuildErrors.ContainsKey(runner.Id) || viewport.FreeEndCount != 4 ||
			viewport.DisplayedCurveOverlay?.IsInvalid != false)
			throw new InvalidOperationException("Correcting the curve did not restore the runner.");
		Console.WriteLine("CURVE_RECOVERY_OK");
	}

	private int CountVisibleSamples()
	{
		int count = 0;

		for (int y = 20; y < window.Height; y += 80)
			for (int x = 20; x < window.Width; x += 80)
			{
				Color color = window.GetPixel(x, y);

				if (color.A != 0 && (color.R != 0 || color.G != 0 || color.B != 0))
				{
					count++;
				}
			}

		return count;
	}

	private void ConfigureAutomaticFixture()
	{
		bool defaultRunnerOnly = !string.IsNullOrWhiteSpace(
			Environment.GetEnvironmentVariable("FISHGFX_MANIFOLD_AUTO_DEFAULT_RUNNER"));
		bool exerciseAllProfiles = !string.IsNullOrWhiteSpace(
			Environment.GetEnvironmentVariable("FISHGFX_MANIFOLD_AUTO_ALL_PROFILES"));
		CadPart part = project.AddPart("Automated flange fixture");
		string stepPath = Environment.GetEnvironmentVariable("FISHGFX_MANIFOLD_AUTO_STEP")
			?? (benchmark ? Path.GetFullPath("data/corsa_flange.step") : null);
		NativeTopologyDescriptor[] automaticCandidates = null;
		part.Transform = string.IsNullOrWhiteSpace(stepPath)
			? new CadTransform(new CadPoint3(15, -8, 4), CadQuaternion.Identity)
			: CadTransform.Identity;
		CadMate mate = project.AddMate(part.Id, "Cylinder 1");

		if (!string.IsNullOrWhiteSpace(stepPath))
		{
			document.ImportStepAsync(part, stepPath).GetAwaiter().GetResult();
			NativeTopologyDescriptor[] allCandidates = document.GetTopologyAsync(part.Id)
				.GetAwaiter()
				.GetResult()
				.Value
				.Where(item => item.Topology.Kind == CadTopologyKind.ClosedProfile)
				.OrderByDescending(item => item.RadiusMillimetres)
				.ToArray();
			if (allCandidates.Length == 0)
			{
				throw new InvalidOperationException(
					"Automatic STEP validation found no exact closed profiles.");
			}
			CadPoint3 preferredAxis = allCandidates[0].Axis;
			automaticCandidates = exerciseAllProfiles
				? allCandidates
				: allCandidates.Where(candidate =>
					CadPoint3.Dot(candidate.Axis, preferredAxis) > 0.9).ToArray();
			NativeTopologyDescriptor candidate = automaticCandidates.First();
			MateFrameResult frame = document.GetMateFrameAsync(candidate.Topology, candidate.Center)
				.GetAwaiter()
				.GetResult()
				.Value;
			mate.Rebind(candidate.Topology, frame.Frame, frame.RadiusMillimetres);
			document.BindMateSelectorAsync(mate).GetAwaiter().GetResult();
			UploadPart(part);
		}
		else
		{
			mate.Rebind(
				new CadTopologyRef(part.Id, 1, CadTopologyKind.CircularEdge),
				new CadFrame(CadPoint3.Zero, new CadPoint3(1, 0, 0), new CadPoint3(0, 1, 0)),
				21.2
			);
		}

		CadRunner runner = project.AddRunner(mate.Id);
		RunnerNode automaticTail = runner.Graph.Nodes.Last(node => node.DefinitionId == RunnerNodes.Straight);
		RunnerNode automaticSelectedNode = automaticTail;
		if (!defaultRunnerOnly && !benchmark)
		{
			RunnerNode automaticOutput = runner.Graph.Nodes.Single(
				node => node.DefinitionId == RunnerNodes.RunnerOutput);
			RunnerConnection automaticConnection = runner.Graph.Connections.Single(connection =>
				connection.OutputNodeId == automaticTail.Id
					&& connection.InputNodeId == automaticOutput.Id);
			if (!runner.Graph.TrySpliceConnection(
				automaticConnection.Id,
				RunnerNodes.CubicBezier,
				1320,
				220,
				out RunnerNode automaticBezier,
				out string spliceError
			))
			{
				throw new InvalidOperationException(spliceError);
			}
			automaticBezier.Properties["control2U"] = "10";
			automaticBezier.Properties["endU"] = "20";
			runner.CommitEdit();
			automaticSelectedNode = automaticBezier;
		}
		selectedPart = part;
		selectedMate = mate;
		evaluation = project.EvaluateRunnerAsync(document, runner).GetAwaiter().GetResult();
		evaluations[runner.Id] = evaluation;
		Stopwatch automaticTiming = Stopwatch.StartNew();
		document.BuildRunnerAsync(runner, evaluation).GetAwaiter().GetResult();
		long firstBuildMilliseconds = automaticTiming.ElapsedMilliseconds;
		automaticTiming.Restart();
		CadRevisioned<CadTessellation> preview = document.TessellateRunnerAsync(
			runner.Id,
			InteractiveLinearDeflection,
			InteractiveAngularDeflection
		).GetAwaiter().GetResult();
		long firstMeshMilliseconds = automaticTiming.ElapsedMilliseconds;
		Console.WriteLine(
			$"[Manifold CAD] Automatic runner 1: build={firstBuildMilliseconds} ms, "
			+ $"mesh={firstMeshMilliseconds} ms"
		);
		viewport.AddOrReplace(null, runner.Id, preview.Value, true);
		viewport.SetActiveRunner(runner.Id);

		int automaticRunnerLimit = exerciseAllProfiles
			? automaticCandidates?.Length ?? 0
			: defaultRunnerOnly ? 1 : benchmark ? 4 : 8;
		for (int candidateIndex = 1;
			candidateIndex < Math.Min(automaticCandidates?.Length ?? 0, automaticRunnerLimit);
			candidateIndex++)
		{
			NativeTopologyDescriptor additionalCandidate = automaticCandidates[candidateIndex];
			if (exerciseAllProfiles)
			{
				Console.WriteLine(
					$"[Manifold CAD] Automatic candidate {candidateIndex + 1}: "
						+ $"topology={additionalCandidate.Topology.TopologyId} "
						+ $"radius={additionalCandidate.RadiusMillimetres:F3} "
						+ $"axis=({additionalCandidate.Axis.X:F3},"
						+ $"{additionalCandidate.Axis.Y:F3},"
						+ $"{additionalCandidate.Axis.Z:F3})"
				);
			}
			CadMate additionalMate = project.AddMate(part.Id, $"Cylinder {candidateIndex + 1}");
			MateFrameResult additionalFrame = document.GetMateFrameAsync(
				additionalCandidate.Topology,
				additionalCandidate.Center
			)
				.GetAwaiter().GetResult().Value;
			additionalMate.Rebind(
				additionalCandidate.Topology,
				additionalFrame.Frame,
				additionalFrame.RadiusMillimetres
			);
			document.BindMateSelectorAsync(additionalMate).GetAwaiter().GetResult();
			CadRunner additionalRunner = project.AddRunner(additionalMate.Id);
			RunnerEvaluationResult additionalEvaluation = project
				.EvaluateRunnerAsync(document, additionalRunner)
				.GetAwaiter()
				.GetResult();
			evaluations[additionalRunner.Id] = additionalEvaluation;
			automaticTiming.Restart();
			document.BuildRunnerAsync(additionalRunner, additionalEvaluation).GetAwaiter().GetResult();
			long additionalBuildMilliseconds = automaticTiming.ElapsedMilliseconds;
			automaticTiming.Restart();
			CadTessellation additionalPreview = document.TessellateRunnerAsync(
				additionalRunner.Id,
				InteractiveLinearDeflection,
				InteractiveAngularDeflection
			).GetAwaiter().GetResult().Value;
			long additionalMeshMilliseconds = automaticTiming.ElapsedMilliseconds;
			Console.WriteLine(
				$"[Manifold CAD] Automatic runner {candidateIndex + 1}: "
				+ $"build={additionalBuildMilliseconds} ms, mesh={additionalMeshMilliseconds} ms"
			);
			viewport.AddOrReplace(null, additionalRunner.Id, additionalPreview, true);
		}
		project.SetActiveRunner(runner.Id);
		viewport.SetActiveRunner(runner.Id);

		if (!defaultRunnerOnly && project.Runners.Count >= 2)
		{
			int collectorMemberCount = int.TryParse(
				Environment.GetEnvironmentVariable("FISHGFX_MANIFOLD_AUTO_COLLECTOR_COUNT"),
				out int requestedCollectorMemberCount)
					? Math.Clamp(requestedCollectorMemberCount, 2, project.Runners.Count)
					: benchmark ? project.Runners.Count : 2;
			Guid[] collectorMembers = project.Runners
				.Take(collectorMemberCount)
				.Select(item => item.Id)
				.ToArray();
			CollectorLayoutPreset automaticLayout = Environment.GetEnvironmentVariable(
				"FISHGFX_MANIFOLD_AUTO_COLLECTOR_LAYOUT"
			)?.Trim().ToUpperInvariant() switch
			{
				"CIRCULAR" or "RADIAL" => CollectorLayoutPreset.Radial,
				"STAGGERED" => CollectorLayoutPreset.Staggered,
				_ => benchmark ? CollectorLayoutPreset.Radial : CollectorLayoutPreset.Row,
			};
			if (!project.TryCreateCollectorSystem(
				collectorMembers,
				automaticLayout,
				$"Automatic {collectorMemberCount} into 1",
				evaluations,
				out CadCollectorSystem automaticCollector,
				out string collectorError
			))
			{
				throw new InvalidOperationException(collectorError);
			}
			RegenerateCollectorSystem(automaticCollector);
			if (!automaticCollector.IsResolved)
			{
				throw new InvalidOperationException(
					automaticCollector.Diagnostic ?? "Automatic collector generation failed.");
			}
			int collectorRebuildCount = int.TryParse(
				Environment.GetEnvironmentVariable("FISHGFX_MANIFOLD_AUTO_COLLECTOR_REBUILDS"),
				out int requestedCollectorRebuildCount)
					? Math.Clamp(requestedCollectorRebuildCount, 1, 10)
					: 1;
			for (int rebuildIndex = 1; rebuildIndex < collectorRebuildCount; ++rebuildIndex)
			{
				CollectorSystemTransaction transaction = CollectorSystemTransaction.Begin(project);
				if (!transaction.TryUpdate(
						automaticCollector.Id,
						system => system.BranchEndHandleLength += rebuildIndex,
						out string updateError
					)
					|| !transaction.Commit(out updateError))
				{
					throw new InvalidOperationException(updateError);
				}
				automaticCollector = project.CollectorSystems.Single(
					system => system.Id == automaticCollector.Id);
				RegenerateCollectorSystem(automaticCollector);
				if (!automaticCollector.IsResolved)
				{
					throw new InvalidOperationException(
						automaticCollector.Diagnostic
							?? "Automatic collector regeneration failed.");
				}
			}
			if (string.Equals(
				Environment.GetEnvironmentVariable("FISHGFX_MANIFOLD_AUTO_ASYNC_REBUILD"),
				"1",
				StringComparison.Ordinal))
			{
				int queuedEditCount = int.TryParse(
					Environment.GetEnvironmentVariable(
						"FISHGFX_MANIFOLD_AUTO_ASYNC_REBUILD_COUNT"),
					out int requestedQueuedEditCount)
						? Math.Clamp(requestedQueuedEditCount, 1, 10)
						: 1;
				CadRunner editedRunner = project.Runners.Single(
					candidate => candidate.Id == automaticCollector.Inlets[0].Binding.RunnerId);
				RunnerNode editedStraight = editedRunner.Graph.Nodes.First(
					node => node.DefinitionId == RunnerNodes.Straight);
				for (int editIndex = 0; editIndex < queuedEditCount; ++editIndex)
				{
					double previousLength = double.Parse(
						editedStraight.Properties["length"],
						System.Globalization.CultureInfo.InvariantCulture);
					editedStraight.Properties["length"] = (previousLength + 1).ToString(
						"R",
						System.Globalization.CultureInfo.InvariantCulture);
					automaticCollector.CommitEdit();
					QueueCollectorRegeneration(automaticCollector);
				}
			}
			project.SetActiveRunner(runner.Id);
			viewport.SetActiveRunner(runner.Id);
		}
		if (string.Equals(
			Environment.GetEnvironmentVariable("FISHGFX_MANIFOLD_AUTO_ASYNC_RUNNER"),
			"1",
			StringComparison.Ordinal))
		{
			CadRunner editedRunner = project.Runners.First(candidate =>
				project.CollectorSystems.All(system =>
					system.Inlets.All(inlet => inlet.Binding.RunnerId != candidate.Id)));
			RunnerNode editedStraight = editedRunner.Graph.Nodes.First(
				node => node.DefinitionId == RunnerNodes.Straight);
			double previousLength = double.Parse(
				editedStraight.Properties["length"],
				System.Globalization.CultureInfo.InvariantCulture);
			editedStraight.Properties["length"] = (previousLength + 1).ToString(
				"R",
				System.Globalization.CultureInfo.InvariantCulture);
			editedRunner.CommitEdit();
			QueueRunnerRegeneration(editedRunner);
		}

		if (string.IsNullOrWhiteSpace(stepPath))
		{
			viewport.SetOrbit(38, 24, false);
		}
		else
		{
			viewport.SetOrbit(38, 24, false);
		}

		viewport.Fit();

		HashSet<Guid> boundRunnerIds = project.CollectorSystems
			.SelectMany(system => system.Inlets)
			.Select(inlet => inlet.Binding.RunnerId)
			.ToHashSet();
		foreach (CadRunner generatedRunner in project.Runners.Where(
			runner => !boundRunnerIds.Contains(runner.Id)))
		{
			if (!viewport.HasRunnerGeometry(generatedRunner.Id))
			{
				throw new InvalidOperationException(
					$"Automatic runner '{generatedRunner.Name}' has no rendered exact geometry.");
			}
		}
		foreach (CadCollectorSystem generatedSystem in project.CollectorSystems)
		{
			if (!viewport.HasRunnerGeometry(generatedSystem.Id))
			{
				throw new InvalidOperationException(
					$"Automatic collector '{generatedSystem.Name}' has no rendered exact geometry.");
			}
		}

		if (!benchmark && !exerciseAllProfiles
			&& !string.IsNullOrWhiteSpace(stepPath)
			&& !viewport.TryCapturePickingRayToVisibleCandidate(CadLayout.Viewport(window.Width, window.Height)))
		{
			throw new InvalidOperationException("Automatic fixture could not capture its debug picking ray.");
		}

		nodeCanvas.SelectBySource(automaticSelectedNode.Id, runner.Graph);
	}

	private unsafe void CaptureScreenshot(string path)
	{
		Directory.CreateDirectory(Path.GetDirectoryName(Path.GetFullPath(path)));
		using System.Drawing.Bitmap bitmap = new(window.Width, window.Height,
			System.Drawing.Imaging.PixelFormat.Format32bppArgb);
		System.Drawing.Rectangle rectangle = new(0, 0, bitmap.Width, bitmap.Height);
		System.Drawing.Imaging.BitmapData data = bitmap.LockBits(
			rectangle,
			System.Drawing.Imaging.ImageLockMode.WriteOnly,
			System.Drawing.Imaging.PixelFormat.Format32bppArgb
		);

		try
		{
			for (int y = 0; y < bitmap.Height; y++)
			{
				byte* row = (byte*)data.Scan0 + y * data.Stride;

				for (int x = 0; x < bitmap.Width; x++)
				{
					Color color = window.GetPixel(x, y);
					row[x * 4] = color.B;
					row[x * 4 + 1] = color.G;
					row[x * 4 + 2] = color.R;
					row[x * 4 + 3] = color.A;
				}
			}
		}
		finally
		{
			bitmap.UnlockBits(data);
		}

		bitmap.Save(path, System.Drawing.Imaging.ImageFormat.Png);
	}
}
