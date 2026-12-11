using System.Diagnostics;
using System.Numerics;
using FishGfx.Cad;
using FishGfx.Graphics;

namespace FishGfx.ManifoldCad;

internal sealed partial class ManifoldCadApplication
{
	private readonly bool benchmark, autoBuilder, autoDraw, autoCurves;
	private readonly string referenceFixture;

	private void WaitForScanFixture()
	{
		var started = Stopwatch.StartNew();
		while (loadingScan != null)
		{
			PumpScan();
			if (started.Elapsed.TotalSeconds > 120) throw new TimeoutException("Scan load timed out.");
			Thread.Sleep(5);
		}
		if (currentScan == null) throw new InvalidOperationException(ui.Status);
		Console.WriteLine($"SCAN_OK faces={currentScan.Source.FaceCount} load={started.Elapsed.TotalSeconds:F2}s");
	}

	private void CheckReferenceFixture()
	{
		ui.ShowReference(true);
		PumpScan();
		ui.BeginFrame();
		ui.Update(0,0,false);
		// With the scan clear of the parts, the same source surface must appear at
		// the same screen pixels in both the depth-tested and composited passes.
		var placement = currentScan.State with { };
		var bounds = CadLayout.Viewport(window.Width, window.Height);
		currentScan.State.Position += new CadPoint3(5000, 0, 0);
		currentScan.State.Opacity = 1;
		viewport.FitScan();
		viewport.Update(bounds, input, Vector2.Zero, 0, true);
		Render(0,0,"artifacts/reference-isolated.png");
		List<(int X, int Y, Color Pixel)> samples = new();
		for (int y = 110; y < window.Height - 110; y += 13)
		for (int x = 340; x < window.Width - 340; x += 13)
		{
			var pixel = window.GetPixel(x,y);
			if (pixel.R > 85 && pixel.G > 85) samples.Add((x,y,pixel));
		}
		currentScan.State.Display = ReferenceDisplay.Solid;
		Render(0,0,"artifacts/reference-depth.png");
		int coherent = samples.Count(sample =>
		{
			var pixel = window.GetPixel(sample.X, sample.Y);
			return Math.Abs(pixel.R - sample.Pixel.R) < 6 && Math.Abs(pixel.G - sample.Pixel.G) < 6;
		});
		if (samples.Count < 20 || coherent < samples.Count * 0.9)
			throw new InvalidOperationException($"Reference pass mismatch {coherent}/{samples.Count}.");
		Console.WriteLine($"REFERENCE_REGISTRATION_OK {coherent}/{samples.Count}");
		ScanCommand("Measure");
		foreach (var sample in samples)
		{
			var mouse = new Vector2(sample.X, window.Height - sample.Y);
			if (viewport.PickScan(bounds,mouse,out var point))
			{
				var world = currentScan.State.Position + currentScan.State.Rotation.Rotate(point) * currentScan.State.Scale;
				var projected = viewport.Project(world);
				if (Vector2.Distance(new(projected.X,projected.Y),mouse) > 2)
					throw new InvalidOperationException($"Scan hit projected to {projected} instead of {mouse}.");
				PickReference(bounds,mouse);
				if (scanPoints.Count == 2) break;
			}
		}
		if (scanPoints.Count != 2) throw new InvalidOperationException("Could not measure the source scan.");
		ScanCommand("Cancel");
		currentScan.State = project.View.Reference = placement with { };
		viewport.Fit();
		viewport.Update(bounds, input, Vector2.Zero, 0, true);
		foreach (var mode in Enum.GetValues<ReferenceDisplay>())
		{
			currentScan.State.Display = mode;
			PumpScan();
			Render(0,0,$"artifacts/reference-{mode}.png");
		}
		currentScan.State.Display = ReferenceDisplay.Ghost;
		ScanCommand("Visible");
		if (currentScan.State.Visible) throw new InvalidOperationException("Failed to hide scan.");
		ScanCommand("Visible");
		ScanCommand("Lock");
		ScanCommand("Move");
		var saved = currentScan.State with { };
		ScanField(1, 200);
		viewport.Update(bounds, input, Vector2.Zero, 0, true);
		PumpScan();
		Render(0,0,"artifacts/reference-move.png");
		ScanCommand("Cancel");
		if (currentScan.State != saved) throw new InvalidOperationException("Placement rollback failed.");
		ScanCommand("Lock");
		ScanCommand("Match Points");
		CadPoint3[] points = [new(0,0,0), new(1,0,0), new(0,1,0), new(0,1,1)];
		scanPoints.AddRange(points);
		cadPoints.AddRange(points.Select(p => placement.Position + p * placement.Scale));
		ScanCommand("Preview");
		if (!currentScan.State.Calibrated) throw new InvalidOperationException("Failed to preview landmark fit.");
		ScanCommand("Delete pair");
		if (scanPoints.Count != 3 || currentScan.State.Calibrated) throw new InvalidOperationException("Stale alignment preview.");
		ScanCommand("Cancel");
		StartScan(referenceFixture, false);
		CancelScanLoad();
		if (viewport.Reference != currentScan || currentScan.State != placement)
			throw new InvalidOperationException("Cancelling replacement lost the previous scan.");
		ui.ShowReference(false);
	}
	private readonly double[] frameTimes = new double[360];
	private long frameStart, allocationStart, allocated;
	private RunnerDraft benchmarkDraft;
	private double previewMs, pickMs;
	private int pickSamples;
	private int Scenario => autoRenderedFrames / 420;

	private void BeginBenchmarkFrame()
	{
		frameStart = Stopwatch.GetTimestamp();
		currentScan?.Motion();
		allocationStart = GC.GetAllocatedBytesForCurrentThread();
		if (Scenario == 0)
		{
			viewport.SetOrbit(38 + autoRenderedFrames * 0.4f, 24, false);
			if (currentScan != null) viewport.BenchmarkZoom((float)Math.Sin(autoRenderedFrames / 30d));
		}
		if (autoRenderedFrames == 420)
		{
			if (currentScan != null) viewport.Fit();
			viewport.SetOrbit(38, 24, false);
			benchmarkDraft = new RunnerDraft(project.Mates[0], project.Parts[0]);
			var frame = benchmarkDraft.Frame;
			benchmarkDraft.Points.Add(frame.TransformLocalPoint(new(100,0,0)));
			benchmarkDraft.Points.Add(frame.TransformLocalPoint(new(200,40,0)));
			ui.ShowPipe(benchmarkDraft);
			builder.Tool = BuildTool.Runner;
			builder.Draft = benchmarkDraft;
		}
		if (autoRenderedFrames == 1260)
		{
			viewport.EndBezierDraft();
			SwitchTool(BuildTool.CurveEdit);
			ui.Inspect(true);
		}
		if (autoRenderedFrames == 840)
		{
			builder.Reset();
			builder.Tool = BuildTool.Select;
			ui.ShowPipe(null);
			var feature = evaluation.Chain.Features.Last(f => f.Kind == RunnerFeatureKind.CubicBezier);
			nodeCanvas.SelectBySource(feature.NodeId, ActiveGraph);
			ui.Inspect(true);
		}
	}

	private void BenchmarkPreview()
	{
		var bounds = CadLayout.Viewport(window.Width, window.Height);
		long start = Stopwatch.GetTimestamp();
		double t = Math.Sin(autoRenderedFrames / 25d);
		if (Scenario == 0)
		{
			viewport.FindPort(bounds, new Vector2((float)(960 + 400*t), 540));
			if (autoRenderedFrames >= 60)
			{
				pickMs += Stopwatch.GetElapsedTime(start).TotalMilliseconds;
				pickSamples++;
			}
			return;
		}
		if (Scenario == 3)
		{
			viewport.CurveHover = viewport.PickCurve(new Vector2((float)(960 + 400*t), 540));
			viewport.ExerciseHandle(viewport.DisplayedCurveOverlay, 15*t);
		}
		else if (Scenario == 1)
		{
			benchmarkDraft.Cursor = benchmarkDraft.Frame.TransformLocalPoint(new(310, 50*t, 60));
			viewport.ResetTubes();
			builder.ShowRunner(viewport);
		}
		else
		{
			viewport.ExerciseHandle(viewport.DisplayedCurveOverlay, 15*t);
			UpdateConstruction(bounds, input.MousePosition, false);
		}
		if (autoRenderedFrames % 420 >= 60) previewMs += Stopwatch.GetElapsedTime(start).TotalMilliseconds;
	}

	private bool EndBenchmarkFrame()
	{
		int i = (autoRenderedFrames - 1) % 420 - 60;
		if (i < 0) return false;
		frameTimes[i] = Stopwatch.GetElapsedTime(frameStart).TotalMilliseconds;
		allocated += GC.GetAllocatedBytesForCurrentThread() - allocationStart;
		if (i + 1 < frameTimes.Length) return false;
		Array.Sort(frameTimes);
		string stage = Scenario switch { 1 => "orbit", 2 => "draw", 3 => "drag", _ => "curve-edit" };
		Console.WriteLine($"BENCH {stage} {window.Width}x{window.Height} runners={project.Runners.Count} p50={frameTimes[179]:F2} p95={frameTimes[341]:F2} p99={frameTimes[356]:F2} ms alloc={allocated / frameTimes.Length} B/frame preview+upload={previewMs/frameTimes.Length:F3} ms");
		if (Scenario == 1) Console.WriteLine($"BENCH pick={pickMs/pickSamples:F4} ms");
		allocated = 0;
		previewMs = 0;
		return Scenario == 4;
	}

	// Inspect the exact merge without the upstream pipes obscuring its openings.
	private void CaptureCompactViews(CadCollectorSystem system)
	{
		var source = document.TessellateCollectorSystemAsync(system.Id,0.12,Math.PI/24).GetAwaiter().GetResult().Value;
		var local = source.Vertices.Select(v =>
		{
			var p = system.OutletFrame.InverseTransformPoint(new(v.X,v.Y,v.Z));
			var n = system.OutletFrame.InverseTransformDirection(new(v.NormalX,v.NormalY,v.NormalZ));
			return new CadMeshVertex((float)p.Y, (float)p.Z+500, (float)p.X,(float)n.Y,(float)n.Z,(float)n.X);
		}).ToArray();
		var assembly = viewport;
		using var isolated = new CadViewport(window.Graphics) { Builder = builder };
		try
		{
			viewport = isolated;
			viewport.RestoreView(new() { CameraTarget = new(0,500,-system.MergeLength/2), CameraDistance = 150 });
			void Show(bool section)
			{
				var indices = new List<uint>();
				for (int i = 0; i < source.Indices.Length; i += 3)
				{
					var triangle = source.Indices.AsSpan(i,3);
					bool keep = true;
					foreach (var j in triangle)
						keep &= local[j].Z >= -system.MergeLength-0.01 && (!section || local[j].X <= 0.01);
					if (keep) indices.AddRange(triangle);
				}
				if (indices.Count == 0) throw new InvalidOperationException("Missing compact merge faces.");
				viewport.AddOrReplace(null,system.Id,new() { Vertices = local, Indices = indices.ToArray() },true);
			}
			void Capture(string name,float yaw,float pitch)
			{
				viewport.SetOrbit(yaw,pitch,true);
				Render(0,0,$"artifacts/compact-{name}.png");
			}
			Show(false);
			Capture("outlet",0,0);
			Capture("inlets",180,0);
			Capture("side",90,0);
			Capture("merge",135,25);
			Capture("g25",52,22);
			Show(true);
			Capture("cutaway",75,10);
		}
		finally { viewport = assembly; }
	}

	private void ConfigureBuilderFixture()
	{
		ImportStep(Path.GetFullPath("data/corsa_flange.step"));
		if (project.Parts.Count != 1) throw new InvalidOperationException(ui.Status);
		var bounds = CadLayout.Viewport(window.Width, window.Height);
		var ports = viewport.VisiblePorts(bounds);
		if (ports.Length != 4) throw new InvalidOperationException($"Expected four visible exhaust ports, got {ports.Length}.");
		foreach (var port in ports)
		{
			if (port.Lines.Length < 6) throw new InvalidOperationException("Missing profile outline.");
			foreach (var extreme in new[] { port.Lines.MinBy(p => p.X), port.Lines.MaxBy(p => p.X) })
			{
				var inside = CadPoint3.Lerp(port.Center, CadPoint3.FromVector3(extreme), 0.8);
				var screen = viewport.Project(inside);
				if (viewport.FindPort(bounds, new(screen.X, screen.Y)) != port)
					throw new InvalidOperationException("Slot-end picking failed.");
			}
		}
		if (autoDraw)
		{
			if (referenceFixture != null)
			{
				StartScan(referenceFixture, false);
				WaitForScanFixture();
				CheckReferenceFixture();
			}
			var port = ports.OrderBy(p => p.Center.X).ElementAt(1);
			StartPipe(port, new Vector2(700,500));
			var draft = builder.Draft;
			draft.Points.Add(draft.Frame.TransformLocalPoint(new(95,0,0)));
			draft.Cursor = draft.Frame.TransformLocalPoint(new(165,35,10));
			ui.SetStatus("Click for another point or press Enter to finish.");
			return;
		}
		foreach (var port in ports)
		{
			var p = viewport.Project(port.Center);
			var local = new Vector2(p.X, p.Y);
			if (viewport.FindPort(bounds, local) != port || port.Lines.Length < 6)
				throw new InvalidOperationException($"Cannot pick visible opening {port.Descriptor.Topology.TopologyId}.");
			StartPipe(port, local);
			if (project.Runners.Count == 0)
			{
				builder.Draft.Flip();
				SwitchTool(BuildTool.Runner);
				if (project.Mates.Count != 0 || project.Runners.Count != 0)
					throw new InvalidOperationException("Cancelled construction changed the project.");
				StartPipe(port, local);
			}
			var draft = builder.Draft;
			draft.Cursor = draft.Frame.TransformLocalPoint(new(130,0,0));
			draft.Place();
			draft.Cursor = draft.Frame.TransformLocalPoint(new(230,20,0));
			draft.Place();
			FinishPipe();
		}
		WaitForRegeneration();
		if (evaluations.Count != 4 || project.Runners.Any(r => !viewport.HasRunnerGeometry(r.Id)) || project.Runners.Count != 4 || project.Mates.Count != 4 || evaluations.Values.Any(e => !e.Success))
			throw new InvalidOperationException("Drawing four runners failed.");
		if (autoCurves)
		{
			CheckCurveEditing(bounds);
			return;
		}
		// Split and rejoin a spatial span on a scratch copy, then restore the
		// original graph before exercising the exact four-port export fixture.
		var original = ActiveRunner.Graph.DeepClone();
		var feature = evaluation.Chain.Features[^1];
		var node = ActiveGraph.Nodes.Single(n => n.Id == feature.NodeId);
		EditWaypoint(node, true, CubicSpan.From(feature).At(0.42));
		WaitForRegeneration();
		if (evaluation.Chain.Features.Count != 4 ||
			(evaluation.Chain.EndFrame.Origin - feature.ExitFrame.Origin).Length > 1e-5)
			throw new InvalidOperationException("Curve subdivision changed the end point.");
		EditWaypoint(nodeCanvas.SelectedNode, false);
		WaitForRegeneration();
		if (evaluation.Chain.Features.Count != 3) throw new InvalidOperationException("Failed to merge sections.");
		ActiveRunner.Graph = original;
		ActiveRunner.CommitEdit();
		nodeCanvas.ClearSelection();
		RegenerateRunner(ActiveRunner);
		WaitForRegeneration();
		SwitchTool(BuildTool.Collector);
		builder.Selected.AddRange(project.Runners.Select(r => r.Id).Reverse());
		PrepareCollector(new Vector2(700,500));
		viewport.Fit();
		builder.ShowCollector(viewport,evaluations,builder.Collector);
		Console.WriteLine($"COMPACT_PREVIEW {builder.Measurement}");
		Render(0,0,"artifacts/compact-preview.png");
		if (benchmark)
		{
			var times = new double[120];
			var saved = builder.Collector.OutletFrame;
			int frames = autoRenderedFrames;
			autoRenderedFrames = 10; // Keep benchmark samples out of the automatic screenshot pass.
			for (int i = -20; i < times.Length; ++i)
			{
				long start = Stopwatch.GetTimestamp();
				builder.Collector.OutletFrame = new(saved.Origin + saved.Normal*(8*Math.Sin(i*0.1)),saved.Tangent,saved.Normal);
				viewport.ResetTubes();
				builder.ShowCollector(viewport,evaluations,builder.Collector);
				Render(0,0);
				if (i >= 0) times[i] = Stopwatch.GetElapsedTime(start).TotalMilliseconds;
			}
			Array.Sort(times);
			Console.WriteLine($"BENCH collector {window.Width}x{window.Height} p50={times[59]:F2} p95={times[113]:F2} ms");
			builder.Collector.OutletFrame = saved;
			autoRenderedFrames = frames;
		}
		viewport.ResetTubes();
		FinishCollector();
		WaitForRegeneration();
		if (!viewport.HasRunnerGeometry(project.ActiveCollectorSystem.Id)) throw new InvalidOperationException(ui.Status);
		var system = project.ActiveCollectorSystem;
		var inletPoint = system.GetWorldInletFrame(system.Inlets[0]).Origin;
		if (!system.HasG25) throw new InvalidOperationException("Expected a G25 outlet.");
		var seal = system.OutletFrame;
		foreach (var kind in new[] { CollectorOutletKind.Plain, CollectorOutletKind.GarrettG25 })
		{
			ChangeCollectorOutlet(kind);
			WaitForRegeneration();
			system = project.ActiveCollectorSystem;
			if (system.OutletKind != kind || (system.OutletFrame.Origin-seal.Origin).Length > 1e-6 ||
				(system.GetWorldInletFrame(system.Inlets[0]).Origin-inletPoint).Length > 1e-6 || runnerBuildErrors.Count > 0)
				throw new InvalidOperationException("Changing the outlet lost the placement or connected runners. " + ui.Status);
		}
		ui.Inspect(true);
		ui.BeginFrame();
		ui.Update(0,0,false);
		Render(0,0,"artifacts/g25-inspector.png");
		ui.Inspect(false);
		ChangeCollectorParameter(0,68);
		WaitForRegeneration();
		system = project.ActiveCollectorSystem;
		if (system.AutoLength || system.MergeLength != 68 ||
			(system.GetWorldInletFrame(system.Inlets[0]).Origin-inletPoint).Length > 1e-6)
			throw new InvalidOperationException("Manual merge length displaced a runner inlet.");
		ChangeCollectorParameter(0,0);
		WaitForRegeneration();
		system = project.ActiveCollectorSystem;
		if (!system.AutoLength || Math.Abs(system.MergeLength - 80.8) > 1e-6)
			throw new InvalidOperationException("Automatic collector length was not restored.");
		var before = system.OutletFrame;
		var moved = new CadFrame(before.Origin + before.Tangent * 2, before.Tangent, before.Normal);
		foreach (var target in new[] { moved, before })
		{
			var draft = EnsureCollectorDraft();
			draft.Frame = target;
			UpdateCollectorDraftPreview(draft);
			CommitCollectorDraft();
			WaitForRegeneration();
			if (project.ActiveCollectorSystem.OutletFrame != target || runnerBuildErrors.Count > 0)
				throw new InvalidOperationException("Moving the collector lost a connected runner.");
		}
		EnsureExactSnapshotCurrent();
		if (project.ActiveCollectorSystem?.IsResolved != true) throw new InvalidOperationException(ui.Status);
		viewport.Fit();
		CaptureCompactViews(project.ActiveCollectorSystem);
		string root = Path.GetFullPath("artifacts/builder");
		Directory.CreateDirectory(root);
		if (referenceFixture != null)
		{
			StartScan(referenceFixture, false);
			WaitForScanFixture();
			CheckReferenceFixture();
		}
		string archive = Path.Combine(root, referenceFixture == null ? "corsa.fgcad" : "reference.fgcad");
		SaveArchive(archive);
		OpenProject(archive);
		if (referenceFixture != null)
		{
			WaitForScanFixture();
			if (!currentScan.State.Visible || currentScan.State.Display != ReferenceDisplay.Ghost)
				throw new InvalidOperationException("Lost reference view on reopen.");
		}
		if (ui.Error || !CanExportProject(project, evaluations, runnerBuildErrors)) throw new InvalidOperationException(ui.Status);
		document.ExportStepAsync(Path.Combine(root, "manifold.step")).GetAwaiter().GetResult();
		document.ExportGasStepAsync(Path.Combine(root, "gas.step")).GetAwaiter().GetResult();
		document.ExportGasPackageAsync(Path.Combine(root, "flow.fggas")).GetAwaiter().GetResult();
		SwitchTool(BuildTool.CurveEdit);
		if (project.CollectorSystems.Single().HasG25 != true || project.Runners.Any(r =>
			!CurrentLength(r).Available || CurrentLength(r).Millimetres != evaluations[r.Id].LengthMillimetres))
			throw new InvalidOperationException("Reopening lost the G25 outlet or runner totals.");
		Render(0,0,referenceFixture == null ? "artifacts/runner-lengths.png" : "artifacts/reference-curves.png");
		if (viewport.FreeEndCount != 0 || viewport.CurveCount != 4)
			throw new InvalidOperationException("Bound runners must have curves without extension markers.");
		SwitchTool(BuildTool.Select);
		Console.WriteLine("BUILDER_OK ports=4 runners=4 collector=1");
	}
}
