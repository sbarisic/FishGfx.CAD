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
				var world = currentScan.State.ToWorld(point);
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
		var saved = currentScan.State with { };
		ScanCommand("Flip X");
		if (!currentScan.State.FlipX || currentScan.State.Position != saved.Position || !viewport.EditingScan)
			throw new InvalidOperationException("Scan reflection moved the center or failed to start a preview.");
		PumpScan();
		ui.BeginFrame();
		ui.Update(0,0,false);
		Render(0,0,"artifacts/reference-flip-x.png");
		ScanCommand("Cancel");
		if (currentScan.State != saved) throw new InvalidOperationException("Scan reflection rollback failed.");
		ScanCommand("Move");
		ScanCommand("Flip X");
		ScanCommand("Apply");
		if (!project.View.Reference.FlipX || !currentScan.State.Locked)
			throw new InvalidOperationException("Scan reflection did not apply.");
		ScanCommand("Lock");
		ScanCommand("Flip X");
		ScanCommand("Apply");
		ScanCommand("Lock");
		if (currentScan.State != saved) throw new InvalidOperationException("Double reflection changed placement.");
		ScanCommand("Move");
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

	private readonly List<double> meshTimes=new();
	private void MeasureCurveTools()
	{
		var s=Session();
		int i=s.Index;
		var span=s.Initial[i];
		var bounds=CadLayout.Viewport(window.Width,window.Height);
		double Median(Action action)
		{
			double[] times=new double[31];
			for(int j=-4;j<times.Length;j++)
			{
				long start=Stopwatch.GetTimestamp();
				action();
				if(j>=0) times[j]=Stopwatch.GetElapsedTime(start).TotalMilliseconds;
			}
			Array.Sort(times);
			return times[times.Length/2];
		}
		double analysis=Median(()=>CurveAnalysis.Measure(span));
		double snap=Median(()=>viewport.SnapToGeometry(span.D,s.Original.Id,bounds));
		viewport.Snap.Clear();
		viewport.SnapGuide=null;
		double native=Median(()=>
		{
			if(!s.Certify(s.Current,true)) throw new InvalidOperationException("Uncertified benchmark shape.");
		});
		double repair=Median(()=>
		{
			var draft=(CubicSpan[])s.Initial.Clone();
			draft[i]=span with { B=span.A };
			if(!CurveFitSolver.Repair(s,draft,i,false) || !s.Certify(draft,true))
				throw new InvalidOperationException("Benchmark repair failed.");
		});
		Console.WriteLine($"BENCH curve tools median ms analysis={analysis:F4} snap={snap:F4} certification={native:F4} repair={repair:F4}");
	}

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
			MeasureCurveTools();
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
		if(autoRenderedFrames>1260 && viewport.MeshUpdateMs>0) meshTimes.Add(viewport.MeshUpdateMs);
		frameTimes[i] = Stopwatch.GetElapsedTime(frameStart).TotalMilliseconds;
		allocated += GC.GetAllocatedBytesForCurrentThread() - allocationStart;
		if (i + 1 < frameTimes.Length) return false;
		Array.Sort(frameTimes);
		string stage = Scenario switch { 1 => "orbit", 2 => "draw", 3 => "drag", _ => "curve-edit" };
		Console.WriteLine($"BENCH {stage} {window.Width}x{window.Height} runners={project.Runners.Count} p50={frameTimes[179]:F2} p95={frameTimes[341]:F2} p99={frameTimes[356]:F2} ms alloc={allocated / frameTimes.Length} B/frame preview+upload={previewMs/frameTimes.Length:F3} ms");
		if (Scenario == 1) Console.WriteLine($"BENCH pick={pickMs/pickSamples:F4} ms");
		allocated = 0;
		previewMs = 0;
		if(Scenario==4)
		{
			meshTimes.Sort();
			if(meshTimes.Count==0) throw new InvalidOperationException("No interactive mesh updates.");
			Console.WriteLine($"BENCH tube upload median={meshTimes[meshTimes.Count/2]:F4} ms samples={meshTimes.Count}");
		}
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
			// Filter entire pipe faces. Cutting triangles at one axial station
			// leaves ragged pipe fragments around inclined inlet rims.
			double reach = CompactCollector.Reach(system);
			var merge = new List<uint>();
			foreach (var face in source.Faces)
			{
				var triangles = source.Indices.AsSpan(face.FirstIndex,face.IndexCount);
				bool upstream = false;
				foreach (var j in triangles)
					if (local[j].Z < -reach-0.01) { upstream = true; break; }
				if (!upstream) merge.AddRange(triangles);
			}
			var visible = merge.ToArray();
			void Show(bool section)
			{
				var indices = new List<uint>();
				for (int i = 0; i < visible.Length; i += 3)
				{
					var triangle = visible.AsSpan(i,3);
					bool keep = true;
					foreach (var j in triangle)
						keep &= !section || local[j].X <= 0.01;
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

	private void WaitRouteFixture()
	{
		var clock = Stopwatch.StartNew();
		while (builder.Routing.Search != null)
		{
			if (clock.Elapsed.TotalSeconds > 45) throw new TimeoutException("Routing timed out.");
			builder.Routing.Pump();
			while (mainThreadActions.TryDequeue(out var action)) action();
			Thread.Sleep(5);
		}
		if (builder.Routing.Answer is not { Matched:true } answer) throw new InvalidOperationException(ui.Status);
		Console.WriteLine($"ROUTE_OK {clock.Elapsed.TotalSeconds:F2}s mode={builder.Routing.Mode} total={answer.Total:F3} spread={answer.Spread:F3}");
	}

	private void CheckRebuildInteraction()
	{
		var clock = Stopwatch.StartNew();
		int frames = 0;
		double longest = 0;
		var id = project.Runners[0].Id;
		RunnerAction("Select runner", project.Runners.Count - 1);
		RunnerAction("Select runner", 0);
		if (afterBuild == null || builder.Routing != null)
			throw new InvalidOperationException("Runner selection was not deferred.");
		while (HasPendingRegeneration() || afterBuild != null)
		{
			if (clock.Elapsed.TotalSeconds > 180) throw new TimeoutException("Rebuild did not complete.");
			long start = Stopwatch.GetTimestamp();
			input.BeginFrame();
			ui.BeginFrame();
			window.PollEvents();
			if (window.IsCloseRequested) throw new OperationCanceledException();
			Update(0.016f, 0, new Vector2(-1, -1), default);
			Render(0.016f, 0);
			if (rebuildProgress != null) frames++;
			double ms = Stopwatch.GetElapsedTime(start).TotalMilliseconds;
			if (ms > 250) Console.WriteLine($"REBUILD_SLOW_FRAME stage={rebuildProgress?.Stage ?? "Opening runner"} ms={ms:F1}");
			longest = Math.Max(longest, ms);
			Thread.Sleep(10);
		}
		if (frames < 2 || builder.Routing is not { TuningOnly: true } route ||
			route.Sources[route.Selected].Id != id)
			throw new InvalidOperationException($"Rebuild interaction failed after {frames} frames. {ui.Status}");
		RouteAction("Discard");
		Console.WriteLine($"REBUILD_RESPONSIVE_OK frames={frames} maxFrameMs={longest:F1}");
	}

	private void CheckPipeResize()
	{
		var original=project.Runners.Select(r=>RunnerGraphJson.Serialize(r.Graph)).ToArray();
		var seal=project.ActiveCollectorSystem.OutletFrame;
		BeginRouting(project.ActiveCollectorSystem);
		RouteAction("Pipe");
		RunnerAction("Select runner",1);
		var route=builder.Routing;
		if (route.Page!=1) throw new InvalidOperationException("Selecting a pipe closed its dimensions.");
		RouteInspector(route);
		ui.EnterDimensionFixture(0,"38");
		ui.EnterDimensionFixture(1,"1.8");
		WaitRouteFixture();
		// Compare actual preview vertices against the subsequently evaluated
		// loft, including the other three pipes and any inlet reassignment.
		using var tube = new RunnerPreviewMesh(window.Graphics);
		var openings = new Dictionary<Guid, Vector3[]>();
		foreach (var draft in route.Drafts)
		{
			tube.Begin();
			tube.AppendRouteLoft(draft);
			openings[draft.Mate.Id] = tube.EntryRing.ToArray().Select(v => v.Position).ToArray();
		}
		if (route.Drafts[1].Diameter!=38 || route.Drafts[0].Diameter!=42.4 ||
			!project.Runners.Select(r=>RunnerGraphJson.Serialize(r.Graph)).SequenceEqual(original))
			throw new InvalidOperationException("Pipe resize leaked out of the selected preview.");
		ApplyRoutes();
		WaitForRegeneration();
		void Check(int index,double diameter,double wall)
		{
			var runner=project.Runners[index];
			var section=evaluations[runner.Id].Chain.ActiveProfile;
			var inlet=project.ActiveCollectorSystem.Inlets.Single(t=>t.Binding.RunnerId==runner.Id);
			if (project.ActiveCollectorSystem.OutletFrame!=seal ||
				Math.Abs(2*inlet.BranchOuterRadiusMillimetres-diameter)>1e-6 ||
				Math.Abs(2*section.ApproximateOuterRadiusMillimetres-diameter)>1e-6 ||
				Math.Abs(section.WallThicknessMillimetres-wall)>1e-6)
				throw new InvalidOperationException("Pipe, inlet or seal changed after applying dimensions.");
		}
		foreach (var runner in project.Runners)
		{
			var ring = openings[runner.StartMateId];
			var applied = viewport.PreviewMesh([evaluations[runner.Id]]);
			if (ring.Length != PortOutline.Sides || applied.Faces[0].IndexCount != PortOutline.Sides * 6)
				throw new InvalidOperationException("Missing route opening.");
			for (int i = 0; i < ring.Length; i++)
			{
				var v = applied.Vertices[i];
				double error = Vector3.Distance(ring[i], new(v.X, v.Y, v.Z));
				if (error > 0.001) throw new InvalidOperationException($"{runner.Name} flange preview differs by {error:F4} mm.");
			}
		}
		Console.WriteLine("ROUTE_FLANGE_PREVIEW_OK");
		Check(1,38,1.8);
		Check(0,42.4,2);
		HistoryStep(false);
		WaitForRegeneration();
		Check(1,42.4,2);
		BeginRouting(project.ActiveCollectorSystem);
		RouteAction("Pipe");
		RouteAction("Apply to all: off");
		RouteInspector(builder.Routing);
		ui.EnterDimensionFixture(0,"40");
		WaitRouteFixture();
		ApplyRoutes();
		WaitForRegeneration();
		for (int i=0;i<4;i++) Check(i,40,2);
		HistoryStep(false);
		WaitForRegeneration();
		if (!project.Runners.Select(r=>RunnerGraphJson.Serialize(r.Graph)).SequenceEqual(original))
			throw new InvalidOperationException("Undo did not restore original pipe profiles.");
		Console.WriteLine("ROUTE_PIPE_RESIZE_OK");
	}

	private void ConfigureBuilderFixture()
	{
		if(turboArchive!=null) { CheckTurboFixture(); return; }
		if (routeArchive != null)
		{
			var temp = Directory.CreateTempSubdirectory("fgcad-route-view-");
			try
			{
				string file = Path.Combine(temp.FullName,"copy.fgcad");
				File.Copy(routeArchive,file);
				OpenProject(file);
				if (loadingScan != null) WaitForScanFixture();
				if (currentScan is { State.Visible:true, State.Calibrated:true })
				{
					var wait = Stopwatch.StartNew();
					while (currentScan.Proximity == null && wait.Elapsed.TotalSeconds < 120) Thread.Sleep(10);
				}
				var sourceCollector = project.CollectorSystems.First(c => c.CompactRadial);
				var identity = CurveEditHistory.Identity(project);
				BeginRouting(sourceCollector);
				var requested = sourceCollector.OutletFrame;
				if (Environment.GetEnvironmentVariable("FGCAD_CLOSE_OUTLET") == "1")
				{
					double[] values = [116.277611,45.979683,121.158714,-1.193002,-89.476517,66.306521];
					for (int i = 0; i < values.Length; i++) RouteNumber(i,values[i]);
					requested = builder.Routing.Layout.OutletFrame;
				}
				if (Environment.GetEnvironmentVariable("FGCAD_KEEP_INLETS") == "1" && builder.Routing.Assign)
					RouteAction("Swap: on");
				double? pipeOd=null;
				if (Environment.GetEnvironmentVariable("FGCAD_PIPE_OD") is string od)
				{
					pipeOd=double.Parse(od,System.Globalization.CultureInfo.InvariantCulture);
					RouteAction("Pipe");
					RouteAction("Apply to all: off");
					RouteInspector(builder.Routing);
					ui.EnterDimensionFixture(0,od);
				}
				if (Environment.GetEnvironmentVariable("FGCAD_EXTRA_MM") is string extra)
				{
					RouteAction("Length");
					RouteAction("Prev runner");
					RouteNumber(1,double.Parse(extra,System.Globalization.CultureInfo.InvariantCulture));
				}
				if (Environment.GetEnvironmentVariable("FGCAD_ARCH_MM") is string height)
				{
					RouteAction("Length");
					RouteAction("Prev runner");
					RouteNumber(2,double.Parse(height,System.Globalization.CultureInfo.InvariantCulture));
				}
				WaitRouteFixture();
				if (Environment.GetEnvironmentVariable("FGCAD_MATCH_LONGEST") == "1")
				{
					RouteAction("Match longest");
					WaitRouteFixture();
				}
				foreach (var pipe in builder.Routing.Answer.Pipes)
					Console.WriteLine($"INLET {pipe.Slot+1} length={pipe.Length:F2} radius={pipe.Radius:F2}");
				if (requested != builder.Routing.Transaction.Collector.OutletFrame ||
					identity != CurveEditHistory.Identity(project)) throw new InvalidOperationException("Rerouting changed the source.");
				if (currentScan is { State.Visible:true, State.Calibrated:false } && builder.Routing.Warning == null)
					throw new InvalidOperationException("Uncalibrated scan warning missing.");
				if (Environment.GetEnvironmentVariable("FGCAD_ROUTE_EXPORT") == "1")
				{
					ApplyRoutes();
					WaitForRegeneration();
					RequestExactRebuild();
					if (Environment.GetEnvironmentVariable("FGCAD_REBUILD_UI") == "1") CheckRebuildInteraction();
					EnsureExactSnapshotCurrent();
					string output = Path.GetFullPath("artifacts/routed.fgcad");
					Directory.CreateDirectory(Path.GetDirectoryName(output));
					SaveArchive(output);
					var saved = CadProjectArchive.Load(output);
					if (!saved.ExactGeometryFresh || saved.Project.ActiveCollectorSystem.OutletFrame != requested)
						throw new InvalidOperationException("Saved routes changed the collector or lost the exact build.");
					if (pipeOd.HasValue)
					{
						foreach (var inlet in saved.Project.ActiveCollectorSystem.Inlets)
						{
							var member=saved.Project.Runners.Single(r=>r.Id==inlet.Binding.RunnerId);
							var profile=saved.Project.PlanRunner(member).Features[^1].OutputProfile;
							if (Math.Abs(profile.ApproximateOuterRadiusMillimetres*2-pipeOd.Value)>1e-6 ||
								Math.Abs(inlet.BranchOuterRadiusMillimetres*2-pipeOd.Value)>1e-6)
								throw new InvalidOperationException("Saved pipe or inlet has the wrong diameter.");
						}
						Console.WriteLine($"ROUTE_SAVED_OD {pipeOd:F3}");
					}
					Console.WriteLine($"ROUTE_SAVED {output}");
				}
				return;
			}
			finally { temp.Delete(true); }
		}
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
		if (autoRoute)
		{
			SwitchTool(BuildTool.Collector);
			Activate("Place & Auto Route");
			foreach (var port in ports.OrderBy(p => p.Center.X)) ToggleRoutePort(port);
			RouteAction("Place collector");
			var preview = builder.Routing;
			preview.Invalidate();
			var pose = preview.Layout.OutletFrame;
			var samples = new List<double>();
			for (int i = -10; i < 80; i++)
			{
				long start = Stopwatch.GetTimestamp();
				preview.Layout.OutletFrame = new(pose.Origin + pose.Normal * (12*Math.Sin(i*0.1)),pose.Tangent,pose.Normal);
				viewport.SetSelectedFrame(preview.Layout.Id,null,preview.Layout.OutletFrame);
				viewport.ResetTubes();
				DrawRoutePreview(preview);
				RouteInspector(preview);
				Render(0,0);
				if (i >= 0) samples.Add(Stopwatch.GetElapsedTime(start).TotalMilliseconds);
			}
			samples.Sort();
			Console.WriteLine($"ROUTE_DRAG p50={samples[39]:F2} p95={samples[75]:F2} ms");
			preview.Layout.OutletFrame = pose;
			RouteNumber(0,78);
			RouteNumber(1,1);
			RouteNumber(1,0);
			WaitRouteFixture();
			var independent = preview.Answer;
			RunnerAction("Select runner",3);
			RouteAction("+25");
			RouteAction("+5");
			if (preview.Answer!=null || preview.Transaction!=null || preview.Intent(3).Extra!=30)
				throw new InvalidOperationException("Length edit retained a stale proposal.");
			StartRouting(true);
			WaitRouteFixture();
			double minimum=independent.Pipes[3].Length;
			if (Math.Abs(preview.Answer.Pipes[3].Length-minimum-30)>preview.Settings.Tolerance)
				throw new InvalidOperationException("Extra length did not use shortest as its basis.");
			RouteAction("Final length");
			RouteNumber(1,minimum+30);
			WaitRouteFixture();
			if (Math.Abs(preview.Intent(3).Extra-30)>1e-6) throw new InvalidOperationException("Final length compounded the offset.");
			RouteAction("Reset length");
			WaitRouteFixture();
			if (Math.Abs(preview.Answer.Total-independent.Total)>0.001)
				throw new InvalidOperationException("Reset length did not restore the shortest pipes.");
			RouteAction("Targets");
			RouteAction("Equal length");
			WaitRouteFixture();
			if (independent.Target != null || independent.Spread <= 2 || preview.Answer.Target == null ||
				independent.Total >= preview.Answer.Total)
				throw new InvalidOperationException("Shortest routing failed to shorten independent pipes.");
			RouteAction("Shortest");
			WaitRouteFixture();
			if (preview.Answer.Target != null || Math.Abs(preview.Answer.Total-independent.Total) > 0.001)
				throw new InvalidOperationException("Route mode toggle did not restore independent routing.");
			if (project.Runners.Count != 0 || project.Mates.Count != 0 || preview.Transaction.Collector.OutletFrame.Origin.Y != 0)
				throw new InvalidOperationException("Preview changed the project or used a stale pose.");
			RouteAction("Turbo");
			SetTurboNumber(1,63,false);
			if(preview.Transaction==null || preview.Turbo?.CompressorDegrees!=63 || project.View.Turbos.Count!=0)
				throw new InvalidOperationException("Turbo adjustment invalidated the route or escaped the preview.");
			TurboAction("Back to route");
			ApplyRoutes();
			WaitForRegeneration();
			if (project.Runners.Count != 4 || evaluations.Count != 4 || evaluations.Values.Any(e => !e.Success))
				throw new InvalidOperationException("Route publication failed. " + ui.Status);
			HistoryStep(false);
			if (project.Runners.Count != 0 || project.Mates.Count != 0 || project.CollectorSystems.Count != 0)
				throw new InvalidOperationException("Undo left a partial group.");
			HistoryStep(true);
			WaitForRegeneration();
			if(TurboPlacements().Single().Settings.CompressorDegrees!=63)
				throw new InvalidOperationException("Redo lost turbo placement.");
			// Open the length panel on a committed collector without changing a binding.
			var originalSlots=project.ActiveCollectorSystem.Inlets.Select(t=>t.Binding.RunnerId).ToArray();
			var unchanged=project.Runners.Select(r=>RunnerGraphJson.Serialize(r.Graph)).ToArray();
			RunnerAction("Select runner",3);
			WaitRouteFixture();
			if (builder.Routing.Page!=4 || builder.Routing.Assign || !builder.Routing.TuningOnly)
				throw new InvalidOperationException("Runner row did not enter fixed-inlet tuning.");
			RouteNumber(1,30);
			WaitRouteFixture();
			if (ArchHandle()==null) throw new InvalidOperationException("Missing crown handle.");
			RouteAction("Apply changes");
			WaitForRegeneration();
			if (!originalSlots.SequenceEqual(project.ActiveCollectorSystem.Inlets.Select(t=>t.Binding.RunnerId)) ||
				project.Runners[3].LengthIntent.Extra!=30)
				throw new InvalidOperationException("Individual tuning changed the inlet assignment or lost the target.");
			HistoryStep(false);
			WaitForRegeneration();
			if (project.Runners[3].LengthIntent.Extra!=0 ||
				!unchanged.SequenceEqual(project.Runners.Select(r=>RunnerGraphJson.Serialize(r.Graph))))
				throw new InvalidOperationException("Undo did not restore the full group.");
			HistoryStep(true);
			WaitForRegeneration();
			if (project.Runners[3].LengthIntent.Extra!=30) throw new InvalidOperationException("Redo lost the target.");
			HistoryStep(false);
			WaitForRegeneration();
			Console.WriteLine("ROUTE_TUNE_HISTORY_OK");
			CheckPipeResize();
			// Move the first inlet back onto the start of its final bend.
			// The draft cannot rebuild, but the routing gizmo must still open.
			var draftCollector = project.ActiveCollectorSystem;
			var frame = draftCollector.OutletFrame;
			var inlet = draftCollector.Inlets[0];
			var tip = evaluations[inlet.Binding.RunnerId].Chain.Features[^1];
			var displacement = tip.EntryFrame.Origin - tip.ExitFrame.Origin + frame.Tangent;
			TransformSelection(frame.Origin + displacement,frame.ToEulerDegrees());
			WaitForRegeneration();
			draftCollector = project.ActiveCollectorSystem;
			if (draftCollector.IsResolved || !evaluations.Values.Any(e => !e.Success && e.RecoveryFeatures != null))
				throw new InvalidOperationException("Expected a recoverable invalid bend after Move.");
			Activate("Auto Route Runners");
			if (builder.Routing?.Layout.OutletFrame != draftCollector.OutletFrame || !builder.Routing.Before.Contains("invalid"))
				throw new InvalidOperationException("Auto Route did not open on the moved draft. " + ui.Status);
			RouteAction("Discard");
			if (draftCollector.IsResolved || project.CollectorSystems.Single() != draftCollector)
				throw new InvalidOperationException("Discard changed the invalid draft.");
			BeginRouting(draftCollector);
			RouteNumber(0,frame.Origin.X);
			RouteNumber(1,frame.Origin.Y);
			RouteNumber(2,frame.Origin.Z);
			WaitRouteFixture();
			ApplyRoutes();
			WaitForRegeneration();
			if (!project.ActiveCollectorSystem.IsResolved || runnerBuildErrors.Count != 0)
				throw new InvalidOperationException("Routing failed to repair the moved collector. " + ui.Status);
			Console.WriteLine("ROUTE_DRAFT_RECOVERY_OK");
			BeginRouting(project.ActiveCollectorSystem);
			WaitRouteFixture();
			var fixedSeal = builder.Routing.Layout.OutletFrame;
			RouteAction("Merge");
			RouteAction("Short + angled");
			RouteAction("Auto + parallel");
			RouteNumber(0,58);
			RouteNumber(1,20);
			WaitRouteFixture();
			var angled = builder.Routing.Transaction.Collector;
			if (angled.OutletFrame != fixedSeal || angled.MergeLength != 58 ||
				Math.Abs(CompactCollector.EntryDegrees(angled)-20) > 1e-6 ||
				CompactCollector.EntryDegrees(project.ActiveCollectorSystem) != 0)
				throw new InvalidOperationException("Angled routing changed the seal or original collector.");
			var view = new ManifoldViewState();
			viewport.CaptureView(view);
			viewport.ResetTubes();
			DrawRoutePreview(builder.Routing);
			RouteInspector(builder.Routing);
			viewport.FrameCurve(fixedSeal.Origin - fixedSeal.Tangent*35,50);
			viewport.SetOrbit(50,22,true);
			Render(0,0,"artifacts/route-merge.png");
			viewport.SetOrbit(90,0,true);
			Render(0,0,"artifacts/route-side.png");
			viewport.RestoreView(view);
			RouteAction("Targets");
			if (Environment.GetEnvironmentVariable("FGCAD_ROUTE_EXPORT") == "1")
			{
				ApplyRoutes();
				WaitForRegeneration();
				RequestExactRebuild();
				EnsureExactSnapshotCurrent();
				CaptureCompactViews(project.ActiveCollectorSystem);
				BeginRouting(project.ActiveCollectorSystem);
				RouteAction("Merge");
				WaitRouteFixture();
			}
			viewport.SetOrbit(50,22,true);
			return;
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
		// A second request and an immediate save must join the same native generation.
		long beforeBuild = document.Revision;
		RequestExactRebuild();
		RequestExactRebuild();
		EnsureExactSnapshotCurrent();
		// Begin, four members (one batch when enabled), assembly and commit.
		long mutations = ExactGeneration.Workers > 1 ? 4 : 7;
		if (document.Revision - beforeBuild != mutations)
			throw new InvalidOperationException("Identical collector rebuild requests were not coalesced.");
		if (project.ActiveCollectorSystem?.IsResolved != true) throw new InvalidOperationException(ui.Status);
		viewport.Fit();
		var firstRunner=project.Runners[0].Id;
		double common=document.CommonVolumeAsync(firstRunner,project.Runners[1].Id,CancellationToken.None).GetAwaiter().GetResult();
		double volume=document.CommonVolumeAsync(firstRunner,firstRunner,CancellationToken.None).GetAwaiter().GetResult();
		Console.WriteLine($"INTERFERENCE_CHECK Corsa runners 1/2 common={common:F6} mm3 first={volume:F3} mm3");
		if (!(common>0 && common<volume))
			throw new InvalidOperationException("Invalid solid interference volume.");
		if(autoTurbo) { CheckTurboFixture(); return; }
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
		if (project.FlangeFillets) EnsureFinishedMetal();
		document.ExportManifoldStepAsync(Path.Combine(root, "manifold.step"),project,finish).GetAwaiter().GetResult();
		document.ExportGasStepAsync(Path.Combine(root, "gas.step")).GetAwaiter().GetResult();
		document.ExportGasPackageAsync(Path.Combine(root, "flow.fggas")).GetAwaiter().GetResult();
		SwitchTool(BuildTool.CurveEdit);
		if (project.CollectorSystems.Single().HasG25 != true || project.Runners.Any(r =>
			!CurrentLength(r).Available || CurrentLength(r).Millimetres != evaluations[r.Id].LengthMillimetres))
			throw new InvalidOperationException("Reopening lost the G25 outlet or runner totals.");
		Render(0,0,referenceFixture == null ? "artifacts/runner-lengths.png" : "artifacts/reference-curves.png");
		if (viewport.Routes.Length!=4) throw new InvalidOperationException("Lost clearance paths.");
		foreach (var member in project.Runners)
		{
			var bound=project.GetEndpointConstraint(member).Value.TerminalBezierNodeId;
			var s=new CurveEditSession(member,evaluations[member.Id],bound,bound,project.CurveSettings);
			if(s.Move(s.Current,s.Index,RunnerPathPointKind.End,default)) throw new InvalidOperationException("Unlocked collector.");
		}
		if (viewport.FreeEndCount != 0 || viewport.CurveCount != 4)
			throw new InvalidOperationException("Bound runners must have curves without extension markers.");
		SwitchTool(BuildTool.Select);
		Console.WriteLine("BUILDER_OK ports=4 runners=4 collector=1");
	}
}

internal sealed partial class CadUi
{
	internal void EnterDimensionFixture(int index,string value)
	{
		var field=curveFields[index].Field;
		if (field.Disabled || field.ReadOnly || !field.Visible)
			throw new InvalidOperationException("The pipe dimension is not editable.");
		ui.FocusControl(field);
		UpdateCurveFocus(false);
		field.Text=value;
		UpdateCurveFocus(true);
	}
}
