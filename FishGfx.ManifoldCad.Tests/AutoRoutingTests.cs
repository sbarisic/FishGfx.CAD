using FishGfx.Cad;
using Xunit;

namespace FishGfx.ManifoldCad.Tests;

public sealed class AutoRoutingTests(ITestOutputHelper log)
{
	private static RoutingRequest Pair()
	{
		var layout = CollectorPlacementSolver.Layout(new(),new(new(0,0,320),new(0,0,1),new(1,0,0)),2,42.4,2);
		var ports = new[] { -60,60 }.Select(x => new RoutePort(Guid.NewGuid(),Guid.NewGuid(),
			new(new(x,0,0),new(0,0,1),new(1,0,0)),0,21.2)).ToArray();
		return new(layout,ports,new(),[],[],Mode:RoutingMode.EqualLength);
	}

	[Fact]
	public void ScanPolicyAndBlockedPlacement()
	{
		var pair = Pair();
		var mesh = new CadTessellation
		{
			Vertices = [new(-500,-500,300,0,0,1),new(500,-500,300,0,0,1),new(0,500,300,0,0,1)],
			Indices = [0,1,2], Faces = [new(1,null,0,3)]
		};
		var surface = new RunnerClearanceService.Surface("Scan",new(mesh),null,null,System.Numerics.Matrix4x4.Identity);
		var scan = new ReferenceMeshState { Visible = true };
		Assert.Empty(AutoRoutingSolver.Obstacles([surface],pair.System.Id,scan));
		scan.Calibrated = true;
		var active = AutoRoutingSolver.Obstacles([surface],pair.System.Id,scan);
		Assert.Single(active);
		var error = Assert.Throws<InvalidOperationException>(() =>
			new AutoRoutingSolver(pair with { Surfaces=active },TestContext.Current.CancellationToken).Solve());
		Assert.Contains("Scan",error.Message);
		scan.Visible = false;
		Assert.Empty(AutoRoutingSolver.Obstacles([surface],pair.System.Id,scan));
	}

	[Fact]
	public void ResizeUsesBoundInletAndRejectsInvalidDimensionsAtomically()
	{
		var pair=Pair();
		var route=new AutoRouteSession { Existing=true,Layout=pair.System };
		route.Sources.AddRange(pair.Ports);
		for (int i=0;i<2;i++)
		{
			route.Drafts.Add(new(new CadMate(),new CadPart()));
			route.Layout.Inlets[1-i].Binding=new() { RunnerId=pair.Ports[i].Id,TerminalBezierNodeId=Guid.NewGuid() };
		}
		var seal=route.Layout.OutletFrame;
		route.ResizePipe(0,38);
		Assert.Equal(seal,route.Layout.OutletFrame);
		Assert.Equal(19,route.Layout.Inlets[1].BranchOuterRadiusMillimetres);
		Assert.Equal(21.2,route.Layout.Inlets[0].BranchOuterRadiusMillimetres);
		Assert.Equal(17,route.Bores()[1]);
		Assert.Equal(19.2,route.Bores()[0]);
		var valid=route.Layout;
		Assert.Throws<FormatException>(()=>route.ResizePipe(0,4));
		Assert.Throws<FormatException>(()=>route.ResizePipe(1,19));
		Assert.Throws<FormatException>(()=>route.ResizePipe(0,double.NaN));
		route.Intents[1]=new(Locked:true);
		route.AllPipes=true;
		Assert.Throws<InvalidOperationException>(()=>route.ResizePipe(0,44));
		Assert.Same(valid,route.Layout);
		Assert.Equal(38,route.Drafts[0].Diameter);
		Assert.Equal(42.4,route.Drafts[1].Diameter);
		route.Intents.Clear();
		route.ResizePipe(1,1.5);
		Assert.Equal(17.5,route.Bores()[1]);
		Assert.Equal(19.7,route.Bores()[0]);
		Assert.All(route.Drafts,d=>Assert.Equal(1.5,d.Wall));
	}

	[Fact]
	public void AssignmentsAndPins()
	{
		var pair = Pair();
		RoutePort[] ports = [..pair.Ports,..pair.Ports];
		var ends = ports.Select(p => p.Start).ToArray();
		Assert.Equal(24,PortAssignmentSolver.Enumerate(ports,ends).Length);
		ports[0] = ports[0] with { Pin = 3 };
		var pinned = PortAssignmentSolver.Enumerate(ports,ends);
		Assert.Equal(6,pinned.Length);
		Assert.All(pinned,s => Assert.Equal(3,s[0]));
		ports[1] = ports[1] with { Pin = 3 };
		Assert.Empty(PortAssignmentSolver.Enumerate(ports,ends));
	}

	[Fact]
	public void ReturnBendsRespectAnOpposingOutlet()
	{
		var pair = Pair();
		pair.System.OutletFrame = new(new(0,150,40),new(0,0,-1),new(1,0,0));
		var answer = new AutoRoutingSolver(pair,TestContext.Current.CancellationToken).Solve();
		Assert.True(answer.Matched);
		foreach (var p in answer.Pipes)
		{
			Assert.True(p.Spans[0].B.Z > p.Spans[0].A.Z);
			Assert.True(p.Spans[^1].C.Z > p.Spans[^1].D.Z);
		}
	}

	[Fact]
	public void ShortestIgnoresLengthGoalAndKeepsPinnedRoutesValid()
	{
		var token = TestContext.Current.CancellationToken;
		var pair = Pair();
		var start = pair.Ports[0].Start;
		pair.Ports[0] = pair.Ports[0] with { Pin=1, Start=new(start.Origin+new CadPoint3(0,0,85),start.Tangent,start.Normal) };
		var request = pair with { Mode=RoutingMode.Shortest, Settings=new(TargetLength:350,Tolerance:0.01) };
		var result = new AutoRoutingSolver(request,token).Solve();
		Assert.Null(result.Target);
		Assert.True(result.Matched);
		Assert.Equal(1,result.Pipes[0].Slot);
		Assert.True(result.Pipes[0].Length+70 < result.Pipes[1].Length);
		Assert.True(result.Clearance.Gap >= 0);
		Assert.All(result.Pipes,p => Assert.True(p.Radius > 21.2));
		var auto = new AutoRoutingSolver(request with { Settings=new() },token).Solve();
		Assert.Equal(result.Total,auto.Total,6);
		Assert.True(result.Total < new AutoRoutingSolver(pair,token).Solve().Total);
		Assert.Throws<InvalidOperationException>(() => new AutoRoutingSolver(request with { Settings=new(Clearance:10) },token).Solve());
		Assert.Throws<OperationCanceledException>(() => new AutoRoutingSolver(request,new CancellationToken(true)).Solve());
	}

	[Fact]
	public void TargetsLocksAndCancellation()
	{
		var token = TestContext.Current.CancellationToken;
		var pair = Pair();
		Assert.Throws<OperationCanceledException>(() => new AutoRoutingSolver(pair,new CancellationToken(true)).Solve());
		Assert.Throws<InvalidOperationException>(() => new AutoRoutingSolver(pair with { Settings = new(Clearance:10) },token).Solve());
		var matched = new AutoRoutingSolver(pair with { Settings = new(TargetLength:310) },token).Solve();
		Assert.True(matched.Matched);
		var shortest = new AutoRoutingSolver(pair,token).Solve();
		Assert.Equal(1,shortest.Pipes[0].Slot);
		var crossed = new AutoRoutingSolver(pair with { Ports = pair.Ports.Select((p,i) => p with { Pin=i }).ToArray() },token).Solve();
		Assert.Equal(0,crossed.Pipes[0].Slot);
		Assert.True(shortest.Target < crossed.Target);
		Assert.All(matched.Pipes,p => Assert.InRange(p.Length,308,312));
		var impossible = new AutoRoutingSolver(pair with { Settings = new(TargetLength:1) },token).Solve();
		Assert.False(impossible.Matched);
		Assert.Equal(2,impossible.Pipes.Length);
		var fixedPaths = matched.Pipes.Select((p,i) => pair.Ports[i] with { Pin=p.Slot, Previous=p.Spans,
			Rules=p.Spans.Select(s => new CurveRule(LockedAxes:7,TangentLocked:true,LockedLength:RunnerLength.ArcLength(s))).ToArray() }).ToArray();
		var locked = new AutoRoutingSolver(pair with { Ports=fixedPaths, Settings=new(TargetLength:330) },token).Solve();
		Assert.False(locked.Matched);
		Assert.Equal(matched.Pipes[0].Spans,locked.Pipes[0].Spans);
		var independent = new AutoRoutingSolver(pair with { Ports=fixedPaths, Mode=RoutingMode.Shortest },token).Solve();
		for (int i = 0; i < fixedPaths.Length; i++)
			Assert.Equal(fixedPaths[i].Previous,independent.Pipes[i].Spans);
	}

	[Theory]
	[InlineData(false)]
	[InlineData(true)]
	public Task RouteCorsa(bool local) => CheckCorsa(local,0);

	[Theory]
	[InlineData(false,35)]
	[InlineData(true,20)]
	public Task AngledCorsa(bool local, double degrees) => CheckCorsa(local,degrees);

	[Theory]
	[InlineData(false,0)]
	[InlineData(true,0)]
	[InlineData(true,20)]
	public Task ShortestCorsa(bool local, double degrees) => CheckCorsa(local,degrees,RoutingMode.Shortest);

	[Fact]
	public Task ShortestOffsetCorsa() => CheckCorsa(false,0,RoutingMode.Shortest,offset:true);

	[Theory]
	[InlineData(false)]
	[InlineData(true)]
	public Task CloseOutlet(bool local) => CheckCorsa(local,25,RoutingMode.Shortest,close:true);

	[Theory]
	[InlineData(false)]
	[InlineData(true)]
	public Task RaisedRunner(bool local) => CheckCorsa(local,25,RoutingMode.Shortest,close:true,arch:75);

	[Fact]
	public Task TuneCloseOutlet() => CheckCorsa(true,25,RoutingMode.Shortest,close:true,extra:100);

	[Fact]
	public void TuneBaseline()
	{
		var pair=Pair() with { Mode=RoutingMode.Shortest };
		var solver=new AutoRoutingSolver(pair,TestContext.Current.CancellationToken);
		var first=solver.Tune([new(),new()]);
		foreach (var extra in new[] { 10,25,50,75,100,150 })
		{
			var tuned=solver.Tune([new(),new(extra)],first.Basis,1);
			var answer=tuned.Answer;
			log.WriteLine($"extra {extra}, error {answer.Tuning[1].Error:F3}, rise {answer.Tuning[1].Height:F1}");
			Assert.True(answer.Matched);
			Assert.InRange(answer.Pipes[1].Length-first.Answer.Pipes[1].Length,extra-0.1,extra+0.1);
			Assert.Equal(first.Answer.Pipes[1].Spans[0].A, answer.Pipes[1].Spans[0].A);
			Assert.Equal(first.Answer.Pipes[1].Spans[^1].D, answer.Pipes[1].Spans[^1].D);
			Assert.Equal(first.Answer.Pipes[1].Slot,answer.Pipes[1].Slot);
			Assert.Equal(first.Answer.Pipes[0].Spans,answer.Pipes[0].Spans);
		}
	}

	[Fact]
	public void TuneFrozenRunnerAndCancel()
	{
		var token=TestContext.Current.CancellationToken;
		var pair=Pair() with { Mode=RoutingMode.Shortest };
		var first=new AutoRoutingSolver(pair,token).Solve();
		var fixedPath=first.Pipes[0];
		pair.Ports[0]=pair.Ports[0] with { Pin=fixedPath.Slot, Previous=fixedPath.Spans, Frozen=true };
		var solver=new AutoRoutingSolver(pair,token);
		var tuned=solver.Tune([new(15,null,true),new(30)],selected:1);
		Assert.True(tuned.Answer.Matched);
		Assert.Equal(fixedPath.Spans,tuned.Answer.Pipes[0].Spans);
		Assert.Equal(15,tuned.Answer.Tuning[0].Intent.Extra);
		Assert.Equal(fixedPath.Spans,new AutoRoutingSolver(pair with { Mode=RoutingMode.EqualLength },token).Solve().Pipes[0].Spans);
		var moved=pair.System.DeepClone();
		moved.OutletFrame=new(new(5,0,320),new(0,0,1),new(1,0,0));
		Assert.Contains("locked",Assert.Throws<InvalidOperationException>(()=>
			new AutoRoutingSolver(pair with { System=moved },token).Solve()).Message);
		Assert.Throws<OperationCanceledException>(()=>new AutoRoutingSolver(pair,new CancellationToken(true))
			.Tune([new(),new(30)],tuned.Basis,1));
		Assert.Throws<ArgumentException>(()=>solver.Tune([new(),new(double.NaN)]));
	}

	[Fact]
	public void TuneManualAndImpossible()
	{
		var pair=Pair() with { Mode=RoutingMode.Shortest };
		var solver=new AutoRoutingSolver(pair,TestContext.Current.CancellationToken);
		var manual=solver.Tune([new(),new(0,75)],selected:1);
		Assert.Equal(75,Math.Abs(manual.Answer.Tuning[1].Height));
		var length=manual.Answer.Pipes[1].Length;
		Assert.Equal(length-manual.Basis.Answer.Pipes[1].Length,manual.Answer.Tuning[1].Intent.Extra,5);
		var reset=solver.Tune([new(),new()],manual.Basis,1);
		Assert.Equal(manual.Basis.Answer.Total,reset.Answer.Total,6);
		var miss=solver.Tune([new(),new(50000)],manual.Basis,1);
		Assert.False(miss.Answer.Matched);
		Assert.True(miss.Answer.Tuning[1].Error < -2);
		Assert.True(miss.Answer.Clearance.Gap>=0);
		Assert.Equal(length,manual.Answer.Pipes[1].Length);
	}

	private async Task CheckCorsa(bool local, double degrees, RoutingMode mode = RoutingMode.EqualLength,
		bool offset = false, bool close = false, double arch = 0, double extra = 0)
	{
		var token = TestContext.Current.CancellationToken;
		using var doc = await CadDocument.CreateAsync(token);
		var project = new ManifoldProject();
		var ports = new List<RoutePort>();
		var drafts = new List<RunnerDraft>();
		CadCollectorSystem system;
		var dir = Directory.CreateTempSubdirectory("cad-route-");
		try
		{
			if (local)
			{
				string file = Environment.GetEnvironmentVariable(close ? "FGCAD_CLOSE_FIXTURE" : "FGCAD_CURVE_FIXTURE");
				if (string.IsNullOrEmpty(file)) return;
				var archive = Path.Combine(dir.FullName,"copy.fgcad");
				File.Copy(file,archive);
				var package = CadProjectArchive.Load(archive);
				project = package.Project;
				string model = Path.Combine(dir.FullName,"model.xbf");
				File.WriteAllBytes(model,package.ModelDocument);
				await doc.LoadXcafAsync(model,token);
				await ManifoldCadApplication.RestoreResolvedMateSelectorsAsync(doc,project,token);
				system = project.CollectorSystems.Single();
				foreach (var runner in project.Runners)
				{
					drafts.Add(new(project.Mates.Single(m => m.Id == runner.StartMateId),project.Parts.Single()));
					var result = await project.EvaluateRunnerAsync(doc,runner,token);
					ports.Add(AutoRouteSession.ExistingPort(runner,result,drafts[^1]));
					log.WriteLine($"Before {result.LengthMillimetres:F3}  r={ports[^1].Radius} loft={ports[^1].Loft}");
				}
			}
			else
			{
				var part = project.AddPart("Corsa flange");
				await doc.ImportStepAsync(part,Path.Combine(AppContext.BaseDirectory,"TestData","corsa_flange.step"),token);
				var openings = (await doc.GetTopologyAsync(part.Id,token)).Value
					.Where(t => t.Topology.Kind == CadTopologyKind.ClosedProfile && t.Axis.Z > 0.99)
					.OrderByDescending(t => t.RadiusMillimetres).Take(4).OrderBy(t => t.Center.X);
				foreach (var o in openings)
				{
					var mate = new CadMate { PartId=part.Id, Name=$"Port {ports.Count+1}" };
					drafts.Add(new(mate,part));
					var result = (await doc.GetMateFrameAsync(o.Topology,o.Center,token)).Value;
					var f = result.Frame;
					mate.Rebind(o.Topology,f,result.RadiusMillimetres);
					ports.Add(new(Guid.NewGuid(),part.Id,new(f.Origin+f.Tangent*30,f.Tangent,f.Normal),30,21.2));
				}
				system = CollectorPlacementSolver.Layout(new() { OutletKind = CollectorOutletKind.GarrettG25 },
					new(new(78,0,350),new(0,0,1),new(1,0,0)),4,42.4,2);
			}
			// A local archive can have different ODs and wall thicknesses from
			// the stock 42.4 mm Corsa fixture. Keep each inlet bound to its pipe.
			var session = new AutoRouteSession { Existing = local, Layout = system };
			session.Drafts.AddRange(drafts);
			session.Sources.AddRange(ports);
			CadCollectorSystem Place(CadFrame seal)
			{
				system.OutletFrame = seal;
				return session.Repack(system,drafts[0].Diameter,drafts[0].Wall,degrees);
			}
			if (offset)
			{
				var rot = CadQuaternion.FromEulerDegrees(new(-1.224449,-89.555063,70.028573));
				system.OutletFrame = new(new(99.99337,57.931332,144.005157),rot.Rotate(new(1,0,0)),rot.Rotate(new(0,1,0)));
			}
			if (close)
			{
				var rot = CadQuaternion.FromEulerDegrees(new(-1.193002,-89.476517,66.306521));
				var seal = new CadFrame(new(116.277611,45.979683,121.158714),rot.Rotate(new(1,0,0)),rot.Rotate(new(0,1,0)));
				system = system.DeepClone();
				system.AutoLength = false;
				system.MergeLength = 50;
				system = Place(seal);
			}
			else if (degrees > 0)
			{
				var seal = system.OutletFrame;
				if (local)
				{
					var rot = CadQuaternion.FromEulerDegrees(new(-12.23601,-175.16677,91.704165));
					seal = new(new(43.965858,23.269361,161.78949),rot.Rotate(new(1,0,0)),rot.Rotate(new(0,1,0)));
				}
				system = system.DeepClone();
				system.AutoLength = false;
				system.MergeLength = CompactCollector.ShortLength(system);
				if (!local) Assert.Equal(58,system.MergeLength);
				system = Place(seal);
			}
			var mesh = (await doc.TessellatePartAsync(project.Parts.Single().Id,cancellationToken:token)).Value;
			if (arch > 0) ports[^1] = ports[^1] with { ArchHeight=arch };
			var request = new RoutingRequest(system,ports.ToArray(),project.CurveSettings,[],
				[new("Flange",new(mesh),project.Parts.Single().Id,null,System.Numerics.Matrix4x4.Identity)],session.Bores(),mode);
			var watch = System.Diagnostics.Stopwatch.StartNew();
			var solver = new AutoRoutingSolver(request,token);
			var answer = extra>0 ? solver.Tune([new(),new(),new(),new(extra)]).Answer : solver.Solve();
			if (extra>0) Assert.InRange(answer.Pipes[^1].Length-answer.Tuning[^1].Baseline,extra-2,extra+2);
			log.WriteLine($"{mode} {watch.Elapsed.TotalMilliseconds:F0} ms gap={answer.Clearance.Gap:F3} target={answer.Target:F3} total={answer.Total:F3}");
			if (mode == RoutingMode.Shortest)
			{
				Assert.Null(answer.Target);
				Assert.True(answer.Spread > 2);
			}
			foreach (var p in answer.Pipes) log.WriteLine($"Slot {p.Slot} {p.Length:F3} R={p.Radius:F3}");
			Assert.True(answer.Matched);
			Assert.True(answer.Clearance.Gap >= 0);
			if (arch > 0)
			{
				var raised = answer.Pipes[^1];
				var start = request.Ports[^1].Start;
				var end = system.GetWorldInletFrame(system.Inlets[raised.Slot]);
				var up = RunnerPathGenerator.ArchAxis(start,end,system.OutletFrame.Tangent);
				Assert.Equal(2,raised.Spans.Length);
				Assert.Equal(arch,CadPoint3.Dot(raised.Spans[0].D-start.Origin,up),6);
				Assert.Equal(end.Origin,raised.Spans[^1].D);
				Assert.Equal(start.Origin,raised.Spans[0].A);
				Assert.True(raised.Radius > ports[^1].Radius);
			}
			var tx = RoutingTransaction.Prepare(doc,project,system,drafts.ToArray(),request.Ports,answer);
			var undo = RoutingTransaction.Capture(project,system.Id,tx.Added);
			var prior = project.Runners.Select(r => RunnerGraphJson.Serialize(r.Graph)).ToArray();
			var pending = tx.Stage(project);
			foreach (var mate in tx.Added) await doc.BindMateSelectorAsync(mate,token);
			project.PublishRoute(pending);
			Assert.Equal(4,project.Runners.Count);
			Assert.Equal(system.OutletFrame,project.ActiveCollectorSystem.OutletFrame);
			project.PublishRoute(undo.Stage(project));
			Assert.Equal(prior,project.Runners.Select(r => RunnerGraphJson.Serialize(r.Graph)).ToArray());
			Assert.Equal(local ? 4 : 0,project.Mates.Count);
			project.PublishRoute(tx.Stage(project));
			var saved = RunnerCollectionJson.Deserialize(RunnerCollectionJson.Serialize(project));
			Assert.Equal(extra,saved.Runners.Single(r=>r.Id==ports[^1].Id).LengthIntent.Extra);
			var roundTrip = saved.CollectorSystems.Single();
			Assert.Equal(system.OutletFrame,roundTrip.OutletFrame);
			Assert.Equal(degrees,CompactCollector.EntryDegrees(roundTrip),7);
			// A moved collector can fail on its first inlet, leaving the other
			// evaluations on the previous generation. Repair at the new pose.
			var broken = tx.Stage(project);
			var old = new Dictionary<Guid,RunnerEvaluationResult>();
			foreach (var member in broken.Runners) old[member.Id] = await broken.EvaluateRunnerAsync(doc,member,token);
			var group = broken.ActiveCollectorSystem;
			if (!local && degrees == 0 && !offset && !close && arch == 0 && extra == 0)
			{
				// Resizing just the circular pipe leaves the existing start profile intact.
				var resize = AutoRouteSession.FromCollector(doc,broken,group,old);
				resize.Drafts[0].Wall = 1.8;
				RoutingTransaction.Prepare(doc,broken,resize.Layout,resize.Drafts.ToArray(),resize.Inputs(),answer);
				Assert.Equal(2.0,resize.Drafts[0].EvaluatedOpeningWall);
				Assert.Equal(1.8,resize.Drafts[0].Wall);
			}
			var pose = group.OutletFrame;
			group.OutletFrame = new(pose.Origin + new CadPoint3(0,1,0),pose.Tangent,pose.Normal);
			var binding = group.Inlets[0].Binding;
			var first = broken.Runners.Single(r => r.Id == binding.RunnerId);
			first.Graph.Nodes.Single(n => n.Id == binding.TerminalBezierNodeId).Properties["endHandleLength"] = "0.001";
			group.CommitEdit();
			group.IsResolved = false;
			group.Diagnostic = "Invalid bend";
			old[first.Id] = await broken.EvaluateRunnerAsync(doc,first,token);
			Assert.False(old[first.Id].Success);
			var outlines = broken.Mates.ToDictionary(m => m.Id, _ => new PortOutline([]));
			var recovery = AutoRouteSession.FromCollector(doc,broken,group,old,id => outlines[id]);
			Assert.All(recovery.Drafts, d => Assert.Same(outlines[d.Mate.Id], d.Opening));
			Assert.Contains("invalid",recovery.Before);
			var inputs = recovery.Inputs();
			for (int i = 0; i < inputs.Length; i++)
				Assert.Equal(group.GetWorldInletFrame(group.Inlets[recovery.OriginalSlot(i)]).Origin,inputs[i].Previous[^1].D);
			var repair = new AutoRoutingSolver(request with { System = recovery.Layout, Ports = inputs },token).Solve();
			var fixedGroup = RoutingTransaction.Prepare(doc,broken,recovery.Layout,recovery.Drafts.ToArray(),inputs,repair);
			Assert.Equal(group.OutletFrame,fixedGroup.Collector.OutletFrame);
			Assert.True(fixedGroup.Collector.IsResolved);
			Assert.Null(fixedGroup.Collector.Diagnostic);
			Assert.False(group.IsResolved);
			Assert.Equal("Invalid bend",group.Diagnostic);
			var missing = group.DeepClone();
			missing.Inlets[0].Binding = null;
			Assert.Contains("inlet",Assert.Throws<InvalidOperationException>(() =>
				AutoRouteSession.FromCollector(doc,broken,missing,old)).Message);
			if (Environment.GetEnvironmentVariable("FGCAD_ROUTE_EXPORT") == "1")
			{
				HeadlessCfdExport.RebuildPublishedGasGeometry(doc,project);
				for (int i = 0; i < ports.Count; i++)
				for (int j = 0; j < i; j++)
				{
					double volume = await doc.CommonVolumeAsync(ports[i].Id,ports[j].Id,token);
					log.WriteLine($"Volume {i}/{j} {volume}");
					Assert.InRange(volume,0,0.001);
				}
				string file = Path.Combine(dir.FullName,"routed.fgcad");
				string model = Path.Combine(dir.FullName,"routed.xbf");
				await doc.SaveXcafAsync(model,token);
				CadProjectArchive.Save(file,project,File.ReadAllBytes(model));
				var loaded = CadProjectArchive.Load(file);
				Assert.True(loaded.ExactGeometryFresh);
				Assert.Equal(degrees, CompactCollector.EntryDegrees(loaded.Project.ActiveCollectorSystem), 6);
				await doc.ExportStepAsync(Path.Combine(dir.FullName,"model.step"),token);
				await doc.ExportGasStepAsync(Path.Combine(dir.FullName,"gas.step"),token);
				HeadlessCfdExport.Export(file,Path.Combine(dir.FullName,"flow.fggas"));
			}
		}
		finally { dir.Delete(true); }
	}

	[Theory]
	[InlineData(CollectorOutletKind.GarrettG25)]
	[InlineData(CollectorOutletKind.Plain)]
	public void FixedSeal(CollectorOutletKind kind)
	{
		var pose = new CadFrame(new(22,33,44), new(1,2,-3), new(0,1,0));
		var system = CollectorPlacementSolver.Layout(new() { OutletKind = kind }, pose, 4, 42.4, 2);
		Assert.Equal(80.8, system.MergeLength, 5);
		Assert.Equal(pose, system.OutletFrame);
		system.AutoLength = false;
		system.MergeLength = 100;
		var moved = CollectorPlacementSolver.Layout(system, pose, 4, 42.4, 2);
		Assert.Equal(pose, moved.OutletFrame);
		Assert.All(moved.Inlets, i => Assert.Equal(-100, i.LocalFrame.Origin.X, 5));
		Assert.Equal(44.4, (moved.Inlets[0].LocalFrame.Origin - moved.Inlets[1].LocalFrame.Origin).Length, 5);
	}
}
