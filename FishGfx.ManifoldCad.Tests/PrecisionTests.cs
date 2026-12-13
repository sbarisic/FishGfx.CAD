using FishGfx.Cad;
using Xunit;

namespace FishGfx.ManifoldCad.Tests;

public sealed class PrecisionTests
{
	[Fact]
	public void NumericDimensionsAndLocks()
	{
		Assert.Equal(85, CurveExpression.Parse("(120-35)*2/2"));
		Assert.Equal(21.2, CurveExpression.Parse("42.4/2"));
		Assert.Throws<FormatException>(() => CurveExpression.Parse("4/0"));
		Assert.Throws<FormatException>(() => CurveExpression.Parse("3+"));
		var frame = new CadFrame(new(10, 0, 0), new(0, 1, 0), new(0, 0, 1));
		Assert.Equal(new CadPoint3(1, 8, 3), CurveConstraintSolver.Constrain(new(1, 2, 3), new(7, 8, 9), frame, 1, 0));
		var rotated = new CadFrame(default, new(1, 1, 0), new(0, 0, 1));
		Assert.True(CurveConstraintSolver.Constrain(default, new(1, 1, 0), rotated, 1, 1).Length < 1e-10);
		Assert.Equal(new CadPoint3(7, 2, 9), CurveConstraintSolver.Constrain(new(1, 2, 3), new(7, 8, 9), frame, 7, 2));
	}

	[Fact]
	public void RulesRoundTripWithoutChangingDependencyHash()
	{
		var (project, _, runner) = RunnerGraphTests.CreateProject();
		var hash = CadGeometryDependencyHash.Runner(project, runner);
		project.CurveSettings = new(33, 2, 450, 1, 14);
		var id = runner.Graph.Nodes.First().Id;
		runner.CurveRules[id] = new(CurveTangentMode.Mirrored, 3, true);
		runner.LengthIntent = new(30,75,true);
		var loaded = RunnerCollectionJson.Deserialize(RunnerCollectionJson.Serialize(project));
		Assert.True(loaded.Success);
		Assert.Equal(project.CurveSettings, loaded.Settings);
		Assert.Equal(runner.LengthIntent, loaded.Runners[0].LengthIntent);
		Assert.Equal(runner.LengthIntent, runner.DeepClone().LengthIntent);
		Assert.Equal(runner.Rule(id), loaded.Runners[0].Rule(id));
		Assert.Equal(hash, CadGeometryDependencyHash.Runner(project, runner));
		var legacy = System.Text.Json.Nodes.JsonNode.Parse(RunnerCollectionJson.Serialize(project)).AsObject();
		legacy["runners"][0]["lengthIntent"]["extra"] = -1;
		Assert.False(RunnerCollectionJson.Deserialize(legacy.ToJsonString()).Success);
		legacy["runners"][0].AsObject().Remove("lengthIntent");
		legacy["version"] = 7;
		var v7=RunnerCollectionJson.Deserialize(legacy.ToJsonString());
		Assert.True(v7.Success);
		Assert.Equal(new RunnerLengthIntent(),v7.Runners[0].LengthIntent);
		Assert.Equal(runner.Rule(id),v7.Runners[0].Rule(id));
		legacy["version"] = 6;
		legacy.Remove("curveSettings");
		legacy["runners"][0].AsObject().Remove("curveRules");
		var previous = RunnerCollectionJson.Deserialize(legacy.ToJsonString());
		Assert.True(previous.Success);
		Assert.Equal(new CurveSettings(), previous.Settings);
		Assert.Equal(CurveTangentMode.Manual, previous.Runners[0].Rule(id).Mode);
	}

	[Fact]
	public void CrossingPipesAndTriangleDistance()
	{
		var a = Guid.NewGuid(); var b = Guid.NewGuid();
		var first = new RunnerClearanceService.Route(a, null, null, [new(a, new(-40, 0, 0), new(40, 0, 0), 12, 0, 80)]);
		var second = new RunnerClearanceService.Route(b, null, null, [new(b, new(0, -40, 20), new(0, 40, 20), 12, 0, 80)]);
		Assert.Equal(-4, RunnerClearanceService.Measure(first, [second], [], true).Gap, 5);
		Assert.True(double.IsPositiveInfinity(RunnerClearanceService.Measure(first, [], [], true).Gap));
		var loft = first with { Segments = [new(a, default, new(30, 0, 0), 21, 0, 30), new(a, new(68, 0, 0), new(72, 0, 0), 21, 68, 4)] };
		Assert.True(double.IsPositiveInfinity(RunnerClearanceService.Measure(loft, [], [], true).Gap));
		Assert.Equal(new System.Numerics.Vector3(1, 1, 0), CadTriangleBvh.TrianglePoint(new(1, 1, 2), default, new(4, 0, 0), new(0, 4, 0)));
	}

	[Fact]
	public void SnapUsesHysteresisAndReleasesOutsideTolerance()
	{
		var snap = new CurveSnapService();
		snap.Begin(default);
		snap.Offer(new(8, 0, 0), new(1, 2, 3), "Point", 1);
		snap.Finish();
		snap.Begin(default);
		snap.Offer(new(12, 0, 0), new(1, 2, 3), "Point", 1);
		snap.Offer(new(9, 0, 0), default, "Edge", 2);
		snap.Finish();
		Assert.Equal("Point", snap.Label);
		snap.Begin(default);
		snap.Offer(new(18, 0, 0), default, "Point", 1);
		Assert.Null(snap.Label);
	}

	[Fact]
	public void HistoryDropsRedoAndCoalescesNudges()
	{
		var (_, _, runner) = RunnerGraphTests.CreateProject();
		var history = new CurveEditHistory();
		CurveEditHistory.State State() => new([CurveEditHistory.Snapshot.Capture(runner)], runner.Id, null, null);
		var initial = State();
		history.Record(initial, State(), "x");
		history.Record(State(), State(), "x");
		Assert.Same(initial, history.Step(false));
		Assert.Null(history.Step(false));
		history.Record(State(), State());
		Assert.Null(history.Step(true));
	}

	[Fact]
	public async Task LocalArchivePrecisionAndRoundTrip()
	{
		string path = Environment.GetEnvironmentVariable("FGCAD_CURVE_FIXTURE");
		if (string.IsNullOrEmpty(path)) return;
		var token = TestContext.Current.CancellationToken;
		var temp = Directory.CreateTempSubdirectory("fgcad-curve-");
		try
		{
			var archive = Path.Combine(temp.FullName, "copy.fgcad");
			File.Copy(path, archive);
			var package = CadProjectArchive.Load(archive);
			var project = package.Project;
			var model = Path.Combine(temp.FullName, "model.xbf");
			File.WriteAllBytes(model, package.ModelDocument);
			using var doc = await CadDocument.CreateAsync(token);
			await doc.LoadXcafAsync(model, token);
			await ManifoldCadApplication.RestoreResolvedMateSelectorsAsync(doc, project, token);
			foreach (var runner in project.Runners)
			{
				var result = await project.EvaluateRunnerAsync(doc, runner, token);
				Assert.True(result.Success);
				var feature = result.Chain.Features.First(f => f.Kind == RunnerFeatureKind.CubicBezier);
				var session = new CurveEditSession(runner, result, feature.NodeId, project.GetEndpointConstraint(runner)?.TerminalBezierNodeId, project.CurveSettings);
				var terminal = session.Initial.Length - 1;
				Assert.False(session.Free(terminal));
				var collapsed = (CubicSpan[])session.Initial.Clone();
				collapsed[terminal] = collapsed[terminal] with { B = collapsed[terminal].A };
				Assert.False(session.Certify(collapsed));
				Assert.True(CurveFitSolver.Repair(session, collapsed, terminal, false));
				Assert.True(session.Certify(collapsed));
				Assert.Equal(session.Initial[terminal].C, collapsed[terminal].C);
				Assert.Equal(session.Initial[terminal].D, collapsed[terminal].D);
				// A user archive can already sit at the radius limit. Exercise the
				// same 0.123 mm edit in the opposite direction only when the forward
				// move actually crosses it. Both evaluations must agree with the limit.
				var step = new CadPoint3(0.123, 0, 0);
				var point = feature.ExitFrame.Origin + step;
				Assert.True(session.Move(session.Current, session.Index, RunnerPathPointKind.End, point));
				if (CurveAnalysis.Measure(session.Current[session.Index]).Radius <= session.Required(session.Index))
				{
					Assert.False(session.Certify(session.Current));
					session.Encode(doc, project, session.Current, out var invalid);
					Assert.False(invalid.Success);
					session.Current = (CubicSpan[])session.Initial.Clone();
					point = feature.ExitFrame.Origin - step;
					Assert.True(session.Move(session.Current, session.Index, RunnerPathPointKind.End, point));
				}
				Assert.True(session.Certify(session.Current));
				var copy = session.Encode(doc, project, session.Current, out var after);
				Assert.True(after.Success, string.Join(" ", after.Diagnostics.Select(d => d.Message)));
				Assert.InRange((after.Chain.Features[session.Index].ExitFrame.Origin - point).Length, 0, 0.0001);
				for (int i = session.Index; i < session.Current.Length; i++)
					Assert.InRange((after.Chain.Features[i].ExitFrame.Origin - session.Current[i].D).Length, 0, 0.0001);
				runner.Graph = copy.Graph;
				runner.CommitEdit();
			}
			foreach (var c in project.CollectorSystems) c.CommitEdit();
			CadProjectArchive.Save(archive, project, package.ModelDocument, true);
			Assert.False(CadProjectArchive.Load(archive).ExactGeometryFresh);
			if (Environment.GetEnvironmentVariable("FGCAD_CURVE_EXPORT") == "1")
			{
				HeadlessCfdExport.RebuildPublishedGasGeometry(doc, project);
				await doc.SaveXcafAsync(model, token);
				CadProjectArchive.Save(archive, project, File.ReadAllBytes(model));
				Assert.True(CadProjectArchive.Load(archive).ExactGeometryFresh);
				await doc.ExportStepAsync(Path.Combine(temp.FullName, "model.step"), token);
				await doc.ExportGasStepAsync(Path.Combine(temp.FullName, "gas.step"), token);
				HeadlessCfdExport.Export(archive, Path.Combine(temp.FullName, "flow.fggas"));
			}
		}
		finally { temp.Delete(true); }
	}

	[Fact]
	public async Task LengthSearchRespectsLocksBoundsAndCancellation()
	{
		var token = TestContext.Current.CancellationToken;
		using var doc = await CadDocument.CreateAsync(token);
		var (project, mate, runner) = RunnerGraphTests.CreateProject();
		var draft = new RunnerDraft(mate, project.Parts.Single());
		draft.Points.AddRange([new(100, 0, 0), new(200, 20, 0), new(350, 20, 0)]);
		runner.Graph = (await RunnerGraphBuilder.BuildDraftAsync(doc, draft)).Runner.Graph;
		var result = await project.EvaluateRunnerAsync(doc, runner, token);
		Assert.True(result.Success);
		var id = result.Chain.Features[0].NodeId;
		var end = result.Chain.Features[^1].NodeId;
		runner.CurveRules[id] = new(LockedAxes: 7);
		var route = RunnerClearanceService.Sample(runner.Id, null, null, result.Chain.Features);
		CurveEditSession Search(double target)
		{
			var s = new CurveEditSession(runner, result, id, end, new(TargetLength: target, Tolerance: 0.25));
			RunnerLengthOptimizer.Solve([s], [route], [], token);
			Assert.Equal(s.Initial[0].D, s.Current[0].D);
			Assert.Equal(s.Initial[^1].D, s.Current[^1].D);
			Assert.Equal(s.Initial[^1].C, s.Current[^1].C);
			for (int i = 0; i < s.Current.Length; i++) Assert.True((s.Current[i].D - s.Initial[i].D).Length <= 20.000001);
			return s;
		}
		double goal = result.LengthMillimetres + 3;
		var fit = Search(goal);
		fit.Encode(doc, project, fit.Current, out var after);
		Assert.True(after.Success);
		Assert.InRange(Math.Abs(after.LengthMillimetres - goal), 0, 0.25);
		Assert.Equal(fit.Current, Search(goal).Current);
		var impossible = Search(1);
		Assert.True(RunnerLengthOptimizer.Length(impossible, impossible.Current) > 300);
		Assert.Throws<OperationCanceledException>(() => RunnerLengthOptimizer.Solve([fit], [route], [], new CancellationToken(true)));
	}

	[Fact]
	public async Task PreserveDownstreamWorldCoordinates()
	{
		var token = TestContext.Current.CancellationToken;
		using var doc = await CadDocument.CreateAsync(token);
		var (project, mate, runner) = RunnerGraphTests.CreateProject();
		var draft = new RunnerDraft(mate, project.Parts.Single());
		draft.Points.AddRange([new(100, 0, 0), new(200, 20, 0), new(350, 20, 0), new(450, 40, 0)]);
		runner.Graph = (await RunnerGraphBuilder.BuildDraftAsync(doc, draft)).Runner.Graph;
		var result = await project.EvaluateRunnerAsync(doc, runner, token);
		Assert.True(result.Success);
		var features = result.Chain.Features;
		var session = new CurveEditSession(runner, result, features[0].NodeId, null, new());
		var target = features[0].ExitFrame.Origin + new CadPoint3(0, 0, 1.123);
		Assert.True(session.Move(session.Current, 0, RunnerPathPointKind.End, target));
		Assert.True(session.Certify(session.Current));
		session.Encode(doc, project, session.Current, out var after);
		var invalid = (CubicSpan[])session.Current.Clone();
		invalid[0] = invalid[0] with { C = invalid[0].D };
		Assert.False(session.Certify(invalid));
		session.Propose(invalid, invalid[0].C, false);
		Assert.NotNull(session.Ghost);
		Assert.True(CurveAnalysis.Measure(session.Current[0]).Radius > session.Required(0));
		Assert.True(session.Propose(invalid, invalid[0].C, true));
		Assert.Null(session.Ghost);
		var repaired = (CubicSpan[])invalid.Clone();
		Assert.True(CurveFitSolver.Repair(session, repaired, 0, true));
		Assert.True(session.Certify(repaired));
		Assert.Equal(invalid[0].D, repaired[0].D);
		session.Original.CurveRules[features[0].NodeId] = new(CurveTangentMode.Mirrored);
		Assert.True(session.Move(repaired, 0, RunnerPathPointKind.Control2, repaired[0].C));
		Assert.Equal((repaired[0].D - repaired[0].C).Length, (repaired[1].B - repaired[1].A).Length, 6);
		session.Original.CurveRules[features[0].NodeId] = new(CurveTangentMode.Automatic);
		var smooth = (CubicSpan[])session.Initial.Clone();
		Assert.True(session.Move(smooth, 0, RunnerPathPointKind.End, target));
		Assert.Equal(smooth[0].D, smooth[1].A);
		Assert.Equal(session.Initial[1].D, smooth[1].D);
		Assert.Equal(session.Initial[2], smooth[2]);
		session.Original.CurveRules[features[0].NodeId] = new(CurveTangentMode.Aligned);
		var aligned = (CubicSpan[])session.Initial.Clone();
		Assert.True(session.Move(aligned, 0, RunnerPathPointKind.Control2, aligned[0].C + new CadPoint3(3, 1, 0)));
		Assert.True(CadPoint3.Cross(aligned[0].D - aligned[0].C, aligned[1].B - aligned[1].A).Length < 1e-7);
		Assert.Equal((session.Initial[1].B - session.Initial[1].A).Length, (aligned[1].B - aligned[1].A).Length, 7);
		session.Original.CurveRules[features[0].NodeId] = new(TangentLocked: true);
		Assert.False(session.Move(aligned, 1, RunnerPathPointKind.Control1, default));
		Assert.True(session.FinalizeCandidate());
		Assert.True(after.Success);
		for (int i = 0; i < features.Count; i++)
			Assert.InRange((after.Chain.Features[i].ExitFrame.Origin - (i == 0 ? target : features[i].ExitFrame.Origin)).Length, 0, 0.0001);
	}
}
