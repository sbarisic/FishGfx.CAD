using System.Numerics;
using FishGfx.Cad;
using FishGfx.Graphics;
using Xunit;

namespace FishGfx.ManifoldCad.Tests;

public sealed class ConstructionTests
{
	[Fact]
	public void SectionDeletionProtectsBranchesAndTheOnlyRemainingFeature()
	{
		var graph = new RunnerGraph();
		var start = graph.AddNode(RunnerNodes.StartRunner);
		var curve = graph.AddNode(RunnerNodes.CubicBezier);
		var output = graph.AddNode(RunnerNodes.RunnerOutput);
		var branch = graph.AddNode(RunnerNodes.Straight);
		void Connect(RunnerNode a, RunnerNode b) =>
			Assert.True(graph.TryConnect(a.Id, "runner", b.Id, "runner", out _, out var error), error);
		Connect(start, curve);
		Connect(curve, output);
		Assert.Throws<InvalidOperationException>(() => RunnerGraphBuilder.RemoveSection(graph, curve, output));
		Connect(curve, branch);
		Assert.Throws<InvalidOperationException>(() => RunnerGraphBuilder.RemoveSection(graph, curve, branch));
		Assert.Contains(curve, graph.Nodes);
		Assert.Equal(3,graph.Connections.Count);
	}

	private static void CheckFlangeRing(CadTessellation mesh, RunnerFeature loft, Vector3[] lines)
	{
		var origin = loft.EntryFrame.Origin.ToVector3();
		var axis = loft.EntryFrame.Tangent.ToVector3();
		var ring = mesh.Vertices.Select(v => new Vector3(v.X, v.Y, v.Z))
			.Where(p => Math.Abs(Vector3.Dot(p - origin, axis)) < 0.001f).ToArray();
		Assert.True(ring.Length >= 12);
		foreach (var p in ring)
		{
			float distance = float.PositiveInfinity;
			for (int i = 0; i < lines.Length; i += 2)
			{
				var a = lines[i];
				var edge = lines[i+1] - a;
				if (edge.LengthSquared() < 1e-10f) continue;
				float t = Math.Clamp(Vector3.Dot(p - a, edge) / edge.LengthSquared(), 0, 1);
				distance = Math.Min(distance, Vector3.Distance(p, a + edge * t));
			}
			Assert.Equal(loft.InputProfile.WallThicknessMillimetres, distance, 2);
		}
	}

	private static RunnerDraft Draft()
	{
		var part = new CadPart();
		var mate = new CadMate { PartId = part.Id };
		mate.Rebind(new(part.Id, 1, CadTopologyKind.ClosedProfile),
			new(new(0,0,5), new(0,0,1), new(1,0,0)), 19);
		return new(mate, part);
	}

	[Fact]
	public void OutlineFollowsPlacedAndFlippedPortsAndRecomputesWallOffset()
	{
		var frame = new CadFrame(new(85, -12, 72), new(1, 2, 3), new(2, 1, 0));
		Vector3 P(double x, double y) => frame.TransformLocalPoint(new(0, x, y)).ToVector3();
		// Unordered edges and mixed directions match the STEP edge transfer.
		var outline = new PortOutline([P(-25,-10), P(25,-10), P(25,10), P(25,-10),
			P(-25,10), P(-25,-10), P(25,10), P(-25,10)]);
		var radii = outline.OuterRadii(frame, 2);
		Assert.Same(radii, outline.OuterRadii(frame, 2));
		Assert.Equal(27, radii[0], 3);
		Assert.Equal(12, radii[PortOutline.Sides / 4], 3);
		Assert.Equal(12 * Math.Sqrt(2), radii[PortOutline.Sides / 8], 3);
		var thicker = outline.OuterRadii(frame, 3);
		Assert.Equal(13, thicker[PortOutline.Sides / 4], 3);
		var flipped = outline.OuterRadii(frame.Flipped(), 3);
		Assert.Equal(28, flipped[0], 3);
		Assert.Equal(13, flipped[PortOutline.Sides / 4], 3);
	}

	[Fact]
	public void ViewportUsesWholeWindowUnlessGraphIsOpen()
	{
		Assert.Equal(new CadRect(0,0,1920,1080), CadLayout.Viewport(1920,1080));
		Assert.Equal(CadLayout.GraphHeight, CadLayout.Viewport(1920,1080,true).Y);
	}

	[Fact]
	public void CurvePickingClampsToTheVisibleSegment()
	{
		var a = new Vector2(30, 50);
		var b = new Vector2(130, 50);
		Assert.Equal(0.25f, CadViewport.SegmentParameter(a,b,new(55,56)));
		Assert.Equal(1, CadViewport.SegmentParameter(a,b,new(200,40)));
		Assert.Equal(0, CadViewport.SegmentParameter(a,b,new(20,40)));
		Assert.Equal(0, CadViewport.SegmentParameter(a,a,a));
	}

	[Fact]
	public void HeightAdjustmentPreservesThePlanarCoordinates()
	{
		var controller = new ConstructionController();
		var ray = new PickingRay(new(30,40,100), -Vector3.UnitZ);
		Assert.Equal(new CadPoint3(30,40,5), controller.PlaceOnPlane(ray, new(1,1), new(0,0,5), 0, false, 1));
		Assert.Equal(new CadPoint3(30,40,15), controller.PlaceOnPlane(ray, new(1,6), new(0,0,5), 0, true, 2));
		Assert.Null(controller.PlaceOnPlane(ray, new(1,6), new(0,0,5), 1, false, 2));
	}

	[Fact]
	public void SmoothingIsTangentContinuousAndIgnoresUnplacedCursor()
	{
		var draft = Draft();
		Assert.False(draft.Place());
		draft.Cursor = new(0,0,105);
		Assert.True(draft.Place());
		draft.Cursor = new(30,0,205);
		Assert.True(draft.Place());
		draft.Cursor = new(30,0,205);
		Assert.False(draft.Place());
		draft.Cursor = new(70,0,315);
		draft.Smooth(true);
		Assert.Equal(3, draft.Spans.Count);
		draft.Smooth(false);
		Assert.Equal(2, draft.Spans.Count);
		var a = draft.Spans[0];
		var b = draft.Spans[1];
		Assert.Equal(draft.Start, a.A);
		Assert.Equal(draft.Frame.Tangent, (a.B-a.A).Normalized());
		Assert.Equal(a.D,b.A);
		Assert.True(((a.D-a.C).Normalized() - (b.B-b.A).Normalized()).Length < 1e-10);
		draft.Flip();
		Assert.Equal(new CadPoint3(0,0,-95), draft.Points[0]);
		draft.Flip();
		Assert.Equal(new CadPoint3(0,0,105), draft.Points[0]);
	}

	[Fact]
	public void ExtensionFitRespectsPipeDiameterAndLeavesGentleSectionsAlone()
	{
		var source = Draft();
		var frame = source.Frame;
		var draft = new RunnerDraft(source.Mate, source.Part) { ExtensionFrame = frame };
		var end = frame.TransformLocalPoint(new(0, 100, 0));
		draft.Points.Add(end);
		draft.Smooth(false);
		var bend = Assert.Single(draft.Spans);
		Assert.Equal(end, bend.D);
		Assert.True(bend.MinimumRadius(512) > draft.Diameter / 2);
		Assert.True(((bend.B - bend.A).Normalized() - frame.Tangent).Length < 1e-8);
		draft.Diameter = 120;
		draft.Smooth(false);
		Assert.True(Assert.Single(draft.ExtensionRadii) < draft.Diameter / 2);
		draft.Points[0] = frame.TransformLocalPoint(new(90, 0, 0));
		draft.Smooth(false);
		var straight = Assert.Single(draft.Spans);
		Assert.Equal(frame.TransformLocalPoint(new(30, 0, 0)), straight.B);
		Assert.Equal(frame.TransformLocalPoint(new(60, 0, 0)), straight.C);
	}

	[Fact]
	public void SplittingPreservesTheEntireSpatialCurve()
	{
		CubicSpan span = new(new(0,0,0), new(40,0,0), new(80,-30,20), new(130,20,35));
		var (left,right) = span.Split(0.37);
		for (int i = 0; i <= 100; i++)
		{
			double t = i / 100d;
			Assert.True((left.At(t)-span.At(t*0.37)).Length < 1e-10);
			Assert.True((right.At(t)-span.At(0.37+t*0.63)).Length < 1e-10);
		}
		Assert.True(double.IsFinite(span.Radius(0.2)));
		Assert.True(double.IsPositiveInfinity(new CubicSpan(default,new(1,0,0),new(2,0,0),new(3,0,0)).Radius(0.5)));
	}

	[Fact]
	public async Task DrawingOnCorsaPreservesSpatialPointsAndPickSources()
	{
		var token = TestContext.Current.CancellationToken;
		await using var document = await CadDocument.CreateAsync(token);
		var project = new ManifoldProject();
		var part = project.AddPart("flange");
		await document.ImportStepAsync(part, Path.Combine(AppContext.BaseDirectory, "TestData", "corsa_flange.step"), token);
		var opening = (await document.GetTopologyAsync(part.Id, token)).Value
			.Where(t => t.Topology.Kind == CadTopologyKind.ClosedProfile).MaxBy(t => t.RadiusMillimetres);
		var partMesh = (await document.TessellatePartAsync(part.Id, cancellationToken: token)).Value;
		var openingEdges = partMesh.ProfileEdges.Where(e => e.TopologyId == opening.Topology.TopologyId).ToArray();
		Assert.NotEmpty(openingEdges);
		Assert.DoesNotContain(partMesh.Edges, e => e.Kind == CadTopologyKind.ClosedProfile);
		Assert.All(openingEdges.SelectMany(e => e.Points), p =>
			Assert.InRange((p - opening.Center).Length, 0, opening.RadiusMillimetres + 0.01));
		var frame = (await document.GetMateFrameAsync(opening.Topology, opening.Center, token)).Value;
		var mate = new CadMate { PartId = part.Id };
		mate.Rebind(opening.Topology, frame.Frame, frame.RadiusMillimetres);
		var draft = new RunnerDraft(mate,part);
		foreach (var p in new CadPoint3[] { new(110,0,0), new(220,20,10), new(355,30,65) })
			draft.Points.Add(frame.Frame.TransformLocalPoint(p));
		var (pending, initial) = await RunnerGraphBuilder.BuildDraftAsync(document,draft);
		Assert.True(initial.Success);
		var tight = new RunnerDraft(mate, part);
		tight.Points.Add(tight.Start + tight.Frame.Tangent * 5);
		tight.Points.Add(tight.Points[0] + tight.Frame.Normal * 5);
		var (invalidRunner, invalid) = await RunnerGraphBuilder.BuildDraftAsync(document, tight);
		Assert.False(invalid.Success);
		Assert.Null(invalid.Chain);
		Assert.Equal(3, invalid.EditFeatures.Count);
		Assert.True((invalid.EditFeatures[^1].ExitFrame.Origin - tight.Points[^1]).Length < 1e-5);
		Assert.Equal(2, invalidRunner.Graph.Nodes.Count(n => n.DefinitionId == RunnerNodes.CubicBezier));
		Assert.Empty(project.Mates);
		Assert.Empty(project.Runners);
		project.AddLoadedMate(mate);
		var runner = project.AddRunner(mate.Id,graph:pending.Graph);
		var result = await project.EvaluateRunnerAsync(document,runner,token);
		RunnerGraphBuilder.RequireValid(result);
		Assert.Equal(RunnerFeatureKind.LoftTransition,result.Chain.Features[0].Kind);
		Assert.Equal(4,result.Chain.Features.Count);
		for (int i = 0; i < draft.Points.Count; i++)
			Assert.True((result.Chain.Features[i+1].ExitFrame.Origin - draft.Points[i]).Length < 1e-5);
		// Trim back to the flange transition. Each previous endpoint must remain extendable.
		var trimmed = runner.DeepClone();
		var output = trimmed.Graph.Nodes.Single(n => n.DefinitionId == RunnerNodes.RunnerOutput);
		var trimmedLength = trimmed.Graph.Nodes.Single(n => n.DefinitionId == RunnerNodes.RunnerLength);
		for (int i = result.Chain.Features.Count - 1; i > 0; i--)
		{
			var tail = trimmed.Graph.Nodes.Single(n => n.Id == result.Chain.Features[i].NodeId);
			RunnerGraphBuilder.RemoveSection(trimmed.Graph, tail, output);
			var previous = result.Chain.Features[i-1];
			foreach (var target in new[] { output, trimmedLength })
				Assert.Equal(previous.NodeId, trimmed.Graph.Connections.Single(c => c.InputNodeId == target.Id).OutputNodeId);
			var shorter = await project.EvaluateRunnerAsync(document,trimmed,token);
			RunnerGraphBuilder.RequireValid(shorter);
			Assert.Equal(i,shorter.Chain.Features.Count);
			Assert.True((shorter.Chain.EndFrame.Origin - previous.ExitFrame.Origin).Length < 1e-5);
		}
		Assert.Equal(3,runner.Graph.Nodes.Count(n => n.DefinitionId == RunnerNodes.CubicBezier));
		var entry = result.Chain.EndFrame;
		// Two oblique extensions whose original equal handles reproduce the
		// curvature diagnostics from the Corsa session.
		foreach (var (chordLength, cross) in new[] { (44d, 598.953337), (120d, 4702.040730) })
		{
			double lateral = 3 * cross / chordLength;
			double forward = Math.Sqrt(chordLength * chordLength - lateral * lateral);
			var target = entry.TransformLocalPoint(new(forward, lateral, 0));
			var turn = new RunnerDraft(mate, part) { ExtensionFrame = entry, Cursor = target };
			turn.Smooth(true);
			var preview = Assert.Single(turn.Spans);
			Assert.True(turn.Place());
			var extended = await RunnerGraphBuilder.ExtendAsync(document, project, runner, turn);
			Assert.Equal(preview, Assert.Single(turn.Spans));
			var checkedTurn = await project.EvaluateRunnerAsync(document, extended, token);
			RunnerGraphBuilder.RequireValid(checkedTurn);
			var bend = checkedTurn.Chain.Features[^1];
			Assert.Equal(entry, bend.EntryFrame);
			Assert.True((bend.ExitFrame.Origin - target).Length < 1e-5);
			Assert.True((bend.Control1 - preview.B).Length < 1e-5);
			Assert.True((bend.Control2 - preview.C).Length < 1e-5);
		}
		var impossible = new RunnerDraft(mate, part) { ExtensionFrame = entry };
		impossible.Points.Add(entry.TransformLocalPoint(new(0, 5, 0)));
		var before = runner.Graph.Nodes.Count;
		var failure = await Assert.ThrowsAsync<InvalidOperationException>(() =>
			RunnerGraphBuilder.ExtendAsync(document, project, runner, impossible));
		Assert.Contains("Backspace", failure.Message);
		Assert.DoesNotContain("cross magnitudes", failure.Message);
		Assert.True(Assert.Single(impossible.ExtensionRadii) < impossible.Diameter / 2);
		Assert.Equal(before, runner.Graph.Nodes.Count);
		var extension = new RunnerDraft(mate, part) { ExtensionFrame = entry };
		Assert.Equal(0, extension.Loft);
		Assert.Equal(entry.Origin, extension.Start);
		await Assert.ThrowsAsync<InvalidOperationException>(() =>
			RunnerGraphBuilder.ExtendAsync(document, project, runner, extension));
		extension.Points.Add(entry.TransformLocalPoint(new(85,10,5)));
		extension.Points.Add(entry.TransformLocalPoint(new(150,25,-20)));
		var appended = await RunnerGraphBuilder.ExtendAsync(document, project, runner, extension);
		Assert.Equal(runner.Graph.Nodes.Count + 2, appended.Graph.Nodes.Count);
		Assert.Equal(runner.Id, appended.Id);
		Assert.Equal(runner.StartMateId, appended.StartMateId);
		var after = await project.EvaluateRunnerAsync(document, appended, token);
		RunnerGraphBuilder.RequireValid(after);
		Assert.Equal(result.Chain.ActiveProfile, after.Chain.ActiveProfile);
		Assert.Equal(6, after.Chain.Features.Count);
		for (int i = 0; i < 4; ++i)
			Assert.Equal(result.Chain.Features[i], after.Chain.Features[i]);
		Assert.Equal(entry, after.Chain.Features[4].EntryFrame);
		Assert.True((after.Chain.EndFrame.Origin - extension.Points[^1]).Length < 1e-5);
		var length = appended.Graph.Nodes.Single(n => n.DefinitionId == RunnerNodes.RunnerLength);
		Assert.Contains(appended.Graph.Connections, c => c.InputNodeId == length.Id &&
			c.OutputNodeId == after.Chain.Features[^1].NodeId);

		var lines = CadViewport.BuildEdgeLineVertices(openingEdges);
		var outline = new PortOutline(lines);
		var mesh = CadViewport.EvaluatedMesh([result], findOutline: id => id == mate.Id ? outline : null);
		CheckFlangeRing(mesh, result.Chain.Features[0], lines);
		for (int i = 0; i < PortOutline.Sides; i++)
		{
			var outlet = mesh.Vertices[PortOutline.Sides + i];
			var next = mesh.Vertices[2 * PortOutline.Sides + i];
			var point = new Vector3(outlet.X, outlet.Y, outlet.Z);
			Assert.Equal(draft.Diameter / 2, Vector3.Distance(point, draft.Start.ToVector3()), 3);
			Assert.True(Vector3.Distance(point, new(next.X, next.Y, next.Z)) < 0.001f);
		}
		Assert.Equal(4,mesh.Faces.Length);
		Assert.All(mesh.Faces, face => Assert.Equal(runner.Id, Assert.Single(face.Sources).OwnerId));
		Assert.All(mesh.Indices, i => Assert.True(i < mesh.Vertices.Length));
		Assert.All(mesh.Vertices, v => Assert.True(float.IsFinite(v.X + v.Y + v.Z)));
	}
}
