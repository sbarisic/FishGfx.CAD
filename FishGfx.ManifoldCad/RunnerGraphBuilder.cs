using System.Globalization;
using FishGfx.Cad;

namespace FishGfx.ManifoldCad;

internal static class RunnerGraphBuilder
{
	private static void Link(RunnerGraph graph, RunnerNode from, RunnerNode to,
		string output = "runner", string input = "runner")
	{
		if (!graph.TryConnect(from.Id, output, to.Id, input, out _, out string error))
			throw new InvalidOperationException(error);
	}

	private static string Number(double n) => n.ToString("R", CultureInfo.InvariantCulture);

	internal static void SetSpan(RunnerNode node, CadFrame entry, CubicSpan span)
	{
		var c = entry.InverseTransformPoint(span.C);
		var d = entry.InverseTransformPoint(span.D);
		node.Properties["startHandleLength"] = Number((span.B - span.A).Length);
		node.Properties["control2T"] = Number(c.X);
		node.Properties["control2U"] = Number(c.Y);
		node.Properties["control2V"] = Number(c.Z);
		node.Properties["endT"] = Number(d.X);
		node.Properties["endU"] = Number(d.Y);
		node.Properties["endV"] = Number(d.Z);
		node.Properties["endHandleLength"] = Number((span.D - span.C).Length);
	}

	// The kernel transports the profile normal through each spatial bend. Use its
	// exit frame for the next local-coordinate node, including after subdivision.
	internal static async Task<(CadRunner Runner, RunnerEvaluationResult Evaluation)> BuildDraftAsync(
		CadDocument document, RunnerDraft draft, IReadOnlyList<CubicSpan> routed = null)
	{
		if (routed == null) draft.Smooth(false);
		else
		{
			draft.Spans.Clear();
			draft.Spans.AddRange(routed);
		}
		if (draft.Spans.Count == 0) throw new InvalidOperationException("Place a point before finishing.");
		var graph = new RunnerGraph();
		var runner = new CadRunner { StartMateId = draft.Mate.Id, Graph = graph };
		var mates = new Dictionary<Guid, CadMate> { [draft.Mate.Id] = draft.Mate };
		var parts = new Dictionary<Guid, CadPart> { [draft.Part.Id] = draft.Part };
		var tail = graph.AddNode(RunnerNodes.StartRunner, 20, 220);
		tail.Properties["wallThickness"] = Number(draft.Wall);
		var pipe = graph.AddNode(RunnerNodes.CircularPipe, 300, 20);
		pipe.Properties["outerDiameter"] = Number(draft.Diameter);
		pipe.Properties["wallThickness"] = Number(draft.Wall);
		var output = graph.AddNode(RunnerNodes.RunnerOutput);
		var length = graph.AddNode(RunnerNodes.RunnerLength);
		var frame = draft.Frame;
		if (draft.Loft > 0)
		{
			var loft = graph.AddNode(RunnerNodes.LoftTransition, 300, 220);
			loft.Properties["length"] = Number(draft.Loft);
			Link(graph, tail, loft);
			Link(graph, pipe, loft, "profile", "targetProfile");
			tail = loft;
			frame = new CadFrame(draft.Start, frame.Tangent, frame.Normal);
		}
		else Link(graph, pipe, tail, "profile", "profile");

		RunnerEvaluationResult result = null;
		foreach (var span in draft.Spans)
		{
			CheckProjectRadius(draft,span,frame);
			var node = graph.AddNode(RunnerNodes.CubicBezier, tail.X + 280, 220);
			SetSpan(node, frame, span);
			Link(graph, tail, node);
			Link(graph, node, output);
			Link(graph, node, length);
			tail = node;
			result = await document.EvaluateRunnerAsync(runner, mates, parts);
			if (result.EditFeatures == null) RequireValid(result);
			frame = result.EditFeatures[^1].ExitFrame;
		}
		output.X = length.X = tail.X + 280;
		output.Y = 170;
		length.Y = 360;
		return (runner, result);
	}

	// Stage all edits on a clone. Each exit frame includes the kernel's profile twist.
	internal static async Task<CadRunner> ExtendAsync(CadDocument document, ManifoldProject project,
		CadRunner runner, RunnerDraft draft)
	{
		if (!draft.IsExtension || project.GetEndpointConstraint(runner) != null)
			throw new InvalidOperationException("Choose a free runner end.");
		draft.Smooth(false);
		if (draft.Spans.Count == 0) throw new InvalidOperationException("Place at least one new point.");
		var copy = runner.DeepClone();
		var graph = copy.Graph;
		var output = graph.Nodes.Single(n => n.DefinitionId == RunnerNodes.RunnerOutput);
		var frame = draft.Frame;
		foreach (var span in draft.Spans)
		{
			CheckProjectRadius(draft,span,frame);
			var link = graph.Connections.Single(c => c.InputNodeId == output.Id && c.InputPort == "runner");
			var tail = graph.Nodes.Single(n => n.Id == link.OutputNodeId);
			var lengths = graph.Nodes.Where(n => n.DefinitionId == RunnerNodes.RunnerLength &&
				graph.Connections.Any(c => c.InputNodeId == n.Id && c.OutputNodeId == tail.Id)).ToArray();
			double x = Math.Max(output.X, tail.X + 280);
			if (!graph.TrySpliceConnection(link.Id, RunnerNodes.CubicBezier, x, tail.Y,
				out var next, out var error)) throw new InvalidOperationException(error);
			output.X = x + 280;
			foreach (var length in lengths)
			{
				Link(graph, next, length);
				length.X = output.X;
			}
			SetSpan(next, frame, span);
			var result = await project.EvaluateRunnerAsync(document, copy);
			if (BendWarning(result) is { } warning)
				throw new InvalidOperationException($"{warning} Use Backspace and place the point farther away.");
			RequireValid(result);
			frame = result.Chain.EndFrame;
		}
		return copy;
	}

	private static void CheckProjectRadius(RunnerDraft draft, CubicSpan span, CadFrame frame)
	{
		if (draft.MinimumBendRadius>draft.Diameter/2 &&
			NativeMethods.EvaluateCubic(new(frame),new(span.B),new(span.C),new(span.D),draft.MinimumBendRadius,out _)!=NativeStatus.Ok)
			throw new InvalidOperationException($"Bend needs more room for the project minimum of {draft.MinimumBendRadius:F2} mm.");
	}

	internal static string BendWarning(RunnerEvaluationResult result)
	{
		if (result?.RecoveryFeatures == null) return null;
		var error = result.Diagnostics.FirstOrDefault(d => d.Severity == CadDiagnosticSeverity.Error);
		var feature = result.RecoveryFeatures.FirstOrDefault(f => f.NodeId == error?.NodeId);
		if (feature?.Kind != RunnerFeatureKind.CubicBezier ||
			!error.Message.Contains("curvature cannot be certified", StringComparison.OrdinalIgnoreCase)) return null;
		double minimum = CubicSpan.From(feature).MinimumRadius(256);
		double required = feature.InputProfile.ApproximateOuterRadiusMillimetres;
		return minimum <= required
			? $"Bend radius is about {minimum:F1} mm. It must exceed {required:F1} mm."
			: $"Could not verify a bend radius above {required:F1} mm.";
	}

	internal static void RequireValid(RunnerEvaluationResult result)
	{
		if (!result.Success)
			throw new InvalidOperationException(BendWarning(result) ?? string.Join(" ", result.Diagnostics.Select(d => d.Message)));
	}

	internal static RunnerNode InsertBefore(RunnerGraph graph, RunnerNode node)
	{
		var link = graph.Connections.Single(c => c.InputNodeId == node.Id && c.InputPort == "runner");
		foreach (var other in graph.Nodes.Where(n => n.X >= node.X).ToArray()) other.X += 280;
		if (!graph.TrySpliceConnection(link.Id, RunnerNodes.CubicBezier, node.X - 280, node.Y,
			out var inserted, out string error)) throw new InvalidOperationException(error);
		return inserted;
	}

	// Called on a staged graph. Preserve both the path and any length readouts
	// that were attached to the section, including the final output pair.
	internal static void RemoveSection(RunnerGraph graph, RunnerNode section, RunnerNode successor)
	{
		if (section.DefinitionId != RunnerNodes.CubicBezier)
			throw new InvalidOperationException("Select a Bezier section to delete.");
		var input = graph.Connections.Single(c => c.InputNodeId == section.Id && c.InputPort == "runner");
		var previous = graph.Nodes.Single(n => n.Id == input.OutputNodeId);
		if (previous.DefinitionId == RunnerNodes.StartRunner && successor.DefinitionId == RunnerNodes.RunnerOutput)
			throw new InvalidOperationException("This is the only section. Use Model > Delete Runner to remove the whole runner.");

		var consumers = graph.Connections.Where(c => c.OutputNodeId == section.Id)
			.Select(c => graph.Nodes.Single(n => n.Id == c.InputNodeId)).ToArray();
		if (!consumers.Contains(successor) || consumers.Any(n => n != successor && n.DefinitionId != RunnerNodes.RunnerLength))
			throw new InvalidOperationException("Disconnect other graph branches before deleting this section.");
		graph.RemoveNode(section.Id);
		foreach (var consumer in consumers) Link(graph, previous, consumer, input.OutputPort);
	}
}
