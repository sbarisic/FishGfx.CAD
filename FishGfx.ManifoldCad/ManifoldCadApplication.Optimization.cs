using FishGfx.Cad;

namespace FishGfx.ManifoldCad;

internal sealed partial class ManifoldCadApplication
{
	private CancellationTokenSource optimization;
	private bool Reviewing => proposal != null || optimization != null;

	private double LongestValid()
	{
		var valid = project.Runners.Where(r => evaluations.TryGetValue(r.Id, out var result) && result.Success &&
			result.EditFeatures.All(f => f.Kind != RunnerFeatureKind.CubicBezier ||
				CurveAnalysis.Measure(CubicSpan.From(f)).Radius > project.CurveSettings.MinimumRadius))
			.Select(CurrentLength).Where(l => l.Available && !l.Invalid).ToArray();
		if (valid.Length == 0) throw new InvalidOperationException("No valid lengths available.");
		return valid.Max(l => l.Millimetres);
	}

	private void StartOptimization(bool all)
	{
		if (currentScan is { State.Visible: true, Proximity: null })
			throw new InvalidOperationException("Wait for the scan clearance index or hide the scan before optimizing.");
		if (HasPendingRegeneration() || viewport.Dragging != null)
			throw new InvalidOperationException("Finish editing and wait for evaluation first.");
		if (project.CurveSettings.TargetLength == 0)
			project.CurveSettings = project.CurveSettings with { TargetLength = LongestValid() };
		var settings = project.CurveSettings;
		var sessions = new List<CurveEditSession>();
		var routes = viewport.Routes;
		var surfaces = viewport.Surfaces();
		foreach (var runner in project.Runners)
		{
			if (!evaluations.TryGetValue(runner.Id, out var result) || !result.Success ||
				!CurrentLength(runner).Available || !routes.Any(r => r.Id == runner.Id))
				throw new InvalidOperationException($"Repair {runner.Name} before optimizing.");
			if (!all && runner != ActiveRunner) continue;
			var feature = result.EditFeatures.FirstOrDefault(f => f.Kind == RunnerFeatureKind.CubicBezier)
				?? throw new InvalidOperationException($"{runner.Name} has no smooth sections.");
			sessions.Add(new(runner, result, feature.NodeId, project.GetEndpointConstraint(runner)?.TerminalBezierNodeId, settings));
		}
		var identity = CurveEditHistory.Identity(project);
		var epoch = projectEpoch;
		var selection = NodeId;
		var source = optimization = new CancellationTokenSource();
		var token = source.Token;
		ui.SetStatus("Matching runner lengths. Esc cancels.");
		_ = Task.Run(() =>
		{
			Exception failure = null;
			try { RunnerLengthOptimizer.Solve(sessions.ToArray(), routes, surfaces, token); }
			catch (OperationCanceledException) when (token.IsCancellationRequested) { return; }
			catch (Exception error) { failure = error; }
			mainThreadActions.Enqueue(() =>
			{
				if (optimization != source) return;
				optimization = null;
				source.Dispose();
				if (epoch != projectEpoch || project.CurveSettings != settings || selection != NodeId ||
					identity != CurveEditHistory.Identity(project) || !surfaces.SequenceEqual(viewport.Surfaces()))
					throw new InvalidOperationException("Model or selection changed. Search discarded.");
				if (failure != null) throw new InvalidOperationException(failure.Message, failure);
				PreviewChanges(sessions, "Length match", true);
			});
		});
	}
}
