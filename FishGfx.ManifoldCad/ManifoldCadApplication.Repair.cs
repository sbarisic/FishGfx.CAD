using FishGfx.Cad;

namespace FishGfx.ManifoldCad;

internal sealed partial class ManifoldCadApplication
{
	private sealed record Proposal(string Identity, long Epoch, CadRunner[] Changes, string[] Summary,
		RunnerClearanceService.Surface[] Obstacles = null);
	private Proposal proposal;

	private void CancelProposal()
	{
		optimization?.Cancel();
		optimization?.Dispose();
		optimization = null;
		proposal = null;
		viewport.Proposed.Clear();
	}

	private void PreviewChanges(IReadOnlyList<CurveEditSession> sessions, string title, bool optimize = false)
	{
		var changes = new List<CadRunner>();
		var report = new List<string>();
		var routes = viewport.Routes.ToDictionary(r => r.Id);
		double gap = double.PositiveInfinity;
		bool within = true;
		double displacement = 0, oldRadius = double.PositiveInfinity, newRadius = double.PositiveInfinity;
		foreach (var s in sessions)
		{
			if (!s.Certify(s.Current, optimize) || !s.LockedLengthsMatch(s.Current))
				throw new InvalidOperationException("No certified fit. Check locked handles and the minimum radius.");
			var copy = s.Encode(document, project, s.Current, out var after);
			RunnerGraphBuilder.RequireValid(after);
			for (int i = 0; i < s.Initial.Length; i++)
			{
				if (!s.Cubic(i)) continue;
				oldRadius = Math.Min(oldRadius, CurveAnalysis.Measure(s.Initial[i]).Radius);
				newRadius = Math.Min(newRadius, CurveAnalysis.Measure(s.Current[i]).Radius);
				displacement = Math.Max(displacement, (s.Initial[i].D - s.Current[i].D).Length);
			}
			double old = RunnerLength.Measure(evaluations[copy.Id], null, null).Millimetres;
			var line = $"{copy.Name}  {old:F1} > {after.LengthMillimetres:F1}";
			if (optimize)
			{
				double error = after.LengthMillimetres - s.Settings.TargetLength;
				within &= Math.Abs(error) <= s.Settings.Tolerance;
				line += $"   {error:+0.00;-0.00;0} mm";
				var owner = routes[copy.Id];
				routes[copy.Id] = RunnerClearanceService.Sample(copy.Id, owner.Part, owner.Collector, after.EditFeatures, null, 24);
			}
			report.Add(line);
			if (!s.Initial.SequenceEqual(s.Current)) changes.Add(copy);
		}
		if (optimize)
		{
			foreach (var s in sessions)
				gap = Math.Min(gap, RunnerClearanceService.Measure(routes[s.Original.Id], routes.Values, viewport.Surfaces(), true).Gap);
			if (gap < project.CurveSettings.Clearance) throw new InvalidOperationException("Final fit violates the required clearance.");
			if (!within) title = "Outside tolerance";
			report.Insert(0, $"Gap ~{gap:F2} mm   Target {project.CurveSettings.TargetLength:F2}");
		}
		if (changes.Count == 0) throw new InvalidOperationException(optimize
			? within ? "Already within tolerance." : "No better feasible fit. Check the target, locks and maximum movement."
			: "Nothing to preview.");
		CancelProposal();
		foreach (var s in sessions)
			for (int i = 0; i < s.Current.Length; i++)
				if (s.Cubic(i) && s.Current[i] != s.Initial[i]) viewport.Proposed[s.Features[i].NodeId] = s.Current[i];
		proposal = new(CurveEditHistory.Identity(project), projectEpoch, changes.ToArray(),
			[$"{title}   Move {displacement:F2} mm", $"R {oldRadius:F2} > {newRadius:F2} mm", .. report], optimize ? viewport.Surfaces() : null);
		ui.Inspect(true);
		ui.SetStatus(within ? "Preview in white. Apply or discard changes." :
			"Target missed. Review the best feasible result before applying.", !within);
	}

	private void AcceptProposal()
	{
		var staged = proposal;
		CancelProposal();
		if (staged == null || staged.Epoch != projectEpoch || staged.Identity != CurveEditHistory.Identity(project) ||
			staged.Obstacles != null && !staged.Obstacles.SequenceEqual(viewport.Surfaces()))
			throw new InvalidOperationException("The project changed. Generate a new preview.");
		var runners = staged.Changes.Select(c => project.Runners.Single(r => r.Id == c.Id)).ToArray();
		var before = BeginChange(runners);
		var id = NodeId;
		for (int i = 0; i < runners.Length; i++)
		{
			runners[i].Graph = staged.Changes[i].Graph;
			runners[i].CurveRules = staged.Changes[i].CurveRules;
			CommitCurve(runners[i]);
		}
		if (ActiveGraph.Nodes.Any(n => n.Id == id)) nodeCanvas.SelectBySource(id, ActiveGraph);
		EndChange(before);
		RegenerateChanged(runners);
		ui.SetStatus("Applied curve changes.");
	}

	private void RepairCurve(string action)
	{
		var s = Session();
		int i = s.Index;
		if (action == "Restore valid")
		{
			curveHistory.Check(project);
			if (!curveHistory.Valid.TryGetValue(ActiveRunner.Id, out var saved))
				throw new InvalidOperationException("No previous valid shape in this session.");
			var copy = ActiveRunner.DeepClone();
			saved.Apply(copy);
			var test = project.EvaluateRunnerAsync(document, copy).GetAwaiter().GetResult();
			RunnerGraphBuilder.RequireValid(test);
			CancelProposal();
			foreach (var f in test.Chain.Features.Where(f => f.Kind == RunnerFeatureKind.CubicBezier))
				viewport.Proposed[f.NodeId] = CubicSpan.From(f);
			proposal = new(CurveEditHistory.Identity(project), projectEpoch, [copy],
				["Restore last valid shape",$"Length {CurrentLength(ActiveRunner).Millimetres:F2} > {test.LengthMillimetres:F2} mm",
				$"Min R {test.Chain.Features.Where(f=>f.Kind==RunnerFeatureKind.CubicBezier).Select(f=>CurveAnalysis.Measure(CubicSpan.From(f)).Radius).DefaultIfEmpty(double.PositiveInfinity).Min():F2} mm"]);
			return;
		}
		if (action.StartsWith("Mode "))
		{
			var rule = s.Rule(i);
			if (rule.TangentLocked) throw new InvalidOperationException("Unlock the tangent before changing mode.");
			var mode = (CurveTangentMode)(((int)rule.Mode + 1) % 4);
			s.Original.CurveRules[NodeId] = rule with { Mode = mode };
			if (mode == CurveTangentMode.Automatic) CurveFitSolver.SmoothJoint(s, s.Current, i);
			if (mode == CurveTangentMode.Mirrored && s.Cubic(i + 1))
				s.Move(s.Current, i, RunnerPathPointKind.Control2, s.Current[i].C);
			if (s.Current.SequenceEqual(s.Initial))
			{
				var before = BeginChange(ActiveRunner);
				ActiveRunner.CurveRules[NodeId] = s.Rule(i);
				EndChange(before);
				return;
			}
		}
		else if (action.StartsWith("Relax"))
		{
			if (!CurveFitSolver.Relax(s, action == "Relax runner"))
				throw new InvalidOperationException("Cannot relax within the allowed movement. Check locks or increase Max move.");
			PreviewChanges([s], action);
			return;
		}
		else if (!CurveFitSolver.Repair(s, s.Current, i, action == "Auto smooth"))
			throw new InvalidOperationException("No fixed-point fit. Try Relax section or move the adjoining waypoint.");
		if (!s.Certify(s.Current)) throw new InvalidOperationException("Unable to certify the proposed bend.");
		CommitSession(s);
	}
}
