using FishGfx.Cad;

namespace FishGfx.ManifoldCad;

// Contains only the changed group. Undoing creation also removes its new
// start mates, while existing unoccupied mates belong to the base project.
internal sealed record RoutingTransaction(Guid Owner, CadCollectorSystem Collector, CadRunner[] Members,
	CadMate[] Added, Guid? Active, Guid? Selected, Guid? Inlet, TurboOverlayState Turbo=null)
{
	internal static RoutingTransaction Capture(ManifoldProject project, Guid owner, CadMate[] added)
	{
		var system = project.CollectorSystems.SingleOrDefault(c => c.Id == owner);
		var ids = system?.Inlets.Select(i => i.Binding.RunnerId).ToHashSet() ?? [];
		return new(owner,system?.DeepClone(),project.Runners.Where(r => ids.Contains(r.Id)).Select(r => r.DeepClone()).ToArray(),
			added,project.View.ActiveRunnerId,project.View.ActiveCollectorSystemId,project.View.ActiveCollectorInletId,project.View.Turbos.GetValueOrDefault(owner));
	}

	internal ManifoldProject Stage(ManifoldProject project)
	{
		var pending = new ManifoldProject { Id = project.Id, CurveSettings = project.CurveSettings,
			FlangeFillets = project.FlangeFillets, LastFilletRadius = project.LastFilletRadius };
		var live = project.CollectorSystems.SingleOrDefault(c => c.Id == Owner);
		var replaced = live?.Inlets.Select(i => i.Binding.RunnerId).ToHashSet() ?? [];
		foreach (var part in project.Parts) pending.AddLoadedPart(part);
		foreach (var mate in project.Mates.Where(m => Added.All(a => a.Id != m.Id))) pending.AddLoadedMate(mate);
		if (Collector != null)
			foreach (var mate in Added)
			{
				if (!mate.IsResolved || pending.Mates.Any(m => m.Topology == mate.Topology))
					throw new InvalidOperationException("The selected opening is no longer available.");
				pending.AddLoadedMate(mate);
			}
		var updated = Members.Select(m =>
		{
			var copy = m.DeepClone();
			var current = project.Runners.SingleOrDefault(r => r.Id == copy.Id);
			copy.SetEditRevision(Math.Max(copy.EditRevision,current?.EditRevision ?? 0));
			copy.CommitEdit();
			return copy;
		}).ToDictionary(m => m.Id);
		foreach (var r in project.Runners)
		{
			if (!replaced.Contains(r.Id)) pending.AddLoadedRunner(r);
			else if (updated.Remove(r.Id,out var next)) pending.AddLoadedRunner(next);
		}
		foreach (var r in updated.Values) pending.AddLoadedRunner(r);
		var system = Collector?.DeepClone();
		if (system != null)
		{
			system.SetGenerationRevision(Math.Max(system.GenerationRevision,live?.GenerationRevision ?? 0));
			system.CommitEdit();
		}
		foreach (var c in project.CollectorSystems)
			if (c.Id != Owner) pending.AddLoadedCollectorSystem(c);
			else if (system != null) pending.AddLoadedCollectorSystem(system);
		if (system != null && live == null) pending.AddLoadedCollectorSystem(system);
		pending.View.ActiveRunnerId = Active;
		pending.View.ActiveCollectorSystemId = Selected;
		pending.View.ActiveCollectorInletId = Inlet;
		return pending;
	}

	// Follow the live graph from its output so unused profile nodes remain intact.
	private static void ResizeProfile(CadRunner runner, RunnerDraft draft)
	{
		var graph=runner.Graph;
		var node=graph.Nodes.Single(n=>n.DefinitionId==RunnerNodes.RunnerOutput);
		RunnerNode Input(string port)
		{
			var link=graph.Connections.Single(c=>c.InputNodeId==node.Id && c.InputPort==port);
			return graph.Nodes.Single(n=>n.Id==link.OutputNodeId);
		}
		var seen=new HashSet<Guid>();
		while (node.DefinitionId is not (RunnerNodes.StartRunner or RunnerNodes.LoftTransition))
		{
			if (!seen.Add(node.Id)) throw new InvalidOperationException("Runner graph contains a cycle.");
			node=Input("runner");
		}
		bool loft=node.DefinitionId==RunnerNodes.LoftTransition;
		var pipe=Input(loft?"targetProfile":"profile");
		if (pipe.DefinitionId!=RunnerNodes.CircularPipe)
			throw new InvalidOperationException("The selected runner needs a circular pipe profile.");
		var culture=System.Globalization.CultureInfo.InvariantCulture;
		void SetDimension(string key,double value)
		{
			if (!pipe.Properties.TryGetValue(key,out var text) ||
				!double.TryParse(text,System.Globalization.NumberStyles.Float,culture,out double old) ||
				Math.Abs(old-value)>1e-9)
				pipe.Properties[key]=value.ToString("R",culture);
		}
		SetDimension("outerDiameter",draft.Diameter);
		SetDimension("wallThickness",draft.Wall);
	}

	internal static RoutingTransaction Prepare(CadDocument doc, ManifoldProject project, CadCollectorSystem layout,
		RunnerDraft[] drafts, RoutePort[] ports, RoutingResult solution)
	{
		var system = layout.DeepClone();
		var members = new List<CadRunner>();
		for (int i = 0; i < ports.Length; i++)
		{
			var p = ports[i];
			var draft = drafts[i];
			var path = solution.Pipes[i];
			var existing = project.Runners.SingleOrDefault(r => r.Id == p.Id);
			CadRunner runner;
			Guid terminal;
			if (existing != null && path.Spans.SequenceEqual(p.Previous))
			{
				runner=existing.DeepClone();
				terminal=layout.Inlets.Single(x=>x.Binding?.RunnerId==p.Id).Binding.TerminalBezierNodeId;
			}
			else if (existing != null && path.Spans.Length == p.Previous.Length)
			{
				runner = existing.DeepClone();
				var result = project.EvaluateRunnerAsync(doc,existing).GetAwaiter().GetResult();
				var nodes = result.EditFeatures.Where(f => f.Kind == RunnerFeatureKind.CubicBezier)
					.Select(f => runner.Graph.Nodes.Single(n => n.Id == f.NodeId)).ToArray();
				var frame = p.Start;
				for (int j = 0; j < nodes.Length; j++)
				{
					var span = path.Spans[j];
					RunnerGraphBuilder.SetSpan(nodes[j],frame,span);
					if (NativeMethods.EvaluateCubic(new(frame),new(span.B),new(span.C),new(span.D),p.Radius,out var curve) != NativeStatus.Ok)
						throw new InvalidOperationException("Could not encode the proposed bend.");
					frame = curve.Exit.ToManaged();
				}
				terminal = nodes[^1].Id;
			}
			else
			{
				if (p.Protected) throw new InvalidOperationException("Cannot replace locked sections.");
				var generated = RunnerGraphBuilder.BuildDraftAsync(doc,draft,path.Spans).GetAwaiter().GetResult();
				RunnerGraphBuilder.RequireValid(generated.Evaluation);
				runner = generated.Runner;
				runner.Id = p.Id;
				runner.Name = existing?.Name ?? $"Runner - {draft.Mate.Name}";
				foreach (var n in runner.Graph.Nodes.Where(n => n.DefinitionId == RunnerNodes.CubicBezier))
					runner.CurveRules[n.Id] = new(CurveTangentMode.Automatic);
				terminal = generated.Evaluation.Chain.Features[^1].NodeId;
			}
			if (existing!=null && path.Spans.Length==p.Previous.Length)
				ResizeProfile(runner,draft);
			runner.LengthIntent = solution.Tuning?[i].Intent ?? existing?.LengthIntent ?? new();
			system.Inlets[path.Slot].Binding = new() { RunnerId = p.Id, TerminalBezierNodeId = terminal };
			members.Add(runner);
		}
		var added = drafts.Select(d => d.Mate).Where(m => !project.Mates.Any(old => old.Id == m.Id)).ToArray();
		var transaction = new RoutingTransaction(system.Id,system,members.ToArray(),added,members[0].Id,system.Id,null);
		var pending = transaction.Stage(project);
		var openingWalls = new double[ports.Length];
		for (int i = 0; i < ports.Length; i++)
		{
			var runner = pending.Runners.Single(r => r.Id == ports[i].Id);
			var result = pending.EvaluateRunnerAsync(doc,runner).GetAwaiter().GetResult();
			RunnerGraphBuilder.RequireValid(result);
			var path = solution.Pipes[i];
			openingWalls[i] = result.Chain.Features[0].InputProfile.WallThicknessMillimetres;
			var profile=result.Chain.ActiveProfile;
			if (Math.Abs(profile.ApproximateOuterRadiusMillimetres-drafts[i].Diameter/2)>1e-6 ||
				Math.Abs(profile.WallThicknessMillimetres-drafts[i].Wall)>1e-6)
				throw new InvalidOperationException($"Port {i+1} changed pipe dimensions during graph conversion.");
			if (Math.Abs(result.LengthMillimetres-path.Length) > 0.01 ||
				(result.Chain.EndFrame.Origin-path.Spans[^1].D).Length > 0.001)
				throw new InvalidOperationException($"Port {i+1} changed during graph conversion.");
		}
		// Only update the preview after the whole proposed group has validated.
		for (int i = 0; i < ports.Length; i++) drafts[i].EvaluatedOpeningWall = openingWalls[i];
		// Every replacement has now passed the constrained native evaluation.
		// Clear the old draft error only on the proposed group. Undo keeps it.
		system.IsResolved = true;
		system.Diagnostic = null;
		return transaction;
	}
}
