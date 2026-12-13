using FishGfx.Cad;

namespace FishGfx.ManifoldCad;

internal sealed class AutoRouteSession
{
	// Routing callbacks cannot block unrelated model regeneration or a new session.
	internal readonly System.Collections.Concurrent.ConcurrentQueue<Action> Updates = new();
	internal void Pump()
	{
		while (Updates.TryDequeue(out var callback)) callback();
	}

	internal readonly List<RunnerDraft> Drafts = new();
	internal readonly List<string> Before = new();
	internal readonly List<RoutePort> Sources = new();
	internal readonly Dictionary<int,int> Pins = new();
	internal readonly Dictionary<int,RunnerLengthIntent> Intents = new();
	internal RunnerLengthIntent Intent(int i) => Intents.GetValueOrDefault(i) ?? new();
	internal RouteBaseline Baseline;
	internal RoutingResult Ghost;
	internal bool Absolute, TuningOnly, Isolate;
	internal int EditIndex = -1;
	internal long PendingAt;
	internal string Progress;
	internal double? RequestedFinal;
	internal int? Hover;
	internal CadCollectorSystem Layout;
	internal TurboOverlayState Turbo;
	internal readonly Stack<TurboOverlayState> TurboUndo=new(), TurboRedo=new();
	internal CadFrame? BeforeDrag;
	internal bool Existing, ShowGap, AllPipes, Assign = true;
	internal int Page, Selected;
	internal RoutingMode Mode = RoutingMode.Shortest;
	internal CurveSettings Settings;
	internal RoutingResult Answer;
	internal RoutingTransaction Transaction;
	internal CancellationTokenSource Search;
	internal string Warning;
	internal string Identity;
	internal ReferenceMeshState Reference;

	internal void Invalidate()
	{
		PendingAt = 0;
		Ghost = Answer ?? Ghost;
		Search?.Cancel();
		Search?.Dispose();
		Search = null;
		Transaction = null;
		Answer = null;
		ShowGap = false;
		Warning = null;
	}

	internal int OriginalSlot(int i) => Existing ? Layout.Inlets.FindIndex(t => t.Binding.RunnerId == Sources[i].Id) : i;
	internal int Slot(int i) => Answer?.Pipes[i].Slot ?? Pins.GetValueOrDefault(i,OriginalSlot(i));

	internal double[] Bores() => Layout.Inlets.Select((t,i) =>
	{
		int port = Existing ? Sources.FindIndex(p => p.Id == t.Binding.RunnerId) : i;
		var d = Drafts[port];
		return d.Diameter/2 - d.Wall;
	}).ToArray();

	// Stage the profile and inlet layout together. A failed pack must not
	// change the displayed dimensions or invalidate the last good preview.
	internal void ResizePipe(int field,double value)
	{
		if (!double.IsFinite(value) || value<=0) throw new FormatException("Enter a positive dimension in mm.");
		if (field is <0 or >2 || Existing && field==2)
			throw new InvalidOperationException("Edit existing loft lengths in Graph > Loft Transition.");
		var proposed=new PipeProfile[Drafts.Count];
		for (int i=0;i<Drafts.Count;i++)
		{
			var draft=Drafts[i];
			var current=new PipeProfile(draft.Diameter,draft.Wall);
			bool edit=!Existing || AllPipes || i==Selected;
			var next=proposed[i]=new(edit && field==0 ? value : draft.Diameter,
				edit && field==1 ? value : draft.Wall);
			if (next.InnerRadiusMillimetres<=0)
				throw new FormatException($"Runner {i+1} OD must exceed twice its wall thickness.");
			if (next!=current && Intent(i).Locked)
				throw new InvalidOperationException($"Unlock runner {i+1} before resizing its pipe.");
		}
		var layout=Repack(Layout.DeepClone(),proposed[0].OuterDiameterMillimetres,
			proposed[0].WallThicknessMillimetres,resize:proposed);
		for (int i=0;i<Drafts.Count;i++)
		{
			Drafts[i].Diameter=proposed[i].OuterDiameterMillimetres;
			Drafts[i].Wall=proposed[i].WallThicknessMillimetres;
			if (field==2) Drafts[i].LoftLength=value;
		}
		Layout=layout;
	}

	internal CadCollectorSystem Repack(CadCollectorSystem system, double diameter, double wall,
		double? entryDegrees = null, PipeProfile[] resize = null)
	{
		if (!Existing) return CollectorPlacementSolver.Layout(system,system.OutletFrame,Drafts.Count,diameter,wall,entryDegrees);
		var profiles = system.Inlets.Select(t =>
		{
			int i=Sources.FindIndex(p => p.Id == t.Binding.RunnerId);
			var draft = Drafts[i];
			return RunnerSectionProfile.FromCircular(resize?[i] ?? new(draft.Diameter,draft.Wall));
		}).ToArray();
		CompactCollector.Pack(system,profiles,fixedOutlet:true,entryDegrees:entryDegrees);
		system.RecalculateBranchPaths();
		return system;
	}

	internal RoutePort[] Inputs() => Sources.Select((p,i) =>
	{
		var d = Drafts[i];
		return p with
		{
			Start = new(d.Start,d.Frame.Tangent,d.Frame.Normal),
			Loft = d.Loft, Radius = d.Diameter/2,
			ArchHeight = 0, Frozen = Intent(i).Locked,
			Pin = Intent(i).Locked ? OriginalSlot(i) : Pins.TryGetValue(i,out int slot) ? slot : Assign ? null : OriginalSlot(i)
		};
	}).ToArray();

	internal static AutoRouteSession FromCollector(CadDocument document, ManifoldProject project,
		CadCollectorSystem system, IReadOnlyDictionary<Guid, RunnerEvaluationResult> evaluations,
		Func<Guid, PortOutline> findOutline = null)
	{
		if (!system.CompactRadial)
			throw new InvalidOperationException("Auto Route requires a compact radial collector.");
		if (system.Inlets.Count < 2 || system.Inlets.Any(i => i.Binding == null))
			throw new InvalidOperationException("Connect a runner to each collector inlet before rerouting.");
		var ids = system.Inlets.Select(i => i.Binding.RunnerId).ToHashSet();
		var members = project.Runners.Where(r => ids.Contains(r.Id)).ToArray();
		if (members.Length != system.Inlets.Count)
			throw new InvalidOperationException("Each collector inlet needs its own existing runner.");

		// IsResolved also goes false when a Move invalidates just one terminal
		// bend. Those controls can seed a search, but cannot certify its result.
		var route = new AutoRouteSession
		{
			Existing = true, Layout = system.DeepClone(),
			Settings = project.CurveSettings with { TargetLength = 0 }
		};
		foreach (var runner in members)
		{
			var mate = project.Mates.FirstOrDefault(m => m.Id == runner.StartMateId);
			var part = project.Parts.FirstOrDefault(p => p.Id == mate?.PartId);
			if (mate?.IsResolved != true || part == null)
				throw new InvalidOperationException($"Reconnect the flange opening for {runner.Name} before routing.");
			var draft = new RunnerDraft(mate,part) { Opening = findOutline?.Invoke(mate.Id) };
			// Regeneration stops at the first bad bend. Other members can
			// still have the same edit revision but an older collector pose.
			var result = evaluations.GetValueOrDefault(runner.Id);
			if (result?.GenerationStamp != system.GenerationStamp || result.EditRevision != runner.EditRevision ||
				result.EditFeatures == null)
				result = project.EvaluateRunnerAsync(document,runner).GetAwaiter().GetResult();
			route.Intents[route.Sources.Count] = runner.LengthIntent;
			route.Sources.Add(ExistingPort(runner,result,draft));
			route.Drafts.Add(draft);
			route.Before.Add(result.Success ? result.LengthMillimetres.ToString("F1") : "invalid");
		}
		return route;
	}

	internal static RoutePort ExistingPort(CadRunner runner, RunnerEvaluationResult result, RunnerDraft draft)
	{
		if (result?.EditFeatures is not { Count: > 0 } || result.EditRevision != runner.EditRevision)
			throw new InvalidOperationException($"Cannot recover {runner.Name}. " +
				(result?.Diagnostics.FirstOrDefault()?.Message ?? "Check its runner graph."));
		var features = result.EditFeatures;
		var curves = features.Where(f => f.Kind == RunnerFeatureKind.CubicBezier).ToArray();
		int loft = features[0].Kind == RunnerFeatureKind.LoftTransition ? 1 : 0;
		if (curves.Length == 0 || curves.Length + loft != features.Count ||
			curves[0].InputProfile.Kind != RunnerProfileKind.CircularPipe || loft == 0 && draft.Loft > 0)
			throw new InvalidOperationException("Auto Route needs circular tubes with an optional flange loft followed by Bézier sections.");
		var profile = curves[0].InputProfile;
		draft.Diameter = 2 * profile.ApproximateOuterRadiusMillimetres;
		draft.Wall = profile.WallThicknessMillimetres;
		draft.LoftLength = loft == 0 ? 0 : features[0].LengthMillimetres;
		return new(runner.Id,draft.Part.Id,curves[0].EntryFrame,draft.Loft,draft.Diameter/2,
			Previous:curves.Select(CubicSpan.From).ToArray(),Rules:curves.Select(f => runner.Rule(f.NodeId)).ToArray());
	}
}
