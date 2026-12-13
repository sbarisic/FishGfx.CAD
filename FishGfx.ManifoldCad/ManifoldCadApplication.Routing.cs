using System.Numerics;
using FishGfx.Cad;
using FishGfx.Graphics;

namespace FishGfx.ManifoldCad;

internal sealed partial class ManifoldCadApplication
{
	private void BeginRouting(CadCollectorSystem existing, Guid? tuneRunner = null)
	{
		if (DeferInteraction(tuneRunner.HasValue ? "Tune length" : "Auto Route", () =>
			BeginRouting(existing == null ? null : project.CollectorSystems.Single(c => c.Id == existing.Id), tuneRunner))) return;
		var route = existing == null
			? new AutoRouteSession { Settings = project.CurveSettings with { TargetLength = 0 } }
			: AutoRouteSession.FromCollector(document,project,existing,evaluations,viewport.FindPortOutline);
		SwitchTool(BuildTool.Collector);
		builder.Routing = route;
		ui.PrecisionMode = true;
		ui.RoutingTabs(true);
		ui.Inspect(true);
		viewport.SyncCurves(project,evaluations);
		if (existing != null)
		{
			if (tuneRunner.HasValue)
			{
				route.Selected = Math.Max(0,route.Sources.FindIndex(p => p.Id == tuneRunner.Value));
				route.TuningOnly = true;
				route.Assign = false;
				route.Page = 4;
			}
			viewport.SetSelectedFrame(existing.Id,null,existing.OutletFrame);
			StartRouting();
		}
		else ui.SetStatus("Click each flange opening, then press Enter to place the collector.");
	}

	private void ToggleRoutePort(CadViewport.Port port)
	{
		var route = builder.Routing;
		int index = route.Drafts.FindIndex(d => d.Mate.Topology == port.Descriptor.Topology);
		if (index >= 0) route.Drafts.RemoveAt(index);
		else
		{
			var draft = DraftPort(port);
			if (project.Runners.Any(r => r.StartMateId == draft.Mate.Id))
				throw new InvalidOperationException("This opening is already connected.");
			if (!project.Mates.Any(m => m.Id == draft.Mate.Id))
				draft.Mate.Name = $"Port {project.Mates.Count+route.Drafts.Count+1}";
			route.Drafts.Add(draft);
		}
	}

	private void PlaceRoute()
	{
		var route = builder.Routing;
		var drafts = route.Drafts;
		int next = project.Mates.Count;
		foreach (var draft in drafts.Where(d => project.Mates.All(m => m.Id != d.Mate.Id)))
			draft.Mate.Name = $"Port {++next}";
		if (drafts.Count < 2) throw new InvalidOperationException("Select at least two flange openings.");
		var start = drafts[0].Frame;
		var center = drafts.Aggregate(CadPoint3.Zero,(sum,d) => sum + d.Frame.Origin) / drafts.Count;
		var axis = drafts.Aggregate(CadPoint3.Zero,(sum,d) => sum + d.Frame.Tangent);
		axis = axis.Length < 0.01 ? start.Tangent : axis.Normalized();
		var row = drafts[^1].Start-drafts[0].Start;
		// Choose a stable roll away from the Euler pitch singularity.
		var normal = CadPoint3.Cross(axis,row);
		var pose = new CadFrame(center + axis * 345,axis,normal);
		route.Layout = CollectorPlacementSolver.Layout(new() { OutletKind = CollectorOutletKind.GarrettG25,
			Name = $"Collector {project.CollectorSystems.Count+1}" },pose,drafts.Count,drafts[0].Diameter,drafts[0].Wall);
		foreach (var d in drafts)
			route.Sources.Add(new(Guid.NewGuid(),d.Part.Id,new(d.Start,d.Frame.Tangent,d.Frame.Normal),d.Loft,d.Diameter/2));
		viewport.SetSelectedFrame(route.Layout.Id,null,pose);
		viewport.FrameCurve(CadPoint3.Lerp(center,pose.Origin,0.5),240);
		StartRouting();
	}

	private void StartRouting(bool lengthOnly = false)
	{
		var route = builder.Routing;
		route.Invalidate();
		if (!lengthOnly || route.Identity != CurveEditHistory.Identity(project) || route.Reference != currentScan?.State)
		{
			route.Baseline=null;
			route.EditIndex=-1;
			route.RequestedFinal=null;
		}
		if (loadingScan != null || currentScan is { State.Visible: true, State.Calibrated: true, Proximity: null })
			throw new InvalidOperationException("Wait for the calibrated scan clearance index.");
		var ports = route.Inputs();
		var excluded = ports.Select(p => p.Id).ToHashSet();
		var others = viewport.Routes.Where(r => !excluded.Contains(r.Id)).ToArray();
		if (others.Length != project.Runners.Count(r => !excluded.Contains(r.Id)))
			throw new InvalidOperationException("Evaluate all other runners before routing.");
		route.Reference = currentScan == null ? null : currentScan.State with { };
		bool warn = route.Reference is { Visible:true, Calibrated:false };
		var surfaces = AutoRoutingSolver.Obstacles(viewport.Surfaces(),route.Layout.Id,route.Reference);
		var request = new RoutingRequest(route.Layout.DeepClone(),ports,route.Settings,others,surfaces,route.Bores(),route.Mode);
		route.Identity = CurveEditHistory.Identity(project);
		var intents = Enumerable.Range(0,ports.Length).Select(route.Intent).ToArray();
		var basis = route.Baseline;
		var edited = route.EditIndex<0 && route.TuningOnly ? ports.Length : route.EditIndex;
		var finalLength = route.RequestedFinal;
		route.Warning = warn ? "Uncalibrated scan ignored" : null;
		route.Progress = "Finding shortest paths";
		var epoch = projectEpoch;
		var source = route.Search = new CancellationTokenSource();
		var token = source.Token;
		ui.SetStatus(route.Mode == RoutingMode.Shortest
			? "Searching for the shortest routes. Move the outlet to retry or press Esc to discard."
			: "Searching for equal-length routes. Move the outlet to retry or press Esc to discard.");
		_ = Task.Run(() =>
		{
			RoutingResult result = null;
			string message = null;
			try
			{
				var solver = new AutoRoutingSolver(request,token);
				if (request.Mode == RoutingMode.EqualLength) result=solver.Solve();
				else
				{
					void Report(string text) => route.Updates.Enqueue(() =>
					{
						if (builder.Routing==route && route.Search==source) route.Progress=text;
					});
					if (finalLength.HasValue && edited>=0 && edited<ports.Length)
					{
						basis ??= solver.Tune(Enumerable.Repeat(new RunnerLengthIntent(),ports.Length).ToArray()).Basis;
						double extra=finalLength.Value-basis.Answer.Pipes[edited].Length;
						if (extra < -0.0005) throw new InvalidOperationException($"Below shortest route ({basis.Answer.Pipes[edited].Length:F2} mm).");
						intents[edited]=new(Math.Max(0,extra));
					}
					var preview=solver.Tune(intents,basis,edited,Report);
					basis=preview.Basis;
					result=preview.Answer;
				}
			}
			catch (OperationCanceledException) when (token.IsCancellationRequested) { return; }
			catch (Exception error) { message = error.Message; }
			route.Updates.Enqueue(() =>
			{
				if (builder.Routing != route || route.Search != source) return;
				route.Search = null;
				source.Dispose();
				if (epoch != projectEpoch || route.Identity != CurveEditHistory.Identity(project) || route.Reference != currentScan?.State)
				{
					ui.SetStatus("Model or scan changed. Recalculate routes.",true);
					return;
				}
				route.Baseline=basis;
				route.RequestedFinal=null;
				if (message != null) { route.Progress=message; ui.SetStatus(message,true); return; }
				route.Progress=null;
				try
				{
					route.Transaction = RoutingTransaction.Prepare(document,project,request.System,route.Drafts.ToArray(),ports,result)
						with { Active=ports[route.Selected].Id };
				}
				catch (Exception error) { route.Progress=error.Message; ui.SetStatus(error.Message,true); return; }
				route.Answer = result;
				if (result.Tuning != null)
					for (int i=0;i<ports.Length;i++) route.Intents[i]=result.Tuning[i].Intent;
				route.Warning = warn ? "Uncalibrated scan ignored" : null;
				ui.SetStatus(result.Matched ? "Routes ready. Inspect the preview and apply or move the outlet."
					: "Target missed. Review the best complete alternative before accepting.",!result.Matched);
			});
		});
	}

	private void UpdateRouting(CadRect bounds, Vector2 mouse, bool available, bool click, bool keys, bool enter)
	{
		var route = builder.Routing;
		if (route.Layout == null)
		{
			if (keys && input.WasKeyPressed(Key.H)) builder.AllPorts = !builder.AllPorts;
			builder.Hover = available ? viewport.FindPort(bounds,mouse) : null;
			if (click && builder.Hover != null) ToggleRoutePort(builder.Hover);
			if (enter) PlaceRoute();
			else
			{
				ui.CurveInspector($"AUTO ROUTE   /   {route.Drafts.Count} ports",[],[],-1,["Place collector","Discard"],
					["Click openings to select or remove.","Enter to place. H shows all holes."]);
				return;
			}
		}
		route.Pump();
		if (route.Identity != null && (route.Answer != null || route.Search != null) &&
			(route.Reference != currentScan?.State || route.Identity != CurveEditHistory.Identity(project)))
		{
			route.Invalidate();
			ui.SetStatus("Project or scan changed. Recalculate routes.",true);
		}
		if (route.PendingAt>0 && Environment.TickCount64>=route.PendingAt) StartRouting(true);
		if (available && !ui.TurboOpen) PickPreview(route,mouse,click);
		DrawRoutePreview(route);
		RouteInspector(route);
	}

	private void DrawRoutePreview(AutoRouteSession route)
	{
		var system = route.Layout;
		viewport.ShowCompact(system,system.OutletFrame,null,route.Bores());

		for (int i = 0; i < route.Sources.Count; i++)
		{
			if (route.Isolate && route.Selected!=i) continue;
			var draft = route.Drafts[i];
			var previous = route.Sources[i].Previous;
			var path = (route.Answer ?? route.Ghost)?.Pipes[i];
			if (previous != null)
			{
				var ghost = viewport.NextTube();
				ghost.Opacity = 37;
				ghost.Tint = new(200,206,214);
				foreach (var span in previous) ghost.Append(span,draft.Diameter/2);
				ghost.Upload();
			}
			var tube = viewport.NextTube();
			tube.Tint = RunnerPalette[i % RunnerPalette.Length];
			tube.Opacity = (byte)(route.Answer==null ? 49 : route.Selected == i || route.Hover==i ? 195 : 90);
			// A direct cubic can fold over at a close inlet. Show a thin
			// guide until there is a checked route to display at full size.
			if (path == null)
			{
				var end = system.GetWorldInletFrame(system.Inlets[route.Slot(i)]);
				var guide = RunnerPathGenerator.Connect(new(draft.Start,draft.Frame.Tangent,draft.Frame.Normal),end);
				tube.Append(guide,Math.Min(1.5,draft.Diameter/12),circularSides:12);
				tube.Upload();
				continue;
			}
			tube.AppendRouteLoft(draft);
			bool dragging=archGhost!=null && archDrag?.Session==route && i==route.Selected;
			if (dragging) tube.Tint=new(255,185,72);
			foreach (var span in dragging ? archGhost : path.Spans) tube.Append(span,draft.Diameter/2,circularSides:48);
			tube.Upload();
		}
	}
}
