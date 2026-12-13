using System.Numerics;
using FishGfx.Cad;
using FishGfx.Graphics;

namespace FishGfx.ManifoldCad;

internal sealed partial class ManifoldCadApplication
{
	private readonly ConstructionController builder = new();
	private Vector2 placementMouse;
	private CadFrame initialOutlet;
	private int collectorPlane = 1;
	private double lastClick;
	private Guid? lastNode;
	private Vector2 lastClickMouse;

	private void SwitchTool(BuildTool tool)
	{
		CancelTurboDrag();
		if(ui.TurboOpen) ui.Inspect(false);
		afterBuild = null;
		archDrag=null;
		archGhost=null;
		viewport.CancelActiveIm3dManipulation();
		CancelGizmoDraft();
		viewport.CancelBezierDraft();
		viewport.EndBezierDraft();
		viewport.DeselectHandle();
		viewport.CurveHover = null;
		viewport.ResetTubes();
		if (builder.Routing != null)
		{
			ui.FinishCurveField(true);
			ui.Inspect(false);
			ui.RoutingTabs(false);
		}
		builder.Reset();
		viewport.SetQuad(false);
		viewport.Isolated=null;
		CancelProposal();
		builder.Tool = tool;
		curveSession = null;
		curveAxes = 7;
		ui.PrecisionMode = tool == BuildTool.CurveEdit;
		lastNode = null;
		ui.ShowPipe(null);
		if (tool is BuildTool.Runner or BuildTool.Collector or BuildTool.CurveEdit)
		{
			if (ui.ModelOpen) ui.ToggleModel();
			builder.GraphOpen = false;
		}
		RefreshUi();
		ui.SetStatus(tool switch
		{
			BuildTool.CurveEdit => "Drag a handle to reshape a runner or click + to extend a free end.",
			BuildTool.Runner => "Choose a highlighted opening to start a runner.",
			BuildTool.Collector => "Select two or more free runner ends.",
			BuildTool.Move => "Select a part or collector. Press R to switch translation and rotation.",
			_ => "Select a component or a curve to edit it.",
		});
	}

	private RunnerDraft DraftPort(CadViewport.Port port)
	{
		var source = port.Descriptor;
		var part = project.Parts.Single(p => p.Id == source.Topology.PartId);
		var existing = project.Mates.FirstOrDefault(m => m.Topology == source.Topology);
		var mate = new CadMate
		{
			Id = existing?.Id ?? Guid.NewGuid(), PartId = part.Id,
			Name = existing?.Name ?? $"Port {project.Mates.Count + 1}",
		};
		if (existing != null)
			mate.Rebind(source.Topology, existing.LocalFrame.Value, existing.RadiusMillimetres);
		else
		{
			var result = document.GetMateFrameAsync(source.Topology, source.Center).GetAwaiter().GetResult().Value;
			mate.Rebind(source.Topology, result.Frame, result.RadiusMillimetres);
		}
		return new RunnerDraft(mate, part) { Opening = port.Outline, MinimumBendRadius = project.CurveSettings.MinimumRadius };
	}

	private void StartPipe(CadViewport.Port port, Vector2 local)
	{
		builder.Draft = DraftPort(port);
		builder.BeginPlacement(local);
		builder.Hover = null;
		ui.ShowPipe(builder.Draft);
		ui.SetStatus("Pull along the port axis. Click to set the first point.");
	}

	private void FinishPipe()
	{
		var draft = builder.Draft;
		if (draft.Points.Count == 0) { ui.SetStatus("Place at least one point.", true); return; }
		var (pending, initial) = RunnerGraphBuilder.BuildDraftAsync(document, draft).GetAwaiter().GetResult();
		var mate = draft.Mate;
		var existing = project.Mates.FirstOrDefault(m => m.Id == mate.Id);
		if (project.Runners.Any(r => r.StartMateId == mate.Id))
			throw new InvalidOperationException("This opening already has a runner.");
		if (existing == null)
		{
			document.BindMateSelectorAsync(mate).GetAwaiter().GetResult();
			project.AddLoadedMate(mate);
		}
		else if (existing.LocalFrame != mate.LocalFrame) existing.Flip();
		var runner = project.AddRunner(mate.Id, id: pending.Id, graph: pending.Graph);
		foreach (var node in runner.Graph.Nodes.Where(n=>n.DefinitionId==RunnerNodes.CubicBezier))
			runner.CurveRules[node.Id]=new(CurveTangentMode.Automatic);
		project.SetActiveCollector(null);
		selectedPart = draft.Part;
		selectedMate = existing ?? mate;
		nodeCanvas.ClearSelection();
		evaluation = null;
		viewport.SetActiveRunner(runner.Id);
		builder.Reset();
		viewport.ResetTubes();
		ui.ShowPipe(null);
		if (!initial.Success)
		{
			// A newly drawn invalid curve has no previous mesh to fall back to.
			evaluation = evaluations[runner.Id] = initial;
			var error = initial.Diagnostics.First(d => d.Severity == CadDiagnosticSeverity.Error);
			runnerBuildErrors[runner.Id] = error.Message;
			SwitchTool(BuildTool.CurveEdit);
			nodeCanvas.SelectBySource(error.NodeId, runner.Graph);
			ui.SetStatus($"Drag the red handles to repair {runner.Name}. {RunnerGraphBuilder.BendWarning(initial) ?? error.Message}", true);
			return;
		}
		RegenerateRunner(runner);
		RefreshUi();
	}

	private void PrepareCollector(Vector2 local)
	{
		if (builder.Selected.Count < 2) throw new InvalidOperationException("Select at least two free ends.");
		var transaction = CollectorSystemTransaction.Begin(project);
		// Match the inlet ordering along the collector normal, independent of click order.
		var normal = builder.Selected.Aggregate(CadPoint3.Zero, (sum, id) => sum + evaluations[id].Chain.EndFrame.Normal);
		var order = builder.Selected.OrderBy(id => CadPoint3.Dot(evaluations[id].Chain.EndFrame.Origin, normal)).ToArray();
		if (!transaction.TryCreate(order, builder.Layout, null, evaluations, out var system, out string error))
			throw new InvalidOperationException(error);
		builder.Transaction = transaction;
		builder.Collector = system.DeepClone();
		builder.CollectorTurbo=system.HasG25 ? TurboPlacement.Default(system.OutletFrame) : null;
		initialOutlet = system.OutletFrame;
		placementMouse = local;
		builder.BeginPlacement(local);
		builder.PlaceOnPlane(viewport.Ray(local), local, initialOutlet.Origin, collectorPlane, false, 1);
		ui.SetStatus("Move the collector, then press Enter to connect.");
	}

	private void FinishCollector()
	{
		var system = builder.Collector;
		var tx = builder.Transaction;
		string error;
		if (system.OutletFrame != tx.CollectorSystems.Single(s => s.Id == system.Id).OutletFrame &&
			!tx.TryUpdateConstrainedGeometry(system.Id, s => s.OutletFrame = system.OutletFrame,
				evaluations, out error)) throw new InvalidOperationException(error);
		if (!tx.Commit(out error))
			throw new InvalidOperationException(error);
		var committed = project.CollectorSystems.Single(s => s.Id == system.Id);
		if(builder.CollectorTurbo!=null) project.View.Turbos[system.Id]=builder.CollectorTurbo;
		SwitchTool(BuildTool.Move);
		SelectCollector(committed.Id);
		RegenerateCollectorSystem(committed);
	}

	private void UpdateConstruction(CadRect bounds, Vector2 mouse, bool available)
	{
		viewport.ResetTubes();
		builder.Measurement = null;
		builder.ModelOpen = ui.ModelOpen;
		var local = CadViewport.ToCameraPoint(bounds, mouse);
		bool click = available && input.WasMouseButtonPressed(MouseButton.Left);
		bool keys = !ui.TurboOpen && !ui.Typing && !ui.Modal && menu == null && !input.WasKeyPressed(Key.Escape);
		bool enter = keys && input.WasKeyPressed(Key.Enter);
		bool navigating = input.IsMouseButtonDown(MouseButton.Right) || input.IsMouseButtonDown(MouseButton.Middle);
		if (builder.Routing != null)
		{
			UpdateRouting(bounds, mouse, available && !navigating, click && !navigating, keys, enter);
			return;
		}
		if (builder.Tool == BuildTool.CurveEdit)
		{
			UpdateCurveEdit(local, mouse, available && !navigating, click && !navigating, keys, bounds.Height);
			return;
		}
		if (builder.Tool == BuildTool.Runner)
		{
			if (builder.Draft == null)
			{
				if (keys && input.WasKeyPressed(Key.H)) builder.AllPorts = !builder.AllPorts;
				builder.Hover = available && !navigating ? viewport.FindPort(bounds, mouse) : null;
				if (click && builder.Hover != null) StartPipe(builder.Hover, local);
				return;
			}
			var draft = builder.Draft;
			if (keys && input.WasKeyPressed(Key.F)) draft.Flip();
			if (keys && input.WasKeyPressed(Key.Tab)) draft.Plane = (draft.Plane + 1) % 3;
			if (keys && input.WasKeyPressed(Key.Backspace) && draft.Points.Count > 0)
				draft.Points.RemoveAt(draft.Points.Count - 1);
			if (available && !navigating) builder.PointRunner(viewport, local, input, bounds.Height);
			if (click && draft.Place()) ui.SetStatus("Click for another point or press Enter to finish.");
			if (enter) { FinishPipe(); return; }
			builder.ShowRunner(viewport);
			return;
		}
		if (builder.Tool == BuildTool.Collector)
		{
			builder.Ends.Clear();
			foreach (var runner in project.Runners)
				if (evaluations.TryGetValue(runner.Id, out var e) && e.Success && e.EditRevision == runner.EditRevision
					&& project.GetEndpointConstraint(runner) == null)
					builder.Ends[runner.Id] = e.Chain.EndFrame.Origin;
			if (keys && input.WasKeyPressed(Key.C))
			{
				builder.Layout = (CollectorLayoutPreset)(((int)builder.Layout + 1) % 3);
				if (builder.Collector != null) PrepareCollector(local);
			}
			if (builder.Collector == null)
			{
				if (click)
				{
					float best = 20;
					Guid? hit = null;
					foreach (var (id, end) in builder.Ends)
					{
						var p = viewport.Project(end);
						float d = Vector2.Distance(local, new(p.X, p.Y));
						if (CadViewport.IsProjectedPointInClip(p) && d < best) { hit = id; best = d; }
					}
					if (hit.HasValue && !builder.Selected.Remove(hit.Value)) builder.Selected.Add(hit.Value);
				}
				if (enter) PrepareCollector(local);
			}
			else
			{
				if (enter || click)
				{
					builder.ShowCollector(viewport, evaluations, builder.Collector);
					if (builder.InvalidConnection) ui.SetStatus(builder.Measurement,true);
					else FinishCollector();
					return;
				}
				var frame = builder.Collector.OutletFrame;
				if (keys && input.WasKeyPressed(Key.Tab))
				{
					collectorPlane = (collectorPlane + 1) % 3;
					initialOutlet = frame;
					placementMouse = local;
					builder.BeginPlacement(local);
				}
				if (keys && input.WasKeyPressed(Key.R))
					frame = new(frame.Origin, frame.Tangent, CadFrame.RotateAround(frame.Normal, frame.Tangent, Math.PI/12));
				if (available && !navigating)
				{
					var target = builder.PlaceOnPlane(viewport.Ray(local), local, initialOutlet.Origin, collectorPlane,
						input.IsKeyDown(Key.LeftShift) || input.IsKeyDown(Key.RightShift), viewport.CameraScale / bounds.Height);
					var n = collectorPlane switch { 0 => Vector3.UnitZ, 1 => Vector3.UnitY, _ => Vector3.UnitX };
					var ray = viewport.Ray(placementMouse);
					float dot = Vector3.Dot(ray.Direction, n);
					if (target.HasValue && Math.Abs(dot) > 0.001f && (local != placementMouse || frame.Origin != initialOutlet.Origin))
					{
						var origin = ray.GetPoint(Vector3.Dot(initialOutlet.Origin.ToVector3() - ray.Origin, n) / dot);
						frame = new(initialOutlet.Origin + target.Value - CadPoint3.FromVector3(origin), frame.Tangent, frame.Normal);
					}
				}
				builder.Collector.OutletFrame = frame;
			}
			if (builder.Collector != null) builder.ShowCollector(viewport, evaluations, builder.Collector);
			return;
		}
		if (collectorDraft != null && project.ActiveCollectorSystem is { } moving)
		{
			builder.ShowCollector(viewport, evaluations, moving, collectorDraft);
			return;
		}
		if (viewport.Dragging is { IsDirty: true } drag)
		{
			var tube = viewport.NextTube();
			tube.Append(new(drag.Start, drag.Control1, drag.Control2, drag.End),
				evaluation?.Chain?.ActiveProfile.ApproximateOuterRadiusMillimetres ?? 21.2);
			tube.Upload();
			builder.Measure(tube);
		}
		if (builder.Tool != BuildTool.Select || !available || viewport.PointerBusy) return;
		if (click && viewport.Selection.RunnerId == null) { lastNode = null; return; }
		var node = nodeCanvas.SelectedNode;
		if (node?.DefinitionId != RunnerNodes.CubicBezier) { lastNode = null; return; }
		if (click)
		{
			if (lastNode == node.Id && timer.Elapsed.TotalSeconds - lastClick < 0.38 &&
				Vector2.Distance(mouse, lastClickMouse) < 6)
			{
				EditWaypoint(node, true);
				lastNode = null;
				return;
			}
			lastNode = node.Id;
			lastClick = timer.Elapsed.TotalSeconds;
			lastClickMouse = mouse;
		}
		if (keys && input.WasKeyPressed(Key.Delete) && !viewport.TangentSelected) EditWaypoint(node, false);
	}

	private void EditWaypoint(RunnerNode node, bool insert, CadPoint3? position = null)
	{
		var runner = ActiveRunner;
		if (runner == null || evaluation?.EditFeatures == null || evaluation.RunnerId != runner.Id ||
			evaluation.EditRevision != runner.EditRevision || HasPendingRegeneration())
			throw new InvalidOperationException("Wait for the current evaluation before editing a waypoint.");
		var features = evaluation.EditFeatures;
		int index = features.ToList().FindIndex(f => f.NodeId == node.Id);
		if (index < 0) return;
		var feature = features[index];
		var rule=runner.Rule(node.Id);
		if (rule.LockedLength>0 || !insert && (rule.LockedAxes!=0 || rule.TangentLocked) ||
			!insert && index+1<features.Count && runner.Rule(features[index+1].NodeId).LockedLength>0)
			throw new InvalidOperationException("Unlock the affected waypoint or section before changing its topology.");
		var copy = runner.DeepClone();
		var graph = copy.Graph;
		var left = graph.Nodes.Single(n => n.Id == node.Id);
		RunnerNode right;
		if (insert)
		{
			var span = CubicSpan.From(feature);
			var hit = position ?? viewport.Selection.HitPoint;
			double t = span.NearestParameter(hit);
			var split = span.Split(t);
			right = left;
			left = RunnerGraphBuilder.InsertBefore(graph, right);
			RunnerGraphBuilder.SetSpan(left, feature.EntryFrame, split.Left);
			var prefix = copy.DeepClone();
			var output = prefix.Graph.Nodes.Single(n => n.DefinitionId == RunnerNodes.RunnerOutput);
			if (!prefix.Graph.TryConnect(left.Id, "runner", output.Id, "runner", out _, out string error))
				throw new InvalidOperationException(error);
			var partial = document.EvaluateRunnerAsync(prefix, project.Mates.ToDictionary(m => m.Id),
				project.Parts.ToDictionary(p => p.Id)).GetAwaiter().GetResult();
			RunnerGraphBuilder.RequireValid(partial);
			RunnerGraphBuilder.SetSpan(right, partial.Chain.EndFrame, split.Right);
		}
		else
		{
			if (project.GetEndpointConstraint(runner)?.TerminalBezierNodeId == node.Id)
				throw new InvalidOperationException("This end is attached to a collector. Disconnect it before trimming the runner.");
			var next = index + 1 < features.Count ? features[index + 1] : null;
			right = next == null
				? graph.Nodes.Single(n => n.DefinitionId == RunnerNodes.RunnerOutput)
				: graph.Nodes.Single(n => n.Id == next.NodeId);
			RunnerGraphBuilder.RemoveSection(graph, left, right);
			if (next?.Kind == RunnerFeatureKind.CubicBezier)
			{
				// Bridge the gap while keeping the following endpoint and its tangent.
				RunnerGraphBuilder.SetSpan(right, feature.EntryFrame,
					new(feature.EntryFrame.Origin, feature.Control1, next.Control2, next.ExitFrame.Origin));
			}
		}
		var result = project.EvaluateRunnerAsync(document, copy).GetAwaiter().GetResult();
		// A split or bridge can change the transported normal. Re-encode the
		// remaining spans in the new basis to keep their world positions fixed.
		if (result.Success && right.DefinitionId==RunnerNodes.CubicBezier)
		{
			var retained=result.Chain.Features.First(f=>f.NodeId==right.Id);
			var frame=retained.ExitFrame;
			int first=index+(insert ? 1 : 2);
			for(int i=first;i<features.Count;i++)
			{
				var f=features[i];
				if(f.Kind!=RunnerFeatureKind.CubicBezier)
				{
					var updated=project.EvaluateRunnerAsync(document,copy).GetAwaiter().GetResult();
					RunnerGraphBuilder.RequireValid(updated);
					frame=updated.Chain.Features.First(item=>item.NodeId==f.NodeId).ExitFrame;
					continue;
				}
				var span=CubicSpan.From(f);
				if((frame.Origin-span.A).Length>0.0001)
					throw new InvalidOperationException("The edit would move a downstream waypoint.");
				RunnerGraphBuilder.SetSpan(graph.Nodes.Single(n=>n.Id==f.NodeId),frame,span);
				if(NativeMethods.EvaluateCubic(new(frame),new(span.B),new(span.C),new(span.D),
					f.InputProfile.ApproximateOuterRadiusMillimetres,out var native)!=NativeStatus.Ok)
					throw new InvalidOperationException("Could not verify the downstream section.");
				frame=native.Exit.ToManaged();
			}
			if(first<features.Count)
			{
				result=project.EvaluateRunnerAsync(document,copy).GetAwaiter().GetResult();
				RunnerGraphBuilder.RequireValid(result);
			}
		}
		// Trimming one bad section can leave another editable error farther upstream.
		if (insert || result.EditFeatures is not { Count: > 0 } || project.GetEndpointConstraint(runner) != null)
			RunnerGraphBuilder.RequireValid(result);
		var before = BeginChange(runner);
		runner.Graph = graph;
		if (insert) runner.CurveRules[left.Id] = new(CurveTangentMode.Automatic);
		else runner.CurveRules.Remove(left.Id);
		CommitCurve(runner);
		lastNode = null;
		viewport.CurveHover = null;
		viewport.DeselectHandle();
		if (insert) nodeCanvas.SelectBySource(left.Id, graph);
		else nodeCanvas.ClearSelection();
		EndChange(before);
		RegenerateRunner(runner);
	}
}
