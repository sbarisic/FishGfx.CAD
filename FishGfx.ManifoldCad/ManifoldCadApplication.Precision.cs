using System.Numerics;
using FishGfx.Cad;
using FishGfx.Graphics;
using static FishGfx.Cad.RunnerPathPointKind;

namespace FishGfx.ManifoldCad;

internal sealed partial class ManifoldCadApplication
{
	private readonly CurveEditHistory curveHistory = new();
	private CurveEditSession curveSession;
	private BezierDraftState curveDrag;
	private int curveAxes = 7, gridIndex = 2;
	private bool relative, keepValid = true;
	private readonly double[] steps = [0.1, 0.5, 1, 5, 10];
	private double Step => steps[gridIndex];
	private bool Shift => input.IsKeyDown(Key.LeftShift) || input.IsKeyDown(Key.RightShift);
	private bool Ctrl => input.IsKeyDown(Key.LeftControl) || input.IsKeyDown(Key.RightControl);
	private bool FreeEdit => !keepValid || input.IsKeyDown(Key.LeftAlt) || input.IsKeyDown(Key.RightAlt);
	private RunnerPathPointKind SelectedKind => viewport.SelectedHandle ?? End;
	private Guid NodeId => nodeCanvas.SelectedNode?.Id ?? Guid.Empty;

	private CurveEditHistory.State Capture(IEnumerable<CadRunner> runners) =>
		new(runners.Select(CurveEditHistory.Snapshot.Capture).ToArray(), ActiveRunner?.Id ?? Guid.Empty, NodeId, viewport.SelectedHandle);

	private CurveEditHistory.State BeginChange(params CadRunner[] runners)
	{
		curveHistory.Check(project);
		foreach (var runner in runners)
			if (evaluations.GetValueOrDefault(runner.Id) is { Success: true } valid && valid.EditRevision == runner.EditRevision)
				curveHistory.Valid[runner.Id] = CurveEditHistory.Snapshot.Capture(runner);
		return Capture(runners);
	}

	private void EndChange(CurveEditHistory.State before, string group = null)
	{
		curveHistory.Record(before, Capture(before.Items.Select(item => project.Runners.Single(r => r.Id == item.Id))), group);
		curveHistory.Mark(project);
	}

	private void CommitCurve(CadRunner runner)
	{
		if (project.GetEndpointConstraint(runner).HasValue) runner.CommitEdit();
		CommitRunnerOrSystemEdit(runner);
	}

	private void HistoryStep(bool redo)
	{
		if (viewport.Dragging != null) return;
		if ((rebuildProgress != null || Finishing) && DeferInteraction(redo ? "Redo" : "Undo", () => HistoryStep(redo))) return;
		WaitForRegeneration();
		curveHistory.Check(project);
		var state = curveHistory.Step(redo);
		if (state == null) { ui.SetStatus("No more curve edits."); return; }
		if (state.Turbo is {} edit)
		{
			if(project.View.Turbos.TryGetValue(edit.Id,out var current))
				project.View.Turbos[edit.Id]=current with { InletDegrees=edit.Inlet, CompressorDegrees=edit.Compressor };
			return;
		}
		if (state.Fillets is bool enabled)
		{
			SetFillets(enabled, false);
			return;
		}
		if (state.Route != null)
		{
			try { PublishRoutes(state.Route); }
			catch { curveHistory.Step(!redo); throw; }
			curveHistory.Mark(project);
			ui.SetStatus(redo ? "Redid routing." : "Undid routing.");
			return;
		}
		var affected = new List<CadRunner>();
		foreach (var item in state.Items)
		{
			var runner = project.Runners.Single(r => r.Id == item.Id);
			bool geometry = RunnerGraphJson.Serialize(runner.Graph) != RunnerGraphJson.Serialize(item.Graph);
			item.Apply(runner);
			if (geometry) { CommitCurve(runner); affected.Add(runner); }
		}
		curveHistory.Mark(project);
		RegenerateChanged(affected);
		if (state.Runner != Guid.Empty) SelectRunner(state.Runner);
		if (state.Node is Guid id && ActiveGraph.Nodes.Any(n => n.Id == id)) nodeCanvas.SelectBySource(id, ActiveGraph);
		viewport.SelectedHandle = state.Handle;
		RefreshUi();
		ui.SetStatus(redo ? "Redid curve edit." : "Undid curve edit.");
	}

	private void RegenerateChanged(IEnumerable<CadRunner> changed)
	{
		foreach (var runner in changed.DistinctBy(r => project.GetEndpointConstraint(r)?.CollectorSystemId ?? r.Id))
			RegenerateRunner(runner);
	}

	private CurveEditSession Session()
	{
		var r = ActiveRunner;
		if (r == null || !evaluations.TryGetValue(r.Id, out var result) || result.EditRevision != r.EditRevision ||
			result.EditFeatures == null || result.GenerationStamp != (project.CollectorSystems.FirstOrDefault(c =>
				c.Inlets.Any(i => i.Binding?.RunnerId == r.Id))?.GenerationStamp ??
				new CadGenerationStamp(CadGenerationOwnerKind.Runner, r.Id, r.EditRevision)))
			throw new InvalidOperationException("Wait for the runner evaluation.");
		return new(r, result, NodeId, project.GetEndpointConstraint(r)?.TerminalBezierNodeId, project.CurveSettings, projectEpoch);
	}

	private CadFrame Axes(RunnerFeature feature) => viewport.LocalAxes ? feature.EntryFrame : CurveEditSession.World;

	private bool MoveCurve(BezierDraftState draft, RunnerPathPointKind kind, CadPoint3 requested)
	{
		if (!ReferenceEquals(draft, curveDrag))
		{
			curveSession = Session();
			curveDrag = draft;
		}
		var s = curveSession;
		var start = CurveEditSession.Point(s.Initial[s.Index], kind);
		if (viewport.PullParameter is double pull) start = s.Initial[s.Index].At(pull);
		if (Shift && curveAxes is 1 or 2 or 4 or 7) requested = CadPoint3.Lerp(start, requested, 0.1);
		CadPoint3? snap = null;
		if (Ctrl)
		{
			var bounds = CadLayout.Viewport(window.Width, window.Height, builder.GraphOpen);
			if (viewport.Quad) bounds = CadViewport.PanelRect(bounds, viewport.Pane);
			snap = viewport.SnapToGeometry(requested, s.Original.Id, bounds);
			ui.SetStatus(snap.HasValue ? viewport.Snap.Label : $"Grid {Step} mm");
		}
		else { viewport.Snap.Clear(); viewport.SnapGuide = null; }
		requested = CurveConstraintSolver.Constrain(start, snap ?? requested, Axes(s.Feature), curveAxes,
			kind == End ? s.Rule(s.Index).LockedAxes : 0, Ctrl && !snap.HasValue ? Step : 0);
		var spans = (CubicSpan[])s.Initial.Clone();
		if (viewport.PullParameter is double t)
		{
			// Least squares on the allowed handle directions with fixed endpoints.
			var span = spans[s.Index];
			double b = 3 * t * (1 - t) * (1 - t), c = 3 * t * t * (1 - t);
			var d = requested - start;
			var v = s.Feature.EntryFrame.Tangent;
			bool canB = !s.Cubic(s.Index - 1) || !s.Rule(s.Index - 1).TangentLocked;
			bool canC = s.Free(s.Index) && !s.Rule(s.Index).TangentLocked;
			double q = canB ? CadPoint3.Dot(d, v) * b / (b * b + (canC ? c * c : 0) + 1e-6) : 0;
			if (canB) s.Move(spans, s.Index, Control1, span.B + v * q);
			if (canC) s.Move(spans, s.Index, Control2, span.C + (d - v * (b * q)) * (c / (c * c + 1e-6)));
		}
		else if (!s.Move(spans, s.Index, kind, requested)) return false;
		if (spans.SequenceEqual(s.Current)) { s.Ghost = null; return false; }
		var changed = s.Propose(spans, requested, FreeEdit);
		if (s.Ghost.HasValue)
			ui.SetStatus(s.LengthLimit ? "Section length locked. Unlock it in Analysis to change the length." :
				$"Section {s.Limiting + 1} limit. " + CurveAnalysis.Explain(spans[s.Limiting], s.Required(s.Limiting)) + " Alt allows drafting.");
		if (!changed) return false;
		draft.Preview(s.Current[s.Index]);
		draft.IsInvalid = Enumerable.Range(0, s.Current.Length).Any(j => s.Cubic(j) && s.Initial[j] != s.Current[j] &&
			CurveAnalysis.Measure(s.Current[j]).Radius <= s.Required(j));
		return true;
	}

	private void CommitSession(CurveEditSession s, string group = null)
	{
		var runner = ActiveRunner;
		if (s.Epoch != projectEpoch || runner?.Id != s.Original.Id || runner.EditRevision != s.Original.EditRevision ||
			NodeId != s.Feature.NodeId || project.CurveSettings != s.Settings ||
			(project.CollectorSystems.FirstOrDefault(c => c.Id == s.Stamp.OwnerId)?.GenerationStamp ??
				new CadGenerationStamp(CadGenerationOwnerKind.Runner, runner.Id, runner.EditRevision)) != s.Stamp)
			throw new InvalidOperationException("Curve selection changed. Edit discarded.");
		s.Bypass = FreeEdit;
		if (!s.FinalizeCandidate()) ui.SetStatus("The bend could not be certified. Restored the last valid position.", true);
		if (s.Current.SequenceEqual(s.Initial)) { RestoreCommittedBezierDraft(); return; }
		if (!s.LockedLengthsMatch(s.Current)) throw new InvalidOperationException("Section length is locked.");
		var copy = s.Encode(document, project, s.Current, out var result);
		if (!s.Bypass && s.WasValid && !result.Success)
		{
			RestoreCommittedBezierDraft();
			RunnerGraphBuilder.RequireValid(result);
		}
		var before = BeginChange(runner);
		runner.Graph = copy.Graph;
		runner.CurveRules = copy.CurveRules;
		CommitCurve(runner);
		nodeCanvas.SelectBySource(s.Feature.NodeId, runner.Graph);
		EndChange(before, group);
		RegenerateRunner(runner);
	}

	private void MoveNumeric(CadPoint3 point, string group = null)
	{
		var s = Session();
		if (!s.Move(s.Current, s.Index, SelectedKind, point)) throw new InvalidOperationException("This handle is constrained.");
		CommitSession(s, group);
	}

	private void SetCurveNumber(int index, double value)
	{
		if (ui.CurvePage != 0)
		{
			var options = project.CurveSettings;
			if (value < 0) throw new FormatException("Enter a nonnegative dimension.");
			if (ui.CurvePage == 1 && index == 3) { viewport.Offset = value; return; }
			project.CurveSettings = (ui.CurvePage, index) switch
			{
				(1, 0) => options with { MinimumRadius = value },
				(1, 1) => options with { Clearance = value },
				(2, 0) => options with { TargetLength = value },
				(2, 1) => options with { Tolerance = value },
				(_, 2) => options with { MaximumMove = value },
				_ => options
			};
			return;
		}
		var s = Session();
		var span = s.Initial[s.Index];
		var frame = Axes(s.Feature);
		if (index < 3)
		{
			var p = frame.InverseTransformPoint(CurveEditSession.Point(span, SelectedKind));
			var next = index switch { 0 => p with { X = value }, 1 => p with { Y = value }, _ => p with { Z = value } };
			var current = CurveEditSession.Point(span, SelectedKind);
			var target = frame.TransformLocalPoint(relative ? p + CurveConstraintSolver.Mask(next, 1 << index) : next);
			if (SelectedKind == End && CurveConstraintSolver.Mask(target - current, s.Rule(s.Index).LockedAxes).Length > 1e-8)
				throw new InvalidOperationException("This move crosses a locked world coordinate.");
			MoveNumeric(target);
			return;
		}
		bool incoming = SelectedKind == Control1;
		var vector = incoming ? span.B - span.A : span.D - span.C;
		var t = frame.InverseTransformPoint(frame.Origin + vector);
		double length = index == 3 ? value : t.Length;
		if (length < 0.001) throw new FormatException("Handle length must be positive.");
		double az = index == 4 ? value * Math.PI / 180 : Math.Atan2(t.Y, t.X);
		double el = index == 5 ? value * Math.PI / 180 : Math.Atan2(t.Z, Math.Sqrt(t.X * t.X + t.Y * t.Y));
		var d = frame.TransformLocalDirection(new(Math.Cos(az) * Math.Cos(el), Math.Sin(az) * Math.Cos(el), Math.Sin(el))) * length;
		if (!s.Move(s.Current, s.Index, incoming ? Control1 : Control2, incoming ? span.A + d : span.D - d))
			throw new InvalidOperationException("This tangent is locked.");
		CommitSession(s);
	}

	private void CheckInterference()
	{
		EnsureExactSnapshotCurrent();
		var runner = ActiveRunner;
		var targets = project.Runners.Where(r => r != runner).Select(r => (r.Id, r.Name))
			.Concat(project.Parts.Select(p => (p.Id, p.Name)))
			.Concat(project.CollectorSystems.Select(c => (c.Id, c.Name)));
		var collisions = new List<string>();
		bool rebuilt = false;
		foreach (var other in targets)
		{
			double volume;
			double Common() => document.CommonVolumeAsync(runner.Id, other.Id, CancellationToken.None).GetAwaiter().GetResult();
			try { volume = Common(); }
			catch (CadKernelException error) when (!rebuilt && error.Message.Contains("Separate solid unavailable"))
			{
				// Archives can contain the final assembly without the intermediate wall.
				rebuilt = true;
				RequestExactRebuild();
				EnsureExactSnapshotCurrent();
				volume = Common();
			}
			if (volume > 1e-6) collisions.Add($"{other.Name} ({volume:F4} mm³)");
		}
		ui.SetStatus(collisions.Count == 0 ? "No positive solid overlap with the selected runner." :
			"Overlaps " + string.Join(", ", collisions), collisions.Count > 0);
	}

	private void CurveAction(string action)
	{
		if (action == "Apply") { AcceptProposal(); return; }
		if (action == "Discard") { CancelProposal(); return; }
		if (action == "Cancel search") { CancelProposal(); ui.SetStatus("Search cancelled."); return; }
		if (Reviewing) return;
		if (action.StartsWith("Mode ") || action is "Auto smooth" or "Fix bend" or "Relax section" or "Relax runner" or "Restore valid")
		{
			RepairCurve(action);
			return;
		}
		switch (action)
		{
			case "Curvature on": case "Curvature off": viewport.Curvature = !viewport.Curvature; return;
			case "Comb on": case "Comb off": viewport.Comb = !viewport.Comb; return;
			case "Show location":
				var active = Session();
				viewport.FrameCurve(CurveAnalysis.Measure(active.Initial[active.Index]).Position, active.Required(active.Index) * 2);
				return;
			case "Transparent":
			case "Solid":
			case "Centerlines":
				viewport.Pipes = (PipeDisplay)(((int)viewport.Pipes + 1) % 3); return;
			case "Match longest": project.CurveSettings = project.CurveSettings with { TargetLength = LongestValid() }; return;
			case "Optimize runner": case "Optimize all": StartOptimization(action == "Optimize all"); return;
			case "Exact check": CheckInterference(); return;
			case "Point": ui.CurvePage = 0; return;
			case "Analysis": ui.CurvePage = 1; return;
			case "Lengths": ui.CurvePage = 2; return;
			case "World": case "Local": viewport.LocalAxes = !viewport.LocalAxes; return;
			case "Absolute": case "Relative": relative = !relative; return;
			case "Undo": HistoryStep(false); return;
			case "Redo": HistoryStep(true); return;
		}
		if (action.StartsWith("Snap ")) { gridIndex = (gridIndex + 1) % steps.Length; return; }
		if (action.StartsWith("Valid ")) { keepValid = !keepValid; return; }
		var s = Session();
		var rule = s.Rule(s.Index);
		var updated = action switch
		{
			"Lock X" or "Free X" => rule with { LockedAxes = rule.LockedAxes ^ 1 },
			"Lock Y" or "Free Y" => rule with { LockedAxes = rule.LockedAxes ^ 2 },
			"Lock Z" or "Free Z" => rule with { LockedAxes = rule.LockedAxes ^ 4 },
			"Lock position" or "Free position" => rule with { LockedAxes = rule.LockedAxes == 7 ? 0 : 7 },
			"Lock tangent" or "Free tangent" => rule with { TangentLocked = !rule.TangentLocked },
			"Lock length" or "Free length" => rule with { LockedLength = rule.LockedLength > 0 ? 0 : RunnerLength.ArcLength(s.Initial[s.Index]) },
			_ => null
		};
		if (updated != null)
		{
			var before = BeginChange(ActiveRunner);
			ActiveRunner.CurveRules[NodeId] = updated;
			EndChange(before);
		}
	}

	private double nextNudge;
	private long nudgeSequence;
	private void UpdatePrecision(Vector2 mouse)
	{
		if (optimization != null)
		{
			ui.CurveInspector("MATCHING LENGTHS", [], [], -1, ["Cancel search"], ["Searching for a valid fit..."]);
			return;
		}
		if (proposal != null)
		{
			ui.CurveInspector("PREVIEW", [], [], -1, ["Apply", "Discard"], proposal.Summary);
			return;
		}
		if (!ui.Typing)
		{
			if (Ctrl && (input.WasKeyPressed(Key.Z) || input.WasKeyPressed(Key.Y)))
			{
				HistoryStep(input.WasKeyPressed(Key.Y));
				return;
			}
			int axis = input.WasKeyPressed(Key.X) ? 1 : input.WasKeyPressed(Key.Y) ? 2 : input.WasKeyPressed(Key.Z) ? 4 : 0;
			if (axis != 0)
			{
				int mask = Shift ? 7 - axis : axis;
				curveAxes = curveAxes == mask ? 7 : mask;
				ui.SetStatus("Move along " + new[] { "", "X", "Y", "XY", "Z", "XZ", "YZ", "XYZ" }[curveAxes]);
			}
		}
		var runner = ActiveRunner;
		var f = runner == null ? null : evaluations.GetValueOrDefault(runner.Id)?.EditFeatures?.FirstOrDefault(f => f.NodeId == NodeId);
		if (f?.Kind != RunnerFeatureKind.CubicBezier)
		{
			if (ui.PrecisionOpen) ui.CurveInspector("Select a smooth section", [], [], -1, ["Undo", "Redo"], []);
			return;
		}
		var span = viewport.Dragging is { } drag ? new CubicSpan(drag.Start, drag.Control1, drag.Control2, drag.End) : CubicSpan.From(f);
		var point = CurveEditSession.Point(span, SelectedKind);
		if (!ui.Typing && viewport.Dragging == null)
		{
			if (input.WasKeyPressed(Key.F))
				viewport.FrameCurve(viewport.SelectedHandle.HasValue ? point : span.At(0.5), (span.D - span.A).Length);
			int x = (input.IsKeyDown(Key.Right) ? 1 : 0) - (input.IsKeyDown(Key.Left) ? 1 : 0);
			int y = (input.IsKeyDown(Key.Up) ? 1 : 0) - (input.IsKeyDown(Key.Down) ? 1 : 0);
			if ((x | y) == 0) nextNudge = 0;
			else if (timer.Elapsed.TotalSeconds >= nextNudge && !HasPendingRegeneration())
			{
				if (nextNudge == 0) nudgeSequence++;
				nextNudge = timer.Elapsed.TotalSeconds + (nextNudge == 0 ? 0.35 : 0.065);
				var frame = Axes(f);
				var dir = curveAxes is 1 or 2 or 4 ? frame.TransformLocalDirection(CurveConstraintSolver.Mask(new(x + y, x + y, x + y), curveAxes))
					: viewport.ViewDelta(x, y);
				MoveNumeric(CurveConstraintSolver.Constrain(point, point + dir * Step * (Shift ? 0.1 : 1), frame, curveAxes, 0), $"{NodeId}:{SelectedKind}:{nudgeSequence}");
			}
		}
		if (ui.PrecisionOpen) ShowPrecision(runner, f, span, point);
	}

	private void ShowPrecision(CadRunner runner, RunnerFeature f, CubicSpan span, CadPoint3 point)
	{
		var frame = Axes(f);
		var p = relative ? default : frame.InverseTransformPoint(point);
		var rule = runner.Rule(f.NodeId);
		var settings = project.CurveSettings;
		bool first = SelectedKind == Control1;
		var v = frame.InverseTransformPoint(frame.Origin + (first ? span.B - span.A : span.D - span.C));
		bool bound = FindBoundInlet(runner.Id, f.NodeId) != null && !first;
		int section = evaluations[runner.Id].EditFeatures.TakeWhile(v => v.NodeId != f.NodeId).Count() + 1;
		string title = $"{runner.Name}  /  Section {section}  /  {SelectedKind}";
		double radius = CurveAnalysis.Measure(span).Radius;
		double required = Math.Max(settings.MinimumRadius, f.InputProfile.ApproximateOuterRadiusMillimetres);
		string[] notes = [$"Min R {radius:F2}   Need > {required:F2} mm",$"Margin {radius-required:F2} mm",
			$"Section {RunnerLength.ArcLength(span):F2} mm",$"Runner {CurrentLength(runner).Millimetres:F2} mm"];
		if ((span.B - span.A).Length < 0.001 || (span.D - span.C).Length < 0.001) notes[1] = "Collapsed handle. Increase length.";
		else if (radius <= required) notes[1] = $"Bend too tight by {required - radius:F2} mm";
		else if (CadPoint3.Dot((span.B - span.A).Normalized(), (span.D - span.C).Normalized()) < -0.99999)
			notes[1] = "Opposing tangents. Check direction.";
		else if (!evaluations[runner.Id].Success && viewport.Dragging == null)
			notes[1] = evaluations[runner.Id].Diagnostics.Any(d => d.NodeId == f.NodeId) ? "Bend unverified. Try Fix bend." : "Check other sections and constraints.";
		if (ui.CurvePage != 0 && double.IsFinite(viewport.Gap.Gap))
			notes[3] = $"{viewport.Gap.Object} gap ~{viewport.Gap.Gap:F2} / {settings.Clearance:F1} mm";
		if (ui.CurvePage == 1)
			ui.CurveInspector("BEND ANALYSIS", ["Min R (0 auto)", "Clearance", "Max move", "Snap offset"],
				[settings.MinimumRadius, settings.Clearance, settings.MaximumMove, viewport.Offset], -1, [$"Valid {(keepValid?"on":"off")}", "Show location",
				viewport.Curvature?"Curvature on":"Curvature off", viewport.Comb?"Comb on":"Comb off",
				"Fix bend","Auto smooth","Relax section","Relax runner","Restore valid",rule.LockedLength>0?"Free length":"Lock length"], notes);
		else if (ui.CurvePage == 2)
			ui.CurveInspector("RUNNER LENGTHS", ["Target mm", "Tolerance", "Max move"],
				[settings.TargetLength, settings.Tolerance, settings.MaximumMove], -1, ["Match longest", "Optimize runner", "Optimize all", "Exact check", viewport.Pipes.ToString(), "Undo"], notes);
		else ui.CurveInspector(title, [viewport.LocalAxes?"T mm":"X mm",viewport.LocalAxes?"U mm":"Y mm",viewport.LocalAxes?"V mm":"Z mm",
			"Handle mm","Azimuth deg","Elev. deg"], [p.X,p.Y,p.Z,v.Length,Math.Atan2(v.Y,v.X)*180/Math.PI,
			Math.Atan2(v.Z,Math.Sqrt(v.X*v.X+v.Y*v.Y))*180/Math.PI], SelectedKind == End && !bound ? rule.LockedAxes : -1,
			[viewport.LocalAxes?"Local":"World",relative?"Relative":"Absolute",$"Snap {Step} mm",$"Valid {(keepValid?"on":"off")}",
			rule.LockedAxes==7?"Free position":"Lock position",rule.TangentLocked?"Free tangent":"Lock tangent",
			$"Mode {rule.Mode}","Fix bend","Undo","Redo"], notes, bound ? 63 : first ? 55 : (SelectedKind == End && !viewport.LocalAxes ? rule.LockedAxes : 0) | (rule.TangentLocked ? (SelectedKind == End ? 56 : 63) : 0));
	}
}
