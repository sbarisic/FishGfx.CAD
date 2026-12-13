using System.Numerics;
using FishGfx.Cad;
using FishGfx.Graphics;

namespace FishGfx.ManifoldCad;

internal sealed partial class ManifoldCadApplication
{
	private long extensionRevision;
	private Guid extensionRunner;

	private void UpdateCurveEdit(Vector2 local, Vector2 mouse, bool available, bool click, bool keys, float height)
	{
		viewport.CurveHover = null;
		if (Reviewing) return;
		if (builder.Draft is { } draft)
		{
			if (keys && input.WasKeyPressed(Key.Tab)) draft.Plane = (draft.Plane + 1) % 3;
			if (keys && input.WasKeyPressed(Key.Backspace) && draft.Points.Count > 0)
			{
				draft.Points.RemoveAt(draft.Points.Count - 1);
				ui.SetStatus("Click farther along the path to give the bend more room.");
			}
			if (available)
			{
				builder.PointRunner(viewport, local, input, height);
				if (click && draft.Place()) ui.SetStatus("Click to add another point or press Enter to finish.");
			}
			else draft.Cursor = null;
			draft.Smooth(true);
			if (draft.ExtensionRadii.Count > 0)
			{
				double minimum = draft.ExtensionRadii.Min();
				builder.Warning = minimum <= Math.Max(draft.MinimumBendRadius,draft.Diameter / 2);
				if (builder.Warning)
					builder.Measurement = $"Tight bend   R ~{minimum:F1} mm   Need > {Math.Max(draft.MinimumBendRadius,draft.Diameter / 2):F1} mm";
			}
			if (keys && input.WasKeyPressed(Key.Enter)) FinishExtension();
			return;
		}
		if (viewport.Dragging != null || !available) return;
		if (keys && input.WasKeyPressed(Key.Delete) && !input.IsMouseButtonDown(MouseButton.Left))
		{
			DeleteSelectedSection();
			return;
		}
		if (viewport.PointerBusy) return;
		viewport.CurveHover = viewport.PickCurve(local);
		if (click)
		{
			if (viewport.CurveHover is { } hit) SelectCurveHit(hit, local, mouse);
			else
			{
				lastNode = null;
				nodeCanvas.ClearSelection();
			}
		}
	}

	private bool HasSelectedSection => !Reviewing && builder.Tool == BuildTool.CurveEdit && builder.Draft == null &&
		viewport.Dragging == null && !viewport.TangentSelected &&
		nodeCanvas.SelectedNode?.DefinitionId == RunnerNodes.CubicBezier;

	private void DeleteSelectedSection()
	{
		if (HasSelectedSection) EditWaypoint(nodeCanvas.SelectedNode, false);
		else ui.SetStatus("Select the curve line or its end square to delete a section.");
	}

	private void SelectCurveHit(CadViewport.CurveHit hit, Vector2 local, Vector2 mouse)
	{
		var runner = project.Runners.Single(r => r.Id == hit.Runner);
		if (!evaluations.TryGetValue(hit.Runner, out var current) || current.EditFeatures == null ||
			current.EditRevision != runner.EditRevision || HasPendingRegeneration())
		{
			ui.SetStatus("Wait for the current evaluation before editing a curve.");
			return;
		}
		if (ActiveRunner != runner) SelectRunner(hit.Runner);
		if (hit.Extend)
		{
			if (!current.Success || project.GetEndpointConstraint(runner) != null) return;
			lastNode = null;
			nodeCanvas.ClearSelection();
			if (ui.ModelOpen) ui.ToggleModel();
			ui.Inspect(false);
			var mate = project.Mates.Single(m => m.Id == runner.StartMateId);
			var part = project.Parts.Single(p => p.Id == mate.PartId);
			extensionRunner = runner.Id;
			extensionRevision = runner.EditRevision;
			builder.Draft = new RunnerDraft(mate, part)
			{
				MinimumBendRadius = project.CurveSettings.MinimumRadius,
				ExtensionFrame = current.Chain.EndFrame,
				Diameter = 2 * current.Chain.ActiveProfile.ApproximateOuterRadiusMillimetres,
			};
			builder.BeginPlacement(local);
			ui.SetStatus("Click to add points. Enter finishes the extension. Esc discards it.");
			return;
		}
		if (nodeCanvas.SelectedNode?.Id != hit.Node) nodeCanvas.SelectBySource(hit.Node, ActiveGraph);
		if (!ui.InspectorOpen && !ui.ReferenceOpen) ui.Inspect(true);
		if (hit.Handle is { } kind)
		{
			lastNode = null;
			viewport.BeginCurveDrag(local, kind);
			return;
		}
		viewport.DeselectHandle();
		double now = timer.Elapsed.TotalSeconds;
		if (lastNode == hit.Node && now - lastClick < 0.38 && Vector2.Distance(mouse, lastClickMouse) < 6)
		{
			lastNode = null;
			EditWaypoint(nodeCanvas.SelectedNode, true, hit.Position);
			return;
		}
		if (input.WasMouseButtonPressed(MouseButton.Left)) viewport.StartPull(local,hit.Position);
		lastNode = hit.Node;
		lastClick = now;
		lastClickMouse = mouse;
	}

	private void CancelExtension()
	{
		builder.Reset();
		viewport.CurveHover = null;
		ui.SetStatus("Extension cancelled. Click + to extend a free end.");
	}

	private void FinishExtension()
	{
		var runner = ActiveRunner;
		if (runner == null || runner.Id != extensionRunner || runner.EditRevision != extensionRevision ||
			HasPendingRegeneration())
			throw new InvalidOperationException("The runner changed. Cancel and select the free end again.");
		var copy = RunnerGraphBuilder.ExtendAsync(document, project, runner, builder.Draft).GetAwaiter().GetResult();
		var before = BeginChange(runner);
		foreach (var added in copy.Graph.Nodes.Where(n => n.DefinitionId == RunnerNodes.CubicBezier &&
			runner.Graph.Nodes.All(old => old.Id != n.Id))) runner.CurveRules[added.Id] = new(CurveTangentMode.Automatic);
		runner.Graph = copy.Graph;
		CommitCurve(runner);
		builder.Reset();
		var output = ActiveGraph.Nodes.Single(n => n.DefinitionId == RunnerNodes.RunnerOutput);
		nodeCanvas.SelectBySource(ActiveGraph.Connections.Single(c => c.InputNodeId == output.Id).OutputNodeId, ActiveGraph);
		EndChange(before);
		RegenerateRunner(runner);
	}
}
