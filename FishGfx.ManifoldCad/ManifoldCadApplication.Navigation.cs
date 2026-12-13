using System.Numerics;
using FishGfx.Graphics;
using FishGfx.Cad;

namespace FishGfx.ManifoldCad;

internal sealed partial class ManifoldCadApplication
{
	private static readonly string[] curveMenu = ["Insert waypoint","Delete section","Straighten section","Auto smooth","Fix bend",
		"Fit circular bend","Reverse adjustment","Lock position","Lock tangent","Lock length","Show curvature","Isolate runner","Frame selection","Auto Route Runners"];
	private Vector2? contextStart;
	private CadViewport.CurveHit contextHit;
	private Vector2 contextPosition;
	private Vector2 CubeCenter => new(window.Width - (ui.InspectorOpen || ui.ReferenceOpen ? CadLayout.RightWidth : 0) - 78, window.Height - 134);
	private static readonly Vector3[] normals = [Vector3.UnitY, -Vector3.UnitY, Vector3.UnitZ, -Vector3.UnitZ, -Vector3.UnitX, Vector3.UnitX];
	private readonly Vector2[] cubePoints = new Vector2[8];

	private bool HandleViewCube(Vector2 mouse)
	{
		if (builder.Draft != null || viewport.EditingScan || menu != null ||
			ui.Modal || ui.Covers(mouse) || viewport.Dragging != null || Reviewing) return false;
		if (Vector2.DistanceSquared(mouse, CubeCenter) < 48 * 48)
		{
			if (input.WasMouseButtonPressed(MouseButton.Left))
			{
				int nearest = 6;
				float best = 10000;
				for (int i = 0; i < normals.Length; i++)
				{
					if (viewport.Facing(normals[i]) < 0.01f) continue;
					float d = Vector2.DistanceSquared(mouse, CubeCenter + viewport.CubeProject(normals[i]) * 24);
					if (d < best) { best = d; nearest = i; }
				}
				viewport.SetView((CadStandardView)nearest);
			}
			return true;
		}
		return false;
	}

	// A possible context click can pause orbit, but must never capture the
	// whole gesture as a HUD press. Once the pointer travels, only orbit owns it.
	private bool HandleCurveContext(CadRect bounds, Vector2 mouse, RightButton right, bool available)
	{
		if (!available || builder.Tool != BuildTool.CurveEdit || builder.Draft != null || viewport.EditingScan ||
			viewport.Dragging != null || Reviewing || (!right.Down && !right.Released))
		{
			contextStart = null;
			return false;
		}
		if (right.Pressed) contextStart = mouse;
		if (contextStart is not { } start) return false;
		if (Vector2.DistanceSquared(mouse, start) >= 9) { contextStart = null; return false; }
		if (!right.Released) return true;
		contextStart = null;
		if (viewport.PickCurve(mouse - bounds.Minimum) is not { Extend: false } hit || HasPendingRegeneration()) return false;
		if (hit.Runner != ActiveRunner?.Id) SelectRunner(hit.Runner);
		nodeCanvas.SelectBySource(hit.Node, ActiveGraph);
		viewport.DeselectHandle();
		contextHit = hit;
		contextPosition = new(Math.Clamp(mouse.X, 0, Math.Max(0, window.Width - 217)), Math.Clamp(mouse.Y, 450, Math.Max(450, window.Height - 48)));
		menu = "Curve";
		return true;
	}

	private void DrawCube(RenderPass pass)
	{
		var center = CubeCenter;
		for (int i = 0; i < 8; i++)
			cubePoints[i] = center + viewport.CubeProject(new((i & 1) == 0 ? -1 : 1, (i & 2) == 0 ? -1 : 1, (i & 4) == 0 ? -1 : 1)) * 24;
		for (int i = 0; i < 8; i++)
			for (int j = 1; j <= 4; j *= 2)
			{
				if ((i & j) != 0) continue;
				var c = j == 1 ? new Color(245, 103, 90) : j == 2 ? new Color(96, 210, 131) : new Color(90, 165, 245);
				pass.DrawLine(new Vertex2(cubePoints[i], c), new Vertex2(cubePoints[i + j], c), 1.6f);
			}
		for (int i = 0; i < 6; i++)
		{
			if (viewport.Facing(normals[i]) < 0.15f) continue;
			var p = center + viewport.CubeProject(normals[i]) * 24;
			string name = ((CadStandardView)i).ToString();
			pass.FillRectangle(p.X - name.Length * 3.3f - 2, p.Y - 8, name.Length * 6.6f + 4, 16, Ink);
			pass.DrawText(font, p - new Vector2(name.Length * 3.3f, 6), name, TextColor, 11);
		}
	}

	private void ContextAction(string action)
	{
		switch (action)
		{
			case "Auto Route Runners":
				BeginRouting(project.CollectorSystems.FirstOrDefault(c => c.Inlets.Any(i => i.Binding.RunnerId == ActiveRunner.Id))
					?? throw new InvalidOperationException("This runner has no collector.")); break;
			case "Insert waypoint": EditWaypoint(nodeCanvas.SelectedNode, true, contextHit.Position); break;
			case "Delete section": DeleteSelectedSection(); break;
			case "Frame selection":
				var span = Session().Feature;
				viewport.FrameCurve(CubicSpan.From(span).At(0.5), span.LengthMillimetres); break;
			case "Show curvature": viewport.Curvature = true; ui.CurvePage = 1; ui.Inspect(true); break;
			case "Isolate runner": viewport.Isolated = viewport.Isolated == ActiveRunner.Id ? null : ActiveRunner.Id; break;
			case "Fit circular bend": FitCircularBend(); break;
			case "Straighten section":
			case "Reverse adjustment":
				var s = Session();
				var a = s.Initial[s.Index];
				var line = a.D - a.A;
				if (!s.Free(s.Index) || s.Rule(s.Index).TangentLocked ||
					s.Cubic(s.Index - 1) && s.Rule(s.Index - 1).TangentLocked)
					throw new InvalidOperationException("This tangent is constrained.");
				var c = a.D - line / 3;
				if (action == "Straighten section")
				{
					if ((line.Normalized() - s.Feature.EntryFrame.Tangent).Length > 1e-6)
						throw new InvalidOperationException("Align the endpoint with the incoming tangent first.");
					s.Move(s.Current, s.Index, RunnerPathPointKind.Control1, a.A + line / 3);
				}
				else c = c * 2 - a.C;
				if (s.Move(s.Current, s.Index, RunnerPathPointKind.Control2, c)) CommitSession(s);
				break;
			default: CurveAction(action); break;
		}
	}

	private void FitCircularBend()
	{
		var s = Session();
		int i = s.Index;
		var f = s.Feature;
		var frame = f.EntryFrame;
		var chord = f.ExitFrame.Origin - frame.Origin;
		var radial = chord - frame.Tangent * CadPoint3.Dot(chord, frame.Tangent);
		if (!s.Free(i) || radial.Length < 1e-7 || s.Rule(i).TangentLocked || s.Rule(i).LockedLength > 0)
			throw new InvalidOperationException("A circular bend needs an unlocked, non-collinear section.");
		double radius = chord.LengthSquared / (2 * radial.Length);
		double angle = 2 * Math.Atan2(radial.Length, CadPoint3.Dot(chord, frame.Tangent));
		double roll = Math.Atan2(CadPoint3.Dot(radial, frame.Binormal), CadPoint3.Dot(radial, frame.Normal));
		if (radius <= s.Required(i) || (frame.Tangent * Math.Cos(angle) + radial.Normalized() * Math.Sin(angle) - f.ExitFrame.Tangent).Length > 1e-6)
			throw new InvalidOperationException("No circular bend matches these endpoints, tangents and radius.");
		var copy = ActiveRunner.DeepClone();
		var node = copy.Graph.Nodes.Single(n => n.Id == NodeId);
		node.DefinitionId = RunnerNodes.Bend;
		static string Number(double d) => d.ToString("R", System.Globalization.CultureInfo.InvariantCulture);
		node.ReplaceProperties(new Dictionary<string, string> { { "radius", Number(radius) }, { "angle", Number(angle * 180 / Math.PI) }, { "rotation", Number(roll * 180 / Math.PI) } });
		copy.CurveRules.Remove(node.Id);
		var result = project.EvaluateRunnerAsync(document, copy).GetAwaiter().GetResult();
		RunnerGraphBuilder.RequireValid(result);
		for (int j = i; j < s.Features.Length; j++)
			if ((s.Features[j].ExitFrame.Origin - result.Chain.Features[j].ExitFrame.Origin).Length > 1e-4 ||
				(s.Features[j].ExitFrame.Tangent - result.Chain.Features[j].ExitFrame.Tangent).Length > 1e-6)
				throw new InvalidOperationException("The bend would move another endpoint or tangent.");
		var before = BeginChange(ActiveRunner);
		ActiveRunner.Graph = copy.Graph;
		ActiveRunner.CurveRules = copy.CurveRules;
		CommitCurve(ActiveRunner);
		nodeCanvas.ClearSelection();
		EndChange(before);
		RegenerateRunner(ActiveRunner);
	}
}
