using System.Numerics;
using FishGfx.Cad;
using FishGfx.Game;
using FishGfx.Graphics;

namespace FishGfx.ManifoldCad;

internal enum BuildTool { Select, Runner, Collector, Move, CurveEdit }

internal sealed class ConstructionController
{
	internal BuildTool Tool;
	internal RunnerDraft Draft;
	internal CadViewport.Port Hover;
	internal bool AllPorts, GraphOpen, ModelOpen;
	internal readonly Dictionary<Guid, CadPoint3> Ends = new();
	internal readonly List<Guid> Selected = new();
	internal CollectorSystemTransaction Transaction;
	internal CadCollectorSystem Collector;
	internal TurboOverlayState CollectorTurbo;
	internal CollectorLayoutPreset Layout = CollectorLayoutPreset.Radial;
	internal string Measurement;
	internal bool Warning;
	internal bool InvalidConnection { get; private set; }
	private Vector2 lastMouse;
	private bool adjusting;
	private double elevation;
	private CadPoint3 held;
	private int plane;
	private CadPoint3 anchor;
	private double axial;
	internal AutoRouteSession Routing;
	internal bool Active => Routing != null || Draft != null || Selected.Count != 0;

	internal void Reset()
	{
		Routing?.Invalidate();
		Routing = null;
		Draft = null;
		Hover = null;
		Ends.Clear();
		Selected.Clear();
		Collector = null;
		CollectorTurbo=null;
		Transaction = null;
		Measurement = null;
		Warning = adjusting = false;
		elevation = axial = 0;
		anchor = default;
	}

	internal void BeginPlacement(Vector2 mouse)
	{
		lastMouse = mouse;
		elevation = axial = 0;
		adjusting = false;
	}

	internal CadPoint3? PlaceOnPlane(PickingRay ray, Vector2 mouse, CadPoint3 origin,
		int planeIndex, bool shift, float unitsPerPixel)
	{
		var n = planeIndex switch { 0 => new CadPoint3(0,0,1), 1 => new(0,1,0), _ => new(1,0,0) };
		if (anchor != origin || planeIndex != plane)
		{
			anchor = origin;
			plane = planeIndex;
			elevation = 0;
			adjusting = false;
			held = origin;
		}
		if (shift)
		{
			if (!adjusting) adjusting = true;
			elevation += (mouse.Y - lastMouse.Y) * unitsPerPixel;
			lastMouse = mouse;
			return held + n * elevation;
		}
		lastMouse = mouse;
		adjusting = false;
		var dir = CadPoint3.FromVector3(ray.Direction);
		var start = CadPoint3.FromVector3(ray.Origin);
		double dot = CadPoint3.Dot(dir, n);
		if (Math.Abs(dot) < 0.001) return null;
		double t = CadPoint3.Dot(origin + n * elevation - start, n) / dot;
		if (t < 0 || t > 200000) return null;
		var hit = start + dir * t;
		held = hit - n * elevation;
		return hit;
	}

	internal void PointRunner(CadViewport view, Vector2 local, InputManager input, float height)
	{
		var draft = Draft;
		var ray = view.Ray(local);
		float scale = view.CameraScale / Math.Max(1, height);
		if (draft.Points.Count == 0 && !draft.IsExtension)
		{
			var axis = draft.Frame.Tangent;
			var dir = CadPoint3.FromVector3(ray.Direction);
			var delta = CadPoint3.FromVector3(ray.Origin) - draft.Start;
			double dot = CadPoint3.Dot(axis, dir);
			// Looking down the port makes the closest-point problem singular.
			// Use vertical pull distance in that view.
			axial = Math.Abs(dot) > 0.985 ? axial + (local.Y - lastMouse.Y) * scale :
				(CadPoint3.Dot(axis, delta) - dot * CadPoint3.Dot(dir, delta)) / (1 - dot*dot);
			axial = Math.Clamp(axial, 1, 100000);
			lastMouse = local;
			draft.Cursor = draft.Start + axis * axial;
		}
		else
			draft.Cursor = PlaceOnPlane(ray, local, draft.Anchor, draft.Plane,
				input.IsKeyDown(Key.LeftShift) || input.IsKeyDown(Key.RightShift), scale);
	}

	internal void ShowRunner(CadViewport view)
	{
		var draft = Draft;
		draft.Smooth(true);
		var tube = view.NextTube();
		if (draft.Loft > 0)
		{
			var a = draft.Frame.Origin;
			var d = draft.Start;
			tube.Append(new(a, CadPoint3.Lerp(a,d,1d/3), CadPoint3.Lerp(a,d,2d/3), d),
				draft.Diameter / 2, draft);
		}
		foreach (var span in draft.Spans) tube.Append(span, draft.Diameter / 2);
		tube.Upload();
		Measure(tube);
	}

	internal void Measure(RunnerPreviewMesh tube)
	{
		Warning = tube.Invalid;
		string radius = double.IsPositiveInfinity(tube.MinimumRadius) ? "straight" : $"R min {tube.MinimumRadius:F1} mm";
		Measurement = $"~ {tube.Length:F1} mm  /  {radius}" + (Warning ? "  TIGHT BEND" : "");
	}

	internal void ShowCollector(CadViewport view, IReadOnlyDictionary<Guid, RunnerEvaluationResult> evaluations,
		CadCollectorSystem system, CollectorDraftState move = null)
	{
		var outlet = move is { InletId: null } ? move.Frame : system.OutletFrame;
		InvalidConnection = Warning = false;
		if (system.CompactRadial)
		{
			if (system.Inlets.Any(i => !evaluations.TryGetValue(i.Binding.RunnerId, out var r) || !r.Success))
			{
				InvalidConnection = Warning = true;
				Measurement = "Repair invalid runner before connecting";
				return;
			}
			double min = view.ShowCompact(system,outlet,evaluations);
			double id = system.OutletBore;
			double area = system.OutletArea;
			Warning = min < Math.Min(area, system.InletArea)*(system.HasG25 ? 0.999 : 0.95);
			Measurement = Warning ? $"Flow restriction  {min:0} / {Math.Min(area,system.InletArea):0} mm2"
				: system.HasG25 ? $"G25  L {system.MergeLength:0.#}  ID {id:0.#}  {system.InletArea:0} > {area:0} mm2"
				: $"L {system.MergeLength:0.#}  ID {id:0.#}  A {area:0}  Min {min:0} mm2";
		}
		foreach (var inlet in system.Inlets)
		{
			if (!evaluations.TryGetValue(inlet.Binding.RunnerId, out var result) || !result.Success) continue;
			var chain = result.Chain;
			var terminal = chain.Features.LastOrDefault(f => f.NodeId == inlet.Binding.TerminalBezierNodeId);
			var start = terminal?.EntryFrame ?? chain.EndFrame;
			var target = move?.InletId == inlet.Id ? move.Frame : outlet.Compose(inlet.LocalFrame);
			var radius = chain.ActiveProfile.ApproximateOuterRadiusMillimetres;
			var tube = view.NextTube();
			if (system.CompactRadial)
			{
				var end = inlet.Binding.ClockingTransitionNodeId.HasValue
					? new CadFrame(target.Origin-target.Tangent*inlet.ClockingTransitionLength,target.Tangent,target.Normal)
					: target;
				var seed = CollectorSystemTransaction.SeedBezierHandles(start,end);
				tube.Append(new(start.Origin, start.Origin + start.Tangent*seed.Start,
					end.Origin - end.Tangent*seed.End, end.Origin), radius, circularSides: 32);
				if (end != target)
				{
					var third = (target.Origin-end.Origin)/3;
					tube.Append(new(end.Origin,end.Origin+third,target.Origin-third,target.Origin),radius);
				}
				if (tube.Invalid || seed.MinimumRadius <= radius)
				{
					InvalidConnection = Warning = true;
					Measurement = $"{inlet.Name} bend too tight. Move collector.";
				}
				tube.Upload();
				continue;
			}
			double h = (target.Origin - start.Origin).Length / 3;
			tube.Append(new(start.Origin, start.Origin + start.Tangent*h, target.Origin - target.Tangent*h, target.Origin), radius);
			tube.Append(new(target.Origin, target.Origin + target.Tangent * inlet.BranchStartHandleLength,
				outlet.Origin - outlet.Tangent * system.BranchEndHandleLength, outlet.Origin), radius);
			tube.Upload();
		}
	}
}
