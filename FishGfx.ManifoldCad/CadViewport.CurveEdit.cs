using System.Numerics;
using FishGfx.Cad;
using FishGfx.Graphics;

namespace FishGfx.ManifoldCad;

internal sealed partial class CadViewport
{
	internal readonly record struct CurveHit(Guid Runner, Guid Node, RunnerPathPointKind? Handle,
		bool Extend, CadPoint3 Position);

	private sealed record CurveSection(RunnerFeature Feature, CadPoint3[] Samples, bool Locked, bool Free, bool Invalid);
	private sealed record CurvePath(RunnerEvaluationResult Result, Guid? BoundNode, CurveSection[] Sections);
	private readonly Dictionary<Guid, CurvePath> paths = new();
	internal int CurveCount => paths.Count;
	internal bool TangentSelected => selectedBezierHandle is RunnerPathPointKind.Control1 or RunnerPathPointKind.Control2;
	internal void DeselectHandle() => selectedBezierHandle = null;
	internal int FreeEndCount => paths.Values.Count(path => path.Sections.Any(s => s.Free));
	internal CurveHit? CurveHover { get; set; }
	private static readonly Color InvalidCurve = new(255, 88, 82);
	private static readonly Vector2 PlusOffset = new(21, 21);

	internal void SyncCurves(ManifoldProject project, Dictionary<Guid, RunnerEvaluationResult> evaluations)
	{
		if (Builder.Tool != BuildTool.CurveEdit) { paths.Clear(); return; }
		foreach (var id in paths.Keys.ToArray())
			if (!project.Runners.Any(r => r.Id == id)) paths.Remove(id);
		foreach (var runner in project.Runners)
		{
			if (!evaluations.TryGetValue(runner.Id, out var result) || result.EditFeatures == null ||
				result.EditRevision != runner.EditRevision)
			{
				paths.Remove(runner.Id);
				continue;
			}
			var boundNode = project.GetEndpointConstraint(runner)?.TerminalBezierNodeId;
			if (paths.TryGetValue(runner.Id, out var cached) &&
				ReferenceEquals(cached.Result, result) && cached.BoundNode == boundNode) continue;
			var features = result.EditFeatures;
			paths[runner.Id] = new(result, boundNode, features.Select((feature, i) =>
				new CurveSection(feature, SampleFeature(feature), feature.NodeId == boundNode,
					result.Success && !boundNode.HasValue && i == features.Count - 1,
					result.Diagnostics.Any(d => d.NodeId == feature.NodeId && d.Severity == CadDiagnosticSeverity.Error))).ToArray());
		}
	}

	private bool Screen(CadPoint3 point, out Vector2 position)
	{
		var p = Project(point);
		position = new(p.X, p.Y);
		return IsProjectedPointInClip(p);
	}

	internal static float SegmentParameter(Vector2 a, Vector2 b, Vector2 point)
	{
		var delta = b - a;
		return Math.Clamp(Vector2.Dot(point - a, delta) / Math.Max(1e-8f, delta.LengthSquared()), 0, 1);
	}

	internal CurveHit? PickCurve(Vector2 mouse)
	{
		CurveHit? best = null;
		float distanceSquared = 100;
		foreach (var (id, path) in paths)
		foreach (var section in path.Sections)
		{
			var f = section.Feature;
			if (section.Free && Screen(f.ExitFrame.Origin, out var end) &&
				Vector2.DistanceSquared(mouse, end + PlusOffset) <= 144)
				return new(id, f.NodeId, null, true, f.ExitFrame.Origin);
			if (f.Kind != RunnerFeatureKind.CubicBezier) continue;
			Test(id, f.NodeId, RunnerPathPointKind.End, f.ExitFrame.Origin);
			Test(id, f.NodeId, RunnerPathPointKind.Control1, f.Control1);
			Test(id, f.NodeId, RunnerPathPointKind.Control2, f.Control2);
		}
		if (best.HasValue) return best;
		distanceSquared = 64;
		foreach (var (id, path) in paths)
		foreach (var section in path.Sections)
		{
			if (section.Feature.Kind != RunnerFeatureKind.CubicBezier) continue;
			var samples = section.Samples;
			bool visible = Screen(samples[0], out var a);
			for (int i = 1; i < samples.Length; ++i)
			{
				bool next = Screen(samples[i], out var b);
				if (visible && next)
				{
					float t = SegmentParameter(a, b, mouse);
					float d = Vector2.DistanceSquared(mouse, Vector2.Lerp(a, b, t));
					if (d < distanceSquared)
					{
						distanceSquared = d;
						best = new(id, section.Feature.NodeId, null, false, CadPoint3.Lerp(samples[i-1], samples[i], t));
					}
				}
				visible = next;
				a = b;
			}
		}
		return best;

		void Test(Guid runner, Guid node, RunnerPathPointKind kind, CadPoint3 point)
		{
			if (!Screen(point, out var p)) return;
			float d = Vector2.DistanceSquared(mouse, p);
			if (d >= distanceSquared) return;
			distanceSquared = d;
			best = new(runner, node, kind, false, point);
		}
	}

	internal void BeginCurveDrag(Vector2 local, RunnerPathPointKind kind) =>
		TryBeginBezierHandle(new(local, Ray(local), null, null, float.PositiveInfinity), kind);

	private void DrawCurvePaths()
	{
		var light = new Color(102, 222, 243);
		var active = new Color(255, 183, 63);
		var guide = new Color(114, 139, 158);
		foreach (var path in paths.Values)
		foreach (var section in path.Sections)
		{
			var f = section.Feature;
			bool selected = DisplayedCurveOverlay?.Identity.ElementId == f.NodeId;
			bool hot = CurveHover?.Node == f.NodeId;
			var color = selected ? active : hot ? Color.White : section.Invalid ? InvalidCurve : light;
			if (bezierDraft?.NodeId == f.NodeId)
			{
				DrawSpan(new(bezierDraft.Start, bezierDraft.Control1, bezierDraft.Control2, bezierDraft.End),
					bezierDraft.IsInvalid ? Color.Red : active);
				continue;
			}
			if (f.Kind == RunnerFeatureKind.CubicBezier)
			{
				Line(ToVector(f.EntryFrame.Origin), ToVector(f.Control1), guide);
				Line(ToVector(f.Control2), ToVector(f.ExitFrame.Origin), guide);
			}
			var samples = section.Samples;
			for (int i = 1; i < samples.Length; i++)
				Line(ToVector(samples[i-1]), ToVector(samples[i]), color);
		}
		if (Builder.Draft is { } draft)
			for (int i = 0; i < draft.Spans.Count; i++)
				DrawSpan(draft.Spans[i], draft.ExtensionRadii[i] <= draft.Diameter / 2 ? InvalidCurve : active);

		void DrawSpan(CubicSpan span, Color color)
		{
			var a = ToVector(span.A);
			for (int i = 1; i <= 32; i++)
			{
				var b = ToVector(span.At(i / 32d));
				Line(a, b, color);
				a = b;
			}
		}
	}

	private readonly List<Vector2> curveHandles = new();

	internal int CountCoveredHandles(CadRect rect)
	{
		var padded = new CadRect(rect.X-12, rect.Y-12, rect.Width+24, rect.Height+24);
		int count = 0;
		foreach (var p in curveHandles) if (padded.Contains(p)) count++;
		return count;
	}

	internal void DrawCurveHandles(RenderPass pass, CadRect bounds)
	{
		curveHandles.Clear();
		var dark = new Color(15, 23, 31);
		var grey = new Color(143, 154, 168);
		var cyan = new Color(70, 216, 240);
		var amber = new Color(255, 183, 63);
		foreach (var (id, path) in paths)
		foreach (var section in path.Sections)
		{
			var f = section.Feature;
			var drag = bezierDraft?.NodeId == f.NodeId ? bezierDraft : null;
			var end = drag?.End ?? f.ExitFrame.Origin;
			if (f.Kind == RunnerFeatureKind.CubicBezier)
			{
				var color = section.Invalid && drag == null ? InvalidCurve
					: DisplayedCurveOverlay?.Identity.ElementId == f.NodeId ? amber : cyan;
				Point(f.NodeId, drag?.Control1 ?? f.Control1, RunnerPathPointKind.Control1, color, 7);
				Point(f.NodeId, drag?.Control2 ?? f.Control2, RunnerPathPointKind.Control2, section.Locked ? grey : color, 7);
				Point(f.NodeId, end, RunnerPathPointKind.End, section.Locked ? grey : color, 11);
			}
			if (section.Free && Builder.Draft == null && drag == null && Screen(end, out var p))
			{
				p += bounds.Minimum + PlusOffset;
				curveHandles.Add(p);
				var fill = CurveHover is { Extend: true } hit && hit.Runner == id ? Color.White : amber;
				pass.FillRectangle(p.X-11,p.Y-11,22,22,dark);
				pass.FillRectangle(p.X-9,p.Y-9,18,18,fill);
				pass.FillRectangle(p.X-6,p.Y-1,12,2,dark);
				pass.FillRectangle(p.X-1,p.Y-6,2,12,dark);
			}
		}

		void Point(Guid node, CadPoint3 point, RunnerPathPointKind kind, Color color, float size)
		{
			if (!Screen(point, out var p)) return;
			if (CurveHover is { } hit && hit.Node == node && hit.Handle == kind) { size += 3; color = Color.White; }
			curveHandles.Add(p + bounds.Minimum);
			p += bounds.Minimum - new Vector2(size / 2);
			pass.FillRectangle(p.X-2,p.Y-2,size+4,size+4,dark);
			pass.FillRectangle(p.X,p.Y,size,size,color);
		}
	}
}
