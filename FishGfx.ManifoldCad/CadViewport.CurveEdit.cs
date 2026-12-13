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
	internal bool AdvancedHandles { get; set; }
	private bool ShowArms(Guid id) => AdvancedHandles || DisplayedCurveOverlay?.Identity.ElementId==id ||
		bezierDraft?.NodeId==id;
	internal bool TangentSelected => selectedBezierHandle is RunnerPathPointKind.Control1 or RunnerPathPointKind.Control2;
	internal void DeselectHandle() => selectedBezierHandle = null;
	internal int FreeEndCount => paths.Values.Count(path => path.Sections.Any(s => s.Free));
	internal CurveHit? CurveHover { get; set; }
	private static readonly Color InvalidCurve = new(255, 88, 82);
	private static readonly Vector2 PlusOffset = new(21, 21);

	internal void SyncCurves(ManifoldProject project, Dictionary<Guid, RunnerEvaluationResult> evaluations)
	{
		if (Builder.Tool != BuildTool.CurveEdit && Builder.Routing == null) { paths.Clear(); return; }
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
		CacheClearance(project);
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
		if (!Isolated.HasValue || Isolated==id)
		foreach (var section in path.Sections)
		{
			var f = section.Feature;
			if (section.Free && Screen(f.ExitFrame.Origin, out var end) &&
				Vector2.DistanceSquared(mouse, end + PlusOffset) <= 144)
				return new(id, f.NodeId, null, true, f.ExitFrame.Origin);
			if (f.Kind != RunnerFeatureKind.CubicBezier) continue;
			Test(id, f.NodeId, RunnerPathPointKind.End, f.ExitFrame.Origin);
			if (!ShowArms(f.NodeId) && !section.Invalid) continue;
			Test(id, f.NodeId, RunnerPathPointKind.Control1, f.Control1);
			Test(id, f.NodeId, RunnerPathPointKind.Control2, f.Control2);
		}
		if (best.HasValue) return best;
		distanceSquared = 64;
		foreach (var (id, path) in paths)
		if (!Isolated.HasValue || Isolated==id)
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

	internal readonly Dictionary<Guid,CubicSpan> Proposed=new();
	internal CurveEditSession LiveCurve;
	internal double RadiusTarget;
	internal bool Curvature=true, Comb;

	private CubicSpan LiveSpan(RunnerFeature feature)
	{
		if (LiveCurve != null)
			for (int i=0; i<LiveCurve.Features.Length; i++)
				if (LiveCurve.Features[i].NodeId==feature.NodeId) return LiveCurve.Current[i];
		return CubicSpan.From(feature);
	}

	private void DrawCurvePaths()
	{
		var light = new Color(102, 222, 243);
		var active = new Color(255, 183, 63);
		var guide = new Color(114, 139, 158);
		foreach (var (id,path) in paths)
		if (!Isolated.HasValue || Isolated==id)
		foreach (var section in path.Sections)
		{
			var f = section.Feature;
			bool selected = DisplayedCurveOverlay?.Identity.ElementId == f.NodeId;
			bool hot = CurveHover?.Node == f.NodeId;
			var color = selected ? active : hot ? Color.White : section.Invalid ? InvalidCurve : light;
			if (f.Kind == RunnerFeatureKind.CubicBezier)
			{
				var span=LiveSpan(f);
				if (bezierDraft?.NodeId==f.NodeId && LiveCurve==null)
					span=new(bezierDraft.Start,bezierDraft.Control1,bezierDraft.Control2,bezierDraft.End);
				if (ShowArms(f.NodeId) || section.Invalid)
				{
					Line(ToVector(span.A), ToVector(span.B), guide);
					Line(ToVector(span.C), ToVector(span.D), guide);
				}
				double required=Math.Max(RadiusTarget,f.InputProfile.ApproximateOuterRadiusMillimetres);
				bool unverified=!path.Result.Success && !section.Invalid && path.Result.Diagnostics.Any(d=>
					Array.FindIndex(path.Sections,s=>s.Feature.NodeId==d.NodeId) is >=0 and var idx &&
					Array.IndexOf(path.Sections,section)>idx);
				var previous=span.A;
				if (selected && LocalAxes)
				{
					var point=CurveEditSession.Point(span,selectedBezierHandle??RunnerPathPointKind.End);
					double scale=distance*0.055;
					Line(point.ToVector3(),(point+f.EntryFrame.Tangent*scale).ToVector3(),new(247,96,79));
					Line(point.ToVector3(),(point+f.EntryFrame.Normal*scale).ToVector3(),new(94,235,136));
					Line(point.ToVector3(),(point+f.EntryFrame.Binormal*scale).ToVector3(),new(103,173,255));
				}
				for (int i=1;i<=48;i++)
				{
					double t=i/48d;
					var p=span.At(t);
					double ratio=span.Radius(t)/required;
					var shade=unverified ? guide : ratio<=1 ? InvalidCurve : !Curvature ? color :
						ratio<1.2 ? new Color(255,136,51) : ratio<1.5 ? new Color(247,218,87) : new Color(68,215,154);
					if (selected || hot)
					{
						var offset=Vector3.Cross((p-previous).ToVector3(),camera.WorldForwardNormal);
						if(offset.LengthSquared()>1e-10f)
						{
							offset=Vector3.Normalize(offset)*distance*0.0016f;
							Line(ToVector(previous)+offset,ToVector(p)+offset,active);
							Line(ToVector(previous)-offset,ToVector(p)-offset,active);
						}
					}
					Line(ToVector(previous),ToVector(p),shade);
					if (Comb && i%2==0)
					{
						var normal=span.At(t+0.001)+span.At(t-0.001)-p*2;
						var tangent=p-previous;
						normal-=tangent*(CadPoint3.Dot(normal,tangent)/Math.Max(1e-14,tangent.LengthSquared));
						if (normal.Length>1e-10) Line(ToVector(p),ToVector(p+normal.Normalized()*(required/Math.Max(0.5,ratio))),shade);
					}
					previous=p;
				}
				if (selected && PullParameter.HasValue) DrawSpan(CubicSpan.From(f),guide);
				if (selected && SnapGuide.HasValue)
					Line(ToVector(SnapGuide.Value),ToVector(PullParameter is double t0 ? span.At(t0) :
						CurveEditSession.Point(span,selectedBezierHandle??RunnerPathPointKind.End)),Color.White);
				if (selected && LiveCurve?.Ghost is { } ghost)
					Line(ToVector(CurveEditSession.Point(span,selectedBezierHandle??RunnerPathPointKind.End)),ToVector(ghost),InvalidCurve);
				continue;
			}
			var samples = section.Samples;
			for (int i = 1; i < samples.Length; i++)
				Line(ToVector(samples[i-1]), ToVector(samples[i]), color);
		}
		if (double.IsFinite(Gap.Gap))
			Line(Gap.A.ToVector3(),Gap.B.ToVector3(),Gap.Gap<DesiredGap?InvalidCurve:Color.White);
		foreach (var proposed in Proposed.Values) DrawSpan(proposed,Color.White);
		if (Builder.Draft is { } draft)
			for (int i = 0; i < draft.Spans.Count; i++)
				DrawSpan(draft.Spans[i], draft.ExtensionRadii[i] <= Math.Max(draft.MinimumBendRadius,draft.Diameter / 2) ? InvalidCurve : active);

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
		if (!Isolated.HasValue || Isolated==id)
		foreach (var section in path.Sections)
		{
			var f = section.Feature;
			var drag = bezierDraft?.NodeId == f.NodeId ? bezierDraft : null;
			var end = drag?.End ?? f.ExitFrame.Origin;
			if (f.Kind == RunnerFeatureKind.CubicBezier)
			{
				var span=LiveSpan(f);
				end=drag?.End ?? span.D;
				if (DisplayedCurveOverlay?.Identity.ElementId == f.NodeId || section.Invalid)
				{
					var analysis=CurveAnalysis.Measure(span);
					if (double.IsFinite(analysis.Radius) && Screen(analysis.Position,out var mark))
					{
						mark+=bounds.Minimum;
						var ink=analysis.Radius<=Math.Max(RadiusTarget,f.InputProfile.ApproximateOuterRadiusMillimetres) || section.Invalid ? InvalidCurve : amber;
						pass.FillRectangle(mark.X-5,mark.Y-5,10,10,dark);
						pass.FillRectangle(mark.X-3,mark.Y-3,6,6,ink);
					}
				}
				if (drag!=null && LiveCurve?.Ghost is { } target && Screen(target,out var ghost))
				{
					ghost+=bounds.Minimum;
					pass.FillRectangle(ghost.X-6,ghost.Y-6,12,12,InvalidCurve);
					pass.FillRectangle(ghost.X-4,ghost.Y-4,8,8,dark);
				}
				var color = section.Invalid && drag == null ? InvalidCurve
					: DisplayedCurveOverlay?.Identity.ElementId == f.NodeId ? amber : cyan;
				if (ShowArms(f.NodeId) || section.Invalid)
				{
					Point(f.NodeId, drag?.Control1 ?? span.B, RunnerPathPointKind.Control1, color, 7);
					Point(f.NodeId, drag?.Control2 ?? span.C, RunnerPathPointKind.Control2, section.Locked ? grey : color, 7);
				}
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
			if (DisplayedCurveOverlay?.Identity.ElementId == node && selectedBezierHandle == kind)
				pass.FillRectangle(p.X-4,p.Y-4,size+8,size+8,Color.White);
			pass.FillRectangle(p.X-2,p.Y-2,size+4,size+4,dark);
			pass.FillRectangle(p.X,p.Y,size,size,color);
		}
	}
}
