using System.Numerics;
using FishGfx.Cad;

namespace FishGfx.ManifoldCad;

internal sealed class CurveSnapService
{
	private int sticky = -1;
	private int next;
	private double best;
	private Vector2 cursor;
	internal CadPoint3 Target;
	internal string Label;
	internal void Begin(Vector2 p)
	{
		cursor = p;
		best = double.PositiveInfinity;
		next = -1;
		Label = null;
	}
	internal void Offer(Vector3 screen, CadPoint3 point, string label, int id)
	{
		double distance = Vector2.Distance(cursor, new(screen.X, screen.Y));
		if (distance > (id == sticky ? 16 : 10)) return;
		if (id == sticky) distance *= 0.55;
		if (distance >= best) return;
		best = distance;
		Target = point;
		Label = label;
		next = id;
	}
	internal void Finish() => sticky = next;
	internal void Clear() { sticky = -1; Label = null; }
}

internal sealed partial class CadViewport
{
	internal readonly CurveSnapService Snap = new();
	internal double Offset;
	internal CadPoint3? SnapGuide;
	internal Guid? Isolated;
	internal CadPoint3? SnapToGeometry(CadPoint3 requested, Guid runner, CadRect bounds)
	{
		var projected = Project(requested);
		var cursor = new Vector2(projected.X, projected.Y);
		Snap.Begin(cursor);
		int id = 0;
		void Offer(CadPoint3 p, string label)
		{
			var screen = Project(p);
			if (IsProjectedPointInClip(screen)) Snap.Offer(screen, p, label, id);
			id++;
		}
		void Axis(CadPoint3 p, CadPoint3 direction)
		{
			Offer(p, "Center");
			Offer(p + direction * CadPoint3.Dot(requested - p, direction), "Axis");
		}
		foreach (var port in ports) Axis(port.Center, port.Axis);
		foreach (var mate in mates) Axis(mate.Frame.Origin, mate.Frame.Tangent);
		foreach (var (owner, path) in paths)
		{
			if (owner == runner) continue;
			foreach (var section in path.Sections)
			{
				var f = section.Feature;
				var end = f.ExitFrame.Origin;
				if (section.Locked) Axis(end, f.ExitFrame.Tangent);
				Offer(end, "Waypoint");
				Offer(requested with { X = end.X }, "Match X");
				Offer(requested with { Y = end.Y }, "Match Y");
				Offer(requested with { Z = end.Z }, "Match Z");
				if (f.Kind != RunnerFeatureKind.CubicBezier) continue;
				var span = CubicSpan.From(f);
				Offer(span.At(0.5), "Midpoint");
				double nearest = double.PositiveInfinity, t = 0;
				var last = Project(span.A);
				for (int i = 1; i <= 32; i++)
				{
					var b = Project(span.At(i / 32d));
					float u = SegmentParameter(new(last.X, last.Y), new(b.X, b.Y), cursor);
					var point = Vector3.Lerp(last, b, u);
					float dist = Vector2.DistanceSquared(cursor, new(point.X, point.Y));
					if (dist < nearest) { nearest = dist; t = (i - 1 + u) / 32d; }
					last = b;
				}
				var near = span.At(t);
				if (Offset > 0 && (requested - near).Length > 1e-8)
					near += (requested - near).Normalized() * Offset;
				Offer(near, Offset > 0 ? "Curve offset" : "Curve");
			}
		}
		if (Reference is { Usable: true, State.Visible: true } && PickScan(bounds, cursor + bounds.Minimum, out var source))
			Offer(Reference.State.ToWorld(source), "Scan");
		Snap.Finish();
		SnapGuide = Snap.Label == null ? null : Snap.Target;
		return SnapGuide;
	}

	internal double? PullParameter;
	internal void StartPull(Vector2 local, CadPoint3 hit)
	{
		if (DisplayedCurveOverlay?.Spans.Count != 1 || !curveOverlayState.TryBeginDraft()) return;
		bezierDraft = BezierDraftState.Create(DisplayedCurveOverlay);
		var span = new CubicSpan(bezierDraft.Start, bezierDraft.Control1, bezierDraft.Control2, bezierDraft.End);
		// Refine in screen space to keep the grabbed point under the cursor
		// in both perspective and parallel projections.
		double t = span.NearestParameter(hit);
		double a = Math.Max(0.001, t - 0.05), b = Math.Min(0.999, t + 0.05);
		float Error(double u)
		{
			var position = Project(span.At(u));
			return Vector2.DistanceSquared(local, new(position.X, position.Y));
		}
		for (int j = 0; j < 20; j++)
		{
			double x = (2 * a + b) / 3, y = (a + 2 * b) / 3;
			if (Error(x) < Error(y)) b = y; else a = x;
		}
		t = (a + b) * 0.5;
		PullParameter = t;
		curveMouseStart = previousMouse;
		bezierDragPoint = span.At(t);
		bezierDragPlanePoint = bezierDragPoint.ToVector3();
		bezierDragPlaneNormal = Vector3.Normalize(focus - camera.Position);
		if (!TryIntersectPlane(Ray(local), bezierDragPlanePoint, bezierDragPlaneNormal, out bezierDragIntersection))
		{ EndBezierDraft(); return; }
		activeBezierHandle = RunnerPathPointKind.Control1;
	}
}
