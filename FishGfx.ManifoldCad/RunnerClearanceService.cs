using System.Numerics;
using FishGfx.Cad;

namespace FishGfx.ManifoldCad;

internal readonly record struct ClearanceHit(double Gap, CadPoint3 A, CadPoint3 B, string Object)
{
	internal static ClearanceHit None => new(double.PositiveInfinity, default, default, null);
}

internal static class RunnerClearanceService
{
	internal readonly record struct Segment(Guid Id, CadPoint3 A, CadPoint3 B, double Radius, double Start, double Length)
	{
		internal Vector3 Min => Vector3.Min(A.ToVector3(), B.ToVector3()) - new Vector3((float)Radius);
		internal Vector3 Max => Vector3.Max(A.ToVector3(), B.ToVector3()) + new Vector3((float)Radius);
	}

	internal sealed record Surface(string Label, CadTriangleBvh Bvh, Guid? Part, Guid? Collector, Matrix4x4 Transform);
	internal sealed record Route(Guid Id, Guid? Part, Guid? Collector, Segment[] Segments)
	{
		internal double Length => Segments.Length == 0 ? 0 : Segments[^1].Start + Segments[^1].Length;
	}
	internal static Route Sample(Guid id, Guid? part, Guid? collector, IReadOnlyList<RunnerFeature> features,
		CubicSpan[] edit = null, int resolution = 16)
	{
		var result = new List<Segment>();
		double length = 0;
		for (int i = 0; i < features.Count; i++)
		{
			var f = features[i];
			var span = edit?[i] ?? CubicSpan.From(f);
			var points = f.Kind == RunnerFeatureKind.CubicBezier ? null : CadViewport.SampleFeature(f);
			int steps = points == null ? resolution : points.Length - 1;
			var a = points == null ? span.A : points[0];
			for (int j = 1; j <= steps; j++)
			{
				double t = (double)j / steps;
				var b = points == null ? span.At(t) : points[j];
				double radius = f.InputProfile.ApproximateOuterRadiusMillimetres * (1 - t) + f.OutputProfile.ApproximateOuterRadiusMillimetres * t;
				double size = (b - a).Length;
				if (size > 1e-8) result.Add(new(id, a, b, radius, length, size));
				length += size;
				a = b;
			}
		}
		return new(id, part, collector, result.ToArray());
	}

	internal static ClearanceHit Measure(Route route, IEnumerable<Route> others, IEnumerable<Surface> surfaces, bool refine, double limit = double.PositiveInfinity)
	{
		var best = ClearanceHit.None with { Gap = limit };
		var all = others.Where(p => p.Id != route.Id).SelectMany(p => p.Segments).Concat(route.Segments).OrderBy(s => s.Min.X).ToArray();
		foreach (var a in route.Segments)
		{
			var low = a.Min; var high = a.Max;
			foreach (var b in all)
			{
				double margin = Math.Max(0, best.Gap);
				if (b.Min.X > high.X + margin) break;
				if (b.Max.X < low.X - margin || b.Min.Y > high.Y + margin || b.Max.Y < low.Y - margin ||
					b.Min.Z > high.Z + margin || b.Max.Z < low.Z - margin) continue;
				if (a.Id == b.Id && b.Start <= a.Start) continue;
				var (p, q) = Closest(a.A, a.B, b.A, b.B);
				// Adjacent tube rings share their swept volume. Compare the stations
				// of the closest points, even when a loft is one long segment.
				if (a.Id == b.Id && b.Start + (q - b.A).Length - a.Start - (p - a.A).Length < Math.PI * Math.Max(a.Radius, b.Radius)) continue;
				double gap = (p - q).Length - a.Radius - b.Radius;
				if (gap >= best.Gap) continue;
				var dir = (q - p).Length < 1e-8 ? new CadPoint3(1, 0, 0) : (q - p).Normalized();
				best = new(gap, p + dir * a.Radius, q - dir * b.Radius, a.Id == b.Id ? "Self" : "Runner");
			}
		}
		foreach (var surface in surfaces)
		{
			if (!Matrix4x4.Invert(surface.Transform, out var inverse)) continue;
			double scale = Vector3.TransformNormal(Vector3.UnitX, surface.Transform).Length();
			if (scale <= 1e-9) continue;
			foreach (var edge in route.Segments)
			{
				int steps = refine ? Math.Clamp((int)Math.Ceiling(edge.Length / 3), 2, 64) : Math.Clamp((int)Math.Ceiling(edge.Length / 15), 1, 16);
				for (int j = 0; j <= steps; j++)
				{
					double t = (double)j / steps;
					double along = edge.Start + edge.Length * t;
					if (surface.Part.HasValue && surface.Part == route.Part && along < edge.Radius * 1.25 ||
						surface.Collector.HasValue && surface.Collector == route.Collector && route.Length - along < edge.Radius * 1.25) continue;
					var p = CadPoint3.Lerp(edge.A, edge.B, t);
					var local = Vector3.Transform(p.ToVector3(), inverse);
					if (!surface.Bvh.Nearest(local, (float)((best.Gap + edge.Radius) / scale), out var found)) continue;
					var q = CadPoint3.FromVector3(Vector3.Transform(found, surface.Transform));
					double distance = (p - q).Length;
					if (distance - edge.Radius < best.Gap)
						best = new(distance - edge.Radius, p + (q - p) * (edge.Radius / Math.Max(1e-9, distance)), q, surface.Label);
				}
			}
		}
		return best;
	}

	internal static (CadPoint3, CadPoint3) Closest(CadPoint3 a, CadPoint3 b, CadPoint3 c, CadPoint3 d)
	{
		var u = b - a; var v = d - c; var w = a - c;
		double aa = u.LengthSquared, bb = CadPoint3.Dot(u, v), cc = v.LengthSquared;
		double dd = CadPoint3.Dot(u, w), ee = CadPoint3.Dot(v, w);
		double det = aa * cc - bb * bb;
		double s = det < 1e-12 ? 0 : Math.Clamp((bb * ee - cc * dd) / det, 0, 1);
		double t = Math.Clamp((bb * s + ee) / Math.Max(cc, 1e-12), 0, 1);
		s = Math.Clamp((bb * t - dd) / Math.Max(aa, 1e-12), 0, 1);
		return (a + u * s, c + v * t);
	}
}
