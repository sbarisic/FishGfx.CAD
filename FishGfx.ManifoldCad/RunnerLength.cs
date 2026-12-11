using FishGfx.Cad;

namespace FishGfx.ManifoldCad;

internal readonly record struct RunnerLength(double Millimetres, bool Estimated, bool Invalid)
{
	internal bool Available => double.IsFinite(Millimetres) && Millimetres > 0;

	internal static RunnerLength Measure(RunnerEvaluationResult result, BezierDraftState drag, RunnerDraft extension)
	{
		if (result?.EditFeatures is not { Count: > 0 } features) return default;
		bool replace = drag is { IsDirty: true } && drag.RunnerId == result.RunnerId;
		bool invalid = !result.Success || (replace && drag.IsInvalid);
		double total = result.LengthMillimetres;
		if (replace || !result.Success)
		{
			total = 0;
			foreach (var f in features)
			{
				if (replace && f.NodeId == drag.NodeId)
					total += ArcLength(new(drag.Start, drag.Control1, drag.Control2, drag.End));
				else if (f.LengthMillimetres > 0) total += f.LengthMillimetres;
				else if (f.Kind == RunnerFeatureKind.CubicBezier) total += ArcLength(CubicSpan.From(f));
				else if (f.Kind == RunnerFeatureKind.Bend) total += f.RadiusMillimetres * Math.Abs(f.SweepRadians);
				else total += (f.ExitFrame.Origin - f.EntryFrame.Origin).Length;
			}
		}
		if (extension != null)
		{
			foreach (var span in extension.Spans) total += ArcLength(span);
			foreach (double radius in extension.ExtensionRadii) invalid |= radius <= extension.Diameter / 2;
		}
		return new(total, invalid || replace || extension?.Spans.Count > 0, invalid);
	}

	// Chord and control polygon bound the arc. Split the error budget between children.
	internal static double ArcLength(CubicSpan span, double tolerance = 0.001, int depth = 0)
	{
		double chord = (span.D-span.A).Length;
		double polygon = (span.B-span.A).Length + (span.C-span.B).Length + (span.D-span.C).Length;
		if (!double.IsFinite(polygon) || depth >= 14 || polygon - chord <= 2*tolerance)
			return (chord + polygon) / 2;
		var (left, right) = span.Split(0.5);
		return ArcLength(left, tolerance / 2, depth+1) + ArcLength(right, tolerance / 2, depth+1);
	}
}
