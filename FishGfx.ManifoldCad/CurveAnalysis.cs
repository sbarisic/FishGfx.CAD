using FishGfx.Cad;

namespace FishGfx.ManifoldCad;

internal readonly record struct CurveAnalysis(double Radius, double T, CadPoint3 Position)
{
	internal static CurveAnalysis Measure(CubicSpan span)
	{
		double minimum = double.PositiveInfinity, at = 0;
		void Check(double t)
		{
			double radius = span.Radius(t);
			if (radius < minimum) { minimum = radius; at = t; }
		}
		for (int i = 0; i <= 32; i++) Check(i / 32d);
		// Subdivide around each coarse local minimum, including the endpoints.
		double left = span.Radius(0), mid = span.Radius(1d / 32);
		for (int i = 1; i <= 32; i++)
		{
			double right = i == 32 ? double.PositiveInfinity : span.Radius((i + 1) / 32d);
			if (double.IsFinite(mid) && (mid < left && mid <= right || i == 1 && left < mid))
			{
				double a = (i - 1) / 32d, b = Math.Min(1, (i + 1) / 32d);
				for (int j = 0; j < 10; j++)
				{
					double x = (2 * a + b) / 3, y = (a + 2 * b) / 3;
					if (span.Radius(x) < span.Radius(y)) b = y; else a = x;
				}
				Check((a + b) * 0.5);
			}
			left = mid;
			mid = right;
		}
		return new(minimum, at, span.At(at));
	}

	internal static string Explain(CubicSpan span, double required)
	{
		if ((span.B - span.A).Length < 0.001 || (span.D - span.C).Length < 0.001) return "Collapsed handle. Increase the tangent length.";
		var result = Measure(span);
		if (result.Radius <= required)
			return $"R ~{result.Radius:F2} mm, need > {required:F2} mm. Short by {required - result.Radius:F2} mm.";
		if (CadPoint3.Dot((span.B - span.A).Normalized(), (span.D - span.C).Normalized()) < -0.99999)
			return "Opposing tangents. Check direction and handle lengths.";
		return "The kernel could not certify this bend. Give it more room.";
	}
}

internal sealed partial class CurveEditSession
{
	private CubicSpan[] lastCertified;
	private CubicSpan[] pending;
	private bool checking;
	internal CadPoint3? Ghost;
	internal int Limiting;
	internal bool LengthLimit;
	internal bool Bypass;

	internal bool Acceptable(CubicSpan[] candidate, CubicSpan[] previous)
	{
		for (int i = 0; i < candidate.Length; i++)
		{
			if (!Cubic(i) || candidate[i] == previous[i]) continue;
			double radius = CurveAnalysis.Measure(candidate[i]).Radius;
			if (radius > Required(i) + 1e-6) continue;
			double old = CurveAnalysis.Measure(previous[i]).Radius;
			if (old <= Required(i) + 1e-6 && radius > old + 1e-8) continue;
			LengthLimit = false;
			Limiting = i;
			return false;
		}
		if (LockedLengthsMatch(candidate)) return true;
		LengthLimit = true;
		Limiting = Index;
		return false;
	}

	internal bool Propose(CubicSpan[] candidate, CadPoint3 target, bool bypass)
	{
		Bypass = bypass;
		Ghost = null;
		if (!bypass && !Acceptable(candidate, Current))
		{
			Ghost = target;
			var near = Current;
			var far = candidate;
			for (int pass = 0; pass < 12; pass++)
			{
				var mid = (CubicSpan[])near.Clone();
				double distance = 0;
				for (int i = 0; i < mid.Length; i++)
				{
					if (near[i] == far[i]) continue;
					CadPoint3 Half(CadPoint3 a, CadPoint3 b)
					{
						distance = Math.Max(distance, (a - b).Length);
						return (a + b) * 0.5;
					}
					var a = near[i]; var b = far[i];
					mid[i] = new(Half(a.A, b.A), Half(a.B, b.B), Half(a.C, b.C), Half(a.D, b.D));
				}
				if (distance <= 0.01) break;
				// Interpolating two smooth control polygons can break tangent
				// continuity. Reconstruct the outgoing handle on the shared ray.
				for (int j = 1; j < mid.Length; j++)
				{
					if (!Cubic(j - 1) || !Cubic(j) || mid[j - 1] == near[j - 1]) continue;
					var tangent = mid[j - 1].D - mid[j - 1].C;
					if (tangent.Length > 1e-8)
						mid[j] = mid[j] with { B = mid[j].A + tangent.Normalized() * (mid[j].B - mid[j].A).Length };
				}
				if (Acceptable(mid, Current)) near = mid; else far = mid;
			}
			candidate = near;
		}
		if (candidate.SequenceEqual(Current)) return false;
		Current = candidate;
		if (!bypass) QueueCertification(candidate);
		return true;
	}

	// Only immutable candidates cross threads. No worker can mutate the live model.
	private readonly object gate = new();
	private void QueueCertification(CubicSpan[] candidate)
	{
		lock (gate)
		{
			pending = candidate;
			if (checking) return;
			checking = true;
		}
		_ = Task.Run(() =>
		{
			while (true)
			{
				CubicSpan[] next;
				lock (gate)
				{
					next = pending;
					pending = null;
					if (next == null) { checking = false; return; }
				}
				if (Certify(next))
				{
					lock (gate)
					{
						if (pending == null) lastCertified = next;
					}
				}
			}
		});
	}

	internal bool FinalizeCandidate()
	{
		if (Bypass || Certify(Current)) return true;
		// Previously invalid drafts may be repaired over several gestures.
		if (Acceptable(Current, Initial) &&
			Enumerable.Range(0, Initial.Length).Any(i => Cubic(i) && Initial[i] != Current[i] &&
				CurveAnalysis.Measure(Initial[i]).Radius <= Required(i) &&
				CurveAnalysis.Measure(Current[i]).Radius > CurveAnalysis.Measure(Initial[i]).Radius)) return true;
		lock (gate) Current = lastCertified ?? Initial;
		return false;
	}
}
