using FishGfx.Cad;
using static FishGfx.Cad.RunnerPathPointKind;
using static FishGfx.ManifoldCad.RunnerClearanceService;

namespace FishGfx.ManifoldCad;

// All candidates live in private edit sessions. No document, renderer or model
// mutation is allowed on the search thread.
internal static class RunnerLengthOptimizer
{
	internal static double Length(CurveEditSession s, CubicSpan[] a, double precision = 0.001)
	{
		double length = 0;
		for (int i = 0; i < a.Length; i++)
			length += s.Cubic(i) ? RunnerLength.ArcLength(a[i], precision) : s.Features[i].LengthMillimetres;
		return length;
	}

	// Refine a placement parameter without displacing either endpoint.
	// Fall back to the original family member when its slope vanishes.
	internal static CubicSpan[] FitFamily(Func<double,CubicSpan[]> family,double h,double estimate,double target,double tolerance)
	{
		var spans = family(h);
		double delta = estimate - target;
		double step = Math.Max(6,Math.Abs(delta));
		for (int k = 0; k < 8 && Math.Abs(delta) > Math.Min(0.02,tolerance); k++)
		{
			var probe = family(h + step);
			if (probe.Length == 0) break;
			double slope = (probe.Sum(s => RunnerLength.ArcLength(s,0.01)) - target - delta) / step;
			if (Math.Abs(slope) < 1e-5) break;
			h -= Math.Clamp(delta / slope,-80,80);
			spans = family(h);
			if (spans.Length == 0) return [];
			delta = spans.Sum(s => RunnerLength.ArcLength(s,0.005)) - target;
			step = 0.5;
		}
		return spans;
	}

	private static readonly CadPoint3[] axes = [new(1, 0, 0), new(0, 1, 0), new(0, 0, 1)];

	internal static void Solve(CurveEditSession[] sessions, Route[] obstacles, Surface[] surfaces, CancellationToken token)
	{
		var routes = obstacles.ToDictionary(r => r.Id);
		foreach (var s in sessions)
		{
			token.ThrowIfCancellationRequested();
			var id = s.Original.Id;
			var owner = routes[id];
			var settings = s.Settings;
			var target = settings.TargetLength;
			var budget = 1400;
			bool Valid(CubicSpan[] a)
			{
				for (int j = 0; j < a.Length; j++)
					if (s.Cubic(j) && ((a[j].D - s.Initial[j].D).Length > settings.MaximumMove + 1e-8 ||
						CurveAnalysis.Measure(a[j]).Radius <= s.Required(j))) return false;
				return s.LockedLengthsMatch(a);
			}
			double Score(CubicSpan[] a)
			{
				var error = Math.Abs(Length(s, a) - target);
				double cost = 0;
				for (int j = 0; j < a.Length; j++)
				{
					var start = s.Initial[j];
					cost += (a[j].D - start.D).LengthSquared + (a[j].B - start.B).LengthSquared + (a[j].C - start.C).LengthSquared;
				}
				// Outside tolerance prioritize length. Within tolerance prefer the least change.
				return Math.Max(0, error - settings.Tolerance) + Math.Min(0.001, Math.Sqrt(cost) * 1e-6);
			}
			var limit = "minimum radius or locked section";
			Route Check(CubicSpan[] a)
			{
				if (!Valid(a) || !s.Certify(a, true)) return null;
				var route = Sample(id, owner.Part, owner.Collector, s.Features, a, 24);
				var hit = Measure(route, routes.Values, surfaces, true);
				if (hit.Gap >= settings.Clearance) return route;
				limit = $"{hit.Object} gap ~{hit.Gap:F2} mm, need {settings.Clearance:F2} mm";
				return null;
			}
			var feasible = Check(s.Current);
			double best = feasible == null ? double.PositiveInfinity : Score(s.Current);
			double step = Math.Clamp(Math.Max(settings.MaximumMove, Math.Abs(Length(s, s.Current) - target)), 1, 40);
			for (int pass = 0; pass < 24 && step > 0.0005 && budget > 0 && best > 0; pass++)
			{
				token.ThrowIfCancellationRequested();
				var candidates = new List<(double Score, CubicSpan[] Shape)>();
				void Try(int i, RunnerPathPointKind kind, CadPoint3 offset)
				{
					token.ThrowIfCancellationRequested();
					if (--budget < 0) return;
					var a = (CubicSpan[])s.Current.Clone();
					if (!s.Move(a, i, kind, CurveEditSession.Point(a[i], kind) + offset) || a.SequenceEqual(s.Current)) return;
					double score = Score(a);
					if (score < best) candidates.Add((score, a));
				}
				for (int i = 0; i < s.Current.Length; i++)
				{
					if (!s.Cubic(i)) continue;
					var span = s.Current[i];
					foreach (double delta in new[] { step, -step })
					{
						Try(i, Control1, (span.B - span.A).Normalized() * delta);
						if (!s.Free(i)) continue;
						Try(i, Control2, (span.D - span.C).Normalized() * delta);
						foreach (var axis in axes)
						{
							Try(i, End, axis * delta);
							if (s.Rule(i).Mode != CurveTangentMode.Automatic) Try(i, Control2, axis * delta);
						}
					}
				}
				bool improved = false;
				foreach (var candidate in candidates.OrderBy(c => c.Score))
				{
					token.ThrowIfCancellationRequested();
					var route = Check(candidate.Shape);
					if (route == null) continue;
					feasible = route;
					best = candidate.Score;
					s.Current = candidate.Shape;
					improved = true;
					break;
				}
				if (!improved || pass % 3 == 2) step *= 0.5;
			}
			if (feasible == null) throw new InvalidOperationException($"{s.Original.Name} has no feasible fit ({limit}).");
			routes[id] = feasible;
		}
	}
}
