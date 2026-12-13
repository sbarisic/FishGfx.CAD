using FishGfx.Cad;

namespace FishGfx.ManifoldCad;

internal static partial class CurveFitSolver
{
	private static CadPoint3 Direction(CadPoint3 v, CadPoint3 fallback) => v.Length > 1e-8 ? v.Normalized() : fallback;
	internal static CadPoint3 SmoothDirection(CurveEditSession s, CubicSpan[] a, int i)
	{
		var chord = Direction(a[i].D - a[i].A, s.Features[i].EntryFrame.Tangent);
		if (!s.Cubic(i + 1)) return chord;
		var next = Direction(a[i + 1].D - a[i].D, chord);
		return Direction(chord + next, chord);
	}

	internal static void SmoothJoint(CurveEditSession s, CubicSpan[] a, int i)
	{
		if (!s.Free(i) || s.Rule(i).TangentLocked) return;
		var dir = SmoothDirection(s, a, i);
		double length = (a[i].D - a[i].A).Length / 3;
		if (s.Cubic(i + 1))
		{
			double next = (a[i + 1].D - a[i].D).Length / 3;
			if (s.Rule(i).Mode == CurveTangentMode.Mirrored) next = length = Math.Min(next, length);
			a[i + 1] = a[i + 1] with { A = a[i].D, B = a[i].D + dir * next };
		}
		a[i] = a[i] with { C = a[i].D - dir * length };
	}

	// Try handle-only edits first. Minimize displacement among feasible fits.
	internal static bool Repair(CurveEditSession s, CubicSpan[] a, int i, bool smooth)
	{
		var input = (CubicSpan[])a.Clone();
		if (smooth) SmoothJoint(s, a, i);
		var span = a[i];
		double length = (span.D - span.A).Length;
		var enter = Direction(span.B - span.A, s.Features[i].EntryFrame.Tangent);
		var exit = Direction(span.D - span.C, enter);
		bool startLocked = s.Cubic(i - 1) && (s.Rule(i - 1).TangentLocked || s.Rule(i - 1).Mode == CurveTangentMode.Mirrored);
		bool endLocked = !s.Free(i) || s.Rule(i).TangentLocked;
		var smoothDir = SmoothDirection(s, a, i);
		double best = double.PositiveInfinity;
		CubicSpan[] winner = null;
		double[] factors = [-1, 1d / 3, 0.25, 0.4, 0.5, 0.2, 0.6, 0.7, 0.12];
		var previousNext = s.Cubic(i + 1) ? a[i + 1] : default;
		void Consider(CubicSpan test)
		{
			double cost = (test.C - span.C).LengthSquared + (test.B - span.B).LengthSquared;
			if (cost >= best || test.MinimumRadius(24) <= s.Required(i) + 1e-5) return;
			a[i] = test;
			if (s.Cubic(i + 1))
			{
				double n = s.Rule(i).Mode == CurveTangentMode.Mirrored ? (test.D - test.C).Length : (previousNext.B - previousNext.A).Length;
				var adjacent = previousNext with { B = test.D + Direction(test.D - test.C, exit) * n };
				a[i + 1] = adjacent;
				if (adjacent != previousNext && adjacent.MinimumRadius() <= s.Required(i + 1)) return;
				cost += (adjacent.B - previousNext.B).LengthSquared;
			}
			if (cost >= best || !s.LockedLengthsMatch(a) || CurveAnalysis.Measure(test).Radius <= s.Required(i)) return;
			best = cost;
			winner = (CubicSpan[])a.Clone();
		}
		if (!startLocked && !endLocked) Consider(Fit(span, s.Required(i), enter, exit, !s.Cubic(i + 1)));
		for (int step = 0; step <= (endLocked ? 0 : 4); step++)
		{
			var outgoing = Direction(CadPoint3.Lerp(exit, smoothDir, step * 0.25), exit);
			foreach (var b in factors)
				foreach (var c in factors)
				{
					if (startLocked && b >= 0 || endLocked && c >= 0) continue;
					Consider(span with
					{
						B = b < 0 ? span.B : span.A + enter * (length * b),
						C = endLocked ? span.C : span.D - outgoing * (c < 0 ? (span.D - span.C).Length : length * c)
					});
				}
		}
		(winner ?? input).CopyTo(a, 0);
		return winner != null;
	}

	internal static bool Relax(CurveEditSession s, bool all)
	{
		var a = s.Current;
		for (int i = 0; i < a.Length; i++)
		{
			if (!s.Cubic(i) || !all && i != s.Index) continue;
			if (Repair(s, a, i, true)) continue;
			bool found = false;
			foreach (int j in new[] { i, i - 1 })
			{
				if (!s.Free(j) || s.Rule(j).LockedAxes == 7 || !all && j != s.Index) continue;
				var p = s.Initial[j].D;
				var toward = (a[j].A + (s.Cubic(j + 1) ? a[j + 1].D : p)) * 0.5 - p;
				CadPoint3[] directions = [Direction(toward, new(1,0,0)),new(1,0,0),new(-1,0,0),
					new(0,1,0),new(0,-1,0),new(0,0,1),new(0,0,-1)];
				for (int step = 1; step <= 5 && !found; step++)
					foreach (var dir in directions)
					{
						var candidate = (CubicSpan[])a.Clone();
						if (!s.Move(candidate, j, RunnerPathPointKind.End, p + dir * (s.Settings.MaximumMove * step / 5))) continue;
						if (!Repair(s, candidate, i, true) || !s.Acceptable(candidate, a)) continue;
						candidate.CopyTo(a, 0);
						found = true;
						break;
					}
				if (found) break;
			}
			if (!found) return false;
		}
		return s.Certify(a);
	}
}
