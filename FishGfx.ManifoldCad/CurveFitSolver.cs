using FishGfx.Cad;

namespace FishGfx.ManifoldCad;

internal static partial class CurveFitSolver
{
	// Keep placed points, the incoming tangent and all shared tangents fixed.
	// Only the free end can turn further to round off a tight approach.
	internal static CubicSpan Fit(CubicSpan original, double required, CadPoint3 entry, CadPoint3 exit, bool freeEnd)
	{
		var chord = original.D - original.A;
		double length = chord.Length;
		var axis = CadPoint3.Cross(entry, exit);
		double angle = Math.Acos(Math.Clamp(CadPoint3.Dot(entry, exit), -1, 1));
		// Do not rotate the free tangent past a half-turn from the incoming direction.
		double maxTurn = Math.Min(angle, Math.PI - angle);
		int turns = freeEnd && axis.LengthSquared > 1e-12 ? 8 : 0;
		double target = required * 1.01; // Leave 1% clearance for the sampled fit.
		ReadOnlySpan<double> scales = [1d / 3, 0.4, 0.25, 0.5, 0.2, 0.6, 0.7];
		for (int step = 0; step <= turns; ++step)
		{
			var outgoing = step == 0 ? exit : CadFrame.RotateAround(exit, axis, maxTurn * step / turns);
			double bestRadius = target;
			CubicSpan best = original;
			foreach (double startScale in scales)
				foreach (double endScale in scales)
				{
					var candidate = new CubicSpan(original.A, original.A + entry * (length * startScale),
						original.D - outgoing * (length * endScale), original.D);
					if (candidate.MinimumRadius(16, bestRadius) <= bestRadius) continue;
					double radius = candidate.MinimumRadius(64, bestRadius);
					if (radius <= bestRadius) continue;
					best = candidate;
					bestRadius = radius;
				}
			if (bestRadius > target) return best;
		}
		return original;
	}

}
