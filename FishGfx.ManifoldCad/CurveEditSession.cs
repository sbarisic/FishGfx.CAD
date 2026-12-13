using FishGfx.Cad;

namespace FishGfx.ManifoldCad;

internal static class CurveConstraintSolver
{
	internal static CadPoint3 Mask(CadPoint3 delta, int axes) => new(
		(axes & 1) != 0 ? delta.X : 0, (axes & 2) != 0 ? delta.Y : 0, (axes & 4) != 0 ? delta.Z : 0);

	internal static CadPoint3 Constrain(CadPoint3 start, CadPoint3 requested, CadFrame frame,
		int axes, int locks, double step = 0)
	{
		var p = frame.InverseTransformPoint(requested);
		if (step > 0) p = new(Math.Round(p.X / step) * step, Math.Round(p.Y / step) * step, Math.Round(p.Z / step) * step);
		var delta = frame.TransformLocalDirection(Mask(p - frame.InverseTransformPoint(start), axes));
		// Locks are stored in world coordinates, independent of the current view.
		if (locks == 0 || axes == 7) return start + Mask(delta, ~locks);
		// Project into the intersection of a local movement plane and world locks.
		// Masking twice would move the point off a rotated local axis.
		var allowed = new List<CadPoint3>(3);
		foreach (var (bit, direction) in new[] { (1, frame.Tangent), (2, frame.Normal), (4, frame.Binormal) })
			if ((axes & bit) != 0) allowed.Add(direction);
		foreach (var normal in new[] { new CadPoint3(1, 0, 0), new CadPoint3(0, 1, 0), new CadPoint3(0, 0, 1) })
		{
			if (Mask(normal, locks) == default) continue;
			var reject = CadPoint3.Zero;
			foreach (var d in allowed) reject += d * CadPoint3.Dot(d, normal);
			if (reject.Length < 1e-10) continue;
			reject = reject.Normalized();
			delta -= reject * CadPoint3.Dot(delta, reject);
			var old = allowed.ToArray();
			allowed.Clear();
			foreach (var d in old)
			{
				var axis = d - reject * CadPoint3.Dot(d, reject);
				foreach (var other in allowed) axis -= other * CadPoint3.Dot(axis, other);
				if (axis.Length > 1e-10) allowed.Add(axis.Normalized());
			}
		}
		return start + Mask(delta, ~locks);
	}
}

internal sealed partial class CurveEditSession
{
	internal readonly CadRunner Original;
	internal readonly RunnerFeature[] Features;
	internal readonly CubicSpan[] Initial;
	internal readonly Guid? Bound;
	internal readonly CurveSettings Settings;
	internal readonly int Index;
	internal readonly bool WasValid;
	internal readonly CadGenerationStamp Stamp;
	internal readonly long Epoch;
	internal CubicSpan[] Current;
	internal RunnerFeature Feature => Features[Index];
	internal CurveRule Rule(int i) => Original.Rule(Features[i].NodeId);
	internal bool Cubic(int i) => i >= 0 && i < Features.Length && Features[i].Kind == RunnerFeatureKind.CubicBezier;
	internal double Required(int i) => Math.Max(Settings.MinimumRadius, Features[i].InputProfile.ApproximateOuterRadiusMillimetres);
	internal static readonly CadFrame World = new(default, new(1, 0, 0), new(0, 1, 0));

	internal CurveEditSession(CadRunner runner, RunnerEvaluationResult result, Guid node, Guid? bound, CurveSettings settings, long epoch = 0)
	{
		Original = runner.DeepClone();
		WasValid = result.Success;
		Stamp = result.GenerationStamp;
		Epoch = epoch;
		Settings = settings;
		Features = result.EditFeatures.ToArray();
		Bound = bound;
		Index = Array.FindIndex(Features, f => f.NodeId == node);
		if (!Cubic(Index)) throw new InvalidOperationException("Select a smooth section.");
		Initial = Features.Select(CubicSpan.From).ToArray();
		Current = (CubicSpan[])Initial.Clone();
	}

	internal bool Free(int i) => Cubic(i) && Features[i].NodeId != Bound;
	internal static CadPoint3 Point(CubicSpan s, RunnerPathPointKind kind) => kind switch
	{
		RunnerPathPointKind.Control1 => s.B,
		RunnerPathPointKind.Control2 => s.C,
		_ => s.D,
	};

	internal bool Move(CubicSpan[] spans, int i, RunnerPathPointKind kind, CadPoint3 target)
	{
		var s = spans[i];
		var rule = Rule(i);
		if (!target.IsFinite || !Cubic(i) || (kind != RunnerPathPointKind.Control1 && !Free(i))) return false;
		if (kind == RunnerPathPointKind.Control1)
		{
			if (Cubic(i - 1) && Rule(i - 1).TangentLocked) return false;
			var direction = (s.B - s.A).Length > 1e-8 ? (s.B - s.A).Normalized() : Features[i].EntryFrame.Tangent;
			var length = Math.Max(0.001, CadPoint3.Dot(target - s.A, direction));
			spans[i] = s with { B = s.A + direction * length };
			if (Cubic(i - 1) && Rule(i - 1).Mode == CurveTangentMode.Mirrored)
				spans[i - 1] = spans[i - 1] with { C = s.A - direction * length };
		}
		else
		{
			if (kind == RunnerPathPointKind.End)
			{
				var move = CurveConstraintSolver.Mask(target - s.D, ~rule.LockedAxes);
				if (move.LengthSquared < 1e-22) return true;
				s = s with { C = s.C + move, D = s.D + move };
				if (rule.Mode == CurveTangentMode.Automatic && !rule.TangentLocked)
				{
					spans[i] = s;
					CurveFitSolver.SmoothJoint(this, spans, i);
					if (spans[i].MinimumRadius(16) <= Required(i))
						CurveFitSolver.Repair(this, spans, i, false);
					return true;
				}
			}
			else
			{
				if (rule.TangentLocked) return false;
				s = s with { C = target };
			}
			spans[i] = s;
			if (Cubic(i + 1))
			{
				var next = spans[i + 1];
				var tangent = s.D - s.C;
				if (tangent.Length < 1e-8) return false;
				double length = rule.Mode == CurveTangentMode.Mirrored ? tangent.Length : (next.B - next.A).Length;
				spans[i + 1] = next with { A = s.D, B = s.D + tangent.Normalized() * length };
			}
		}
		return true;
	}

	internal bool LockedLengthsMatch(CubicSpan[] spans)
	{
		for (int i = 0; i < spans.Length; i++)
			if (Cubic(i) && Rule(i).LockedLength is > 0 and var length &&
				Math.Abs(RunnerLength.ArcLength(spans[i]) - length) > 0.001) return false;
		return true;
	}

	internal bool Certify(CubicSpan[] spans, bool all = false)
	{
		for (int i = 0; i < spans.Length; i++)
		{
			var s = spans[i];
			if (!Cubic(i) || !all && s == Initial[i]) continue;
			if (!s.B.IsFinite || !s.C.IsFinite || !s.D.IsFinite || (s.B - s.A).Length < 1e-8) return false;
			var entry = new CadFrame(s.A, s.B - s.A, Features[i].EntryFrame.Normal);
			if (NativeMethods.EvaluateCubic(new(entry), new(s.B), new(s.C), new(s.D),
				Required(i), out _) != NativeStatus.Ok) return false;
		}
		return true;
	}

	// Re-encode the suffix in the transported basis, including spans whose
	// world-space geometry didn't move. A mixed graph uses native prefix results.
	internal CadRunner Encode(CadDocument doc, ManifoldProject project, CubicSpan[] spans, out RunnerEvaluationResult result)
	{
		var copy = Original.DeepClone();
		int first = Array.FindIndex(Features, f => f.Kind == RunnerFeatureKind.CubicBezier);
		CadFrame frame = Features[first].EntryFrame;
		result = null;
		bool changed = false;
		for (int i = first; i < spans.Length; i++)
		{
			changed |= Initial[i] != spans[i];
			if (!changed) { frame = Features[i].ExitFrame; continue; }
			if (Cubic(i))
			{
				var span = spans[i];
				if ((span.A - frame.Origin).Length > 1e-5)
					span = span with { A = frame.Origin, B = frame.Origin + frame.Tangent * (span.B - span.A).Length };
				var node = copy.Graph.Nodes.Single(n => n.Id == Features[i].NodeId);
				RunnerGraphBuilder.SetSpan(node, frame, span);
				if (NativeMethods.EvaluateCubic(new(frame), new(span.B), new(span.C), new(span.D),
					Features[i].InputProfile.ApproximateOuterRadiusMillimetres, out var curve) == NativeStatus.Ok)
				{
					frame = curve.Exit.ToManaged();
					continue;
				}
			}
			var prefix = project.EvaluateRunnerAsync(doc, copy).GetAwaiter().GetResult();
			if (prefix.EditFeatures == null || prefix.EditFeatures.Count <= i)
				throw new InvalidOperationException(string.Join(" ", prefix.Diagnostics.Select(d => d.Message)));
			frame = prefix.EditFeatures[i].ExitFrame;
		}
		result = project.EvaluateRunnerAsync(doc, copy).GetAwaiter().GetResult();
		if (result.EditFeatures?.Count != spans.Length)
		{
			RunnerGraphBuilder.RequireValid(result);
			throw new InvalidOperationException("The section chain changed during editing.");
		}
		for (int i = 0; i < spans.Length; i++)
		{
			var actual = result.EditFeatures[i];
			if (!Cubic(i))
			{
				if ((actual.ExitFrame.Origin - Features[i].ExitFrame.Origin).Length > 0.0001)
					throw new InvalidOperationException("The move would displace a fixed straight or circular section.");
				continue;
			}
			if ((actual.ExitFrame.Origin - spans[i].D).Length > 0.0001)
				throw new InvalidOperationException("The move would displace a fixed waypoint.");
			if (Rule(i).LockedLength is > 0 and var length && result.Success &&
				Math.Abs(actual.LengthMillimetres - length) > 0.001)
				throw new InvalidOperationException("Section length is locked.");
		}
		return copy;
	}
}
