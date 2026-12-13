using FishGfx.Cad;

namespace FishGfx.ManifoldCad;

internal readonly record struct CubicSpan(CadPoint3 A, CadPoint3 B, CadPoint3 C, CadPoint3 D)
{
	internal static CubicSpan From(RunnerFeature feature) =>
		new(feature.EntryFrame.Origin, feature.Control1, feature.Control2, feature.ExitFrame.Origin);

	internal (CubicSpan Left, CubicSpan Right) Split(double t)
	{
		var ab = CadPoint3.Lerp(A, B, t);
		var bc = CadPoint3.Lerp(B, C, t);
		var cd = CadPoint3.Lerp(C, D, t);
		var abc = CadPoint3.Lerp(ab, bc, t);
		var bcd = CadPoint3.Lerp(bc, cd, t);
		var point = CadPoint3.Lerp(abc, bcd, t);
		return (new(A, ab, abc, point), new(point, bcd, cd, D));
	}

	internal double NearestParameter(CadPoint3 hit)
	{
		var span=this;
		double t=Enumerable.Range(0,101).MinBy(i=>(span.At(i/100d)-hit).LengthSquared)/100d;
		double a=Math.Max(0.001,t-0.01),b=Math.Min(0.999,t+0.01);
		for(int j=0;j<32;j++)
		{
			double x=(2*a+b)/3,y=(a+2*b)/3;
			if((At(x)-hit).LengthSquared<(At(y)-hit).LengthSquared) b=y; else a=x;
		}
		return (a+b)*0.5;
	}

	internal CadPoint3 At(double t)
	{
		double s = 1 - t;
		return A * (s*s*s) + B * (3*s*s*t) + C * (3*s*t*t) + D * (t*t*t);
	}

	// Preview estimate only. The kernel still certifies the whole span before use.
	internal double MinimumRadius(int samples = 64, double stopBelow = 0)
	{
		double minimum = double.PositiveInfinity;
		for (int i = 0; i <= samples; i++)
		{
			minimum = Math.Min(minimum, Radius((double)i / samples));
			if (minimum <= stopBelow) break;
		}
		return minimum;
	}

	internal double Radius(double t)
	{
		double s = 1 - t;
		var v = ((B - A) * (s*s) + (C - B) * (2*s*t) + (D - C) * (t*t)) * 3;
		var a = ((C - B*2 + A) * s + (D - C*2 + B) * t) * 6;
		double cross = CadPoint3.Cross(v, a).Length;
		return v.LengthSquared < 1e-12 ? 0 : cross < 1e-10 ? double.PositiveInfinity : v.LengthSquared * v.Length / cross;
	}
}

internal sealed class RunnerDraft(CadMate mate, CadPart part)
{
	internal CadMate Mate { get; } = mate;
	internal CadPart Part { get; } = part;
	internal CadFrame? ExtensionFrame { get; init; }
	internal bool IsExtension => ExtensionFrame.HasValue;
	internal CadFrame Frame => ExtensionFrame ?? Mate.LocalFrame.Value.Transformed(Part.Transform);
	internal double MinimumBendRadius;
	internal double Loft => !IsExtension && Mate.Topology.Value.Kind == CadTopologyKind.ClosedProfile ? LoftLength : 0;
	internal double LoftLength = 30, Diameter = 42.4, Wall = 2;
	internal CadPoint3 Start => Frame.Origin + Frame.Tangent * Loft;
	internal readonly List<CadPoint3> Points = new();
	internal readonly List<CubicSpan> Spans = new();
	internal readonly List<double> ExtensionRadii = new();
	internal CadPoint3? Cursor;
	internal PortOutline Opening { get; init; }
	// An existing loft can have a different wall at the flange and at the pipe.
	internal double? EvaluatedOpeningWall;
	internal int Plane = 1;
	internal CadPoint3 Anchor => Points.Count == 0 ? Start : Points[^1];
	internal CadPoint3 PlaneNormal => Plane switch { 0 => new(0,0,1), 1 => new(0,1,0), _ => new(1,0,0) };
	internal bool Place()
	{
		if (Cursor is not { } p || !p.IsFinite || (p - Anchor).Length < 0.1) return false;
		Points.Add(p);
		Cursor = null;
		return true;
	}

	internal void Flip()
	{
		var f = Frame;
		for (int i = 0; i < Points.Count; i++)
			Points[i] -= f.Tangent * (2 * CadPoint3.Dot(Points[i] - f.Origin, f.Tangent));
		Mate.Flip();
		Cursor = null;
	}

	internal void Smooth(bool includeCursor)
	{
		Spans.Clear();
		ExtensionRadii.Clear();
		bool useCursor = includeCursor && Cursor.HasValue && (Cursor.Value - Anchor).Length >= 0.1;
		int count = Points.Count + (useCursor ? 1 : 0);
		var start = Start;
		var tangent = Frame.Tangent;
		for (int i = 0; i < count; i++)
		{
			var end = i < Points.Count ? Points[i] : Cursor.Value;
			var chord = end - start;
			if (chord.Length < 0.1) { Spans.Clear(); ExtensionRadii.Clear(); return; }
			var exit = chord.Normalized();
			if (i + 1 < count)
			{
				var next = (i + 1 < Points.Count ? Points[i+1] : Cursor.Value) - end;
				if (next.Length < 0.1) { Spans.Clear(); ExtensionRadii.Clear(); return; }
				var sum = exit + next.Normalized();
				if (sum.Length > 1e-6) exit = sum.Normalized();
			}
			double handle = chord.Length / 3;
			var span = new CubicSpan(start, start + tangent * handle, end - exit * handle, end);
			var required=Math.Max(MinimumBendRadius,Diameter/2);
			double minimum = span.MinimumRadius();
			if (minimum <= required)
			{
				span = CurveFitSolver.Fit(span,required,tangent,exit,i==count-1);
				minimum = span.MinimumRadius();
			}
			if (IsExtension) ExtensionRadii.Add(minimum);
			Spans.Add(span);
			start = end;
			tangent = exit;
		}
	}
}
