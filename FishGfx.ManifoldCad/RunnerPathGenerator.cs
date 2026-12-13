using FishGfx.Cad;

namespace FishGfx.ManifoldCad;

internal sealed record RoutePort(Guid Id, Guid Part, CadFrame Start, double Loft, double Radius,
	int? Pin = null, CubicSpan[] Previous = null, CurveRule[] Rules = null, double ArchHeight = 0, bool Frozen = false)
{
	internal bool Protected => Frozen || Rules?.Any(r => r.LockedAxes != 0 || r.TangentLocked || r.LockedLength > 0) == true;
}

internal static class PortAssignmentSolver
{
	// A full permutation search through four ports. Keep alternative partial
	// matchings for larger systems to avoid committing to one greedy order.
	internal static int[][] Enumerate(RoutePort[] ports, CadFrame[] ends)
	{
		var choices = new List<(int[] Slots, double Cost)> { ([], 0) };
		foreach (var p in ports)
		{
			var next = new List<(int[], double)>();
			foreach (var (slots, cost) in choices)
			for (int j = 0; j < ends.Length; j++)
			{
				if (slots.Contains(j) || p.Pin.HasValue && p.Pin != j ||
					!p.Pin.HasValue && ports.Any(other => other.Pin == j)) continue;
				var v = ends[j].Origin - p.Start.Origin;
				double distance = v.Length;
				double penalty = CadPoint3.Dot(v, p.Start.Tangent + ends[j].Tangent);
				next.Add(([.. slots, j], cost + distance - 0.1 * penalty));
			}
			choices = next.OrderBy(c => c.Item2).Take(64).ToList();
		}
		return choices.Select(c => c.Slots).ToArray();
	}
}

internal static class RunnerPathGenerator
{
	internal static CubicSpan Straight(CadPoint3 a, CadPoint3 b) =>
		new(a, CadPoint3.Lerp(a,b,1d/3), CadPoint3.Lerp(a,b,2d/3), b);

	internal static CubicSpan Connect(CadFrame from, CadFrame to, double factor = 0.45)
	{
		double arm = (to.Origin - from.Origin).Length * factor;
		return new(from.Origin, from.Origin + from.Tangent * arm, to.Origin - to.Tangent * arm, to.Origin);
	}

	// A raised runner passes through a crown above its chord. Project the
	// upstream collector direction into the chord's normal plane so the
	// height is measured in mm and does not change with the camera.
	internal static CadPoint3 ArchAxis(CadFrame start,CadFrame end,CadPoint3 outlet)
	{
		var chord = (end.Origin-start.Origin).Normalized();
		var up = chord*CadPoint3.Dot(outlet,chord)-outlet;
		return up.Length > 1e-5 ? up.Normalized() : new CadFrame(start.Origin,chord,start.Normal).Normal;
	}

	internal static IEnumerable<CubicSpan[]> Arches(RoutePort port,CadFrame end,CadPoint3 outlet)
	{
		foreach (var shape in ArchForms(port,end,outlet))
			yield return shape(port.ArchHeight);
	}

	internal static IEnumerable<Func<double,CubicSpan[]>> ArchForms(RoutePort port,CadFrame end,CadPoint3 outlet, bool broad = true)
	{
		var start = port.Start;
		var delta = end.Origin-start.Origin;
		if (delta.Length < 1e-4) yield break;
		var chord = delta.Normalized();
		var up = ArchAxis(start,end,outlet);
		var side = CadPoint3.Cross(chord,up);
		foreach (double bias in new[] { 0.5, 0.4, 0.6, 0.3, 0.7 })
		foreach (double shift in new[] { 0, 0.5, -0.5, 1, -1, 1.5, -1.5, 2, -2 })
		foreach (double tilt in new[] { 0, 0.35, -0.35, 0.7, -0.7 })
		{
			var basePoint = start.Origin+delta*bias+side*(shift*port.Radius);
			var tangent = (chord+side*tilt).Normalized();
			foreach (double first in new[] { 0.4, 0.5, 0.6, 0.7 })
			foreach (double last in new[] { 0.4, 0.5, 0.6, 0.7 })
			foreach (double factor in new[] { 0, 0.45, 0.6, 0.75 })
			{
				if (!broad && (bias is 0.3 or 0.7 || Math.Abs(shift) is 0.5 or 1.5 || Math.Abs(tilt)>0.4 ||
					first==0.7 || last==0.7 || factor is 0.45 or 0.75)) continue;
				yield return h =>
				{
					var center = basePoint+up*h;
					var crown = new CadFrame(center,tangent,up);
					var left = Connect(start,crown,first);
					var right = Connect(crown,end,last);
					if (factor == 0) return [left,right];
					var handle = tangent*(Math.Min((center-start.Origin).Length,(end.Origin-center).Length)*factor);
					return [left with { C = center-handle },right with { B = center+handle }];
				};
			}
		}
	}

	// Join two circular arcs with a common tangent. The ratio determines
	// how early the first arc turns away from the collector. This gives
	// close, offset inlets an approach that a single arch cannot provide.
	internal static IEnumerable<CubicSpan[]> Biarcs(CadFrame start, CadFrame end)
	{
		var a = start.Origin;
		var d = end.Origin;
		var u = start.Tangent;
		var v = end.Tangent;
		var delta = d-a;
		if (delta.Length < 1e-4) yield break;
		for (int step = -64; step <= 64; step++)
		{
			double ratio = Math.Pow(2,step/16d);
			double b = CadPoint3.Dot(delta,u+v*ratio);
			double k = 2*ratio*(1-CadPoint3.Dot(u,v));
			double divisor = b+Math.Sqrt(b*b+k*delta.LengthSquared);
			if (!(divisor > 1e-6)) continue;
			double first = delta.LengthSquared/divisor;
			double second = first*ratio;
			var tangent = (delta-u*first-v*second)/(first+second);
			var joint = a+(u+tangent)*first;
			if ((joint-a).Length < 1 || (joint-d).Length < 1) continue;
			var spans = new List<CubicSpan>(4);
			Arc(a,joint,u,tangent,first);
			Arc(joint,d,tangent,v,second);
			yield return spans.ToArray();

			// Each chord is distance * (incoming + outgoing). Split sharp
			// turns to keep the cubic approximation close to a circular bend.
			void Arc(CadPoint3 p,CadPoint3 q,CadPoint3 incoming,CadPoint3 outgoing,double distance)
			{
				double cosine = (incoming+outgoing).Length/2;
				double half = distance*cosine/(1+cosine);
				if (cosine < 0.8)
				{
					var mid = (incoming+outgoing).Normalized();
					var point = p+(incoming+mid)*half;
					Arc(p,point,incoming,mid,half);
					Arc(point,q,mid,outgoing,half);
					return;
				}
				double arm = 4*half/3;
				spans.Add(new(p,p+incoming*arm,q-outgoing*arm,q));
			}
		}
	}

	internal static IEnumerable<Func<double,CubicSpan[]>> Families(RoutePort port, CadFrame end)
	{
		var start = port.Start;
		var a = start.Origin;
		var d = end.Origin;
		var u = start.Tangent;
		var v = end.Tangent;
		double size = (d - a).Length;
		if (size < 1e-4) yield break;
		if (port.Previous is { Length: > 0 } previous)
		{
			// Start at the current shape. Stretch interior joints together,
			// carrying the handles so endpoint directions are invariant.
			var last = previous[^1];
			var delta = d - last.D;
			var direction = u - v;
			if (direction.Length < 0.1) direction = start.Normal;
			direction = direction.Normalized();
			yield return height =>
			{
				var spans = new CubicSpan[previous.Length];
				CadPoint3 shift = default;
				for (int i = 0; i < spans.Length; i++)
				{
					var rule = port.Rules?[i] ?? new();
					var s = previous[i];
					bool terminal = i == spans.Length - 1;
					var offset = terminal ? delta : CurveConstraintSolver.Mask(direction * height, ~rule.LockedAxes);
					var control = terminal ? d - v * (last.D - last.C).Length : s.C + offset;
					spans[i] = new(s.A + shift, s.B + shift, control, s.D + offset);
					shift = offset;
				}
				return spans;
			};
		}
		if (port.Protected)
		{
			// A fixed waypoint may still permit length changes. Explore
			// independent tangent lengths without rotating the joint.
			for (int j = 0; j < port.Previous.Length; j++)
			{
				int index = j;
				if (port.Rules[j].LockedLength > 0 || j > 0 && (port.Rules[j-1].TangentLocked ||
					port.Rules[j-1].Mode == CurveTangentMode.Mirrored)) continue;
				yield return h =>
				{
					var spans = (CubicSpan[])port.Previous.Clone();
					var last = spans[^1];
					spans[^1] = last with { D = d, C = d - v*(last.D-last.C).Length };
					var s = spans[index];
					var arm = s.B-s.A;
					spans[index] = s with { B = s.A + arm.Normalized() * Math.Max(0.01,h) };
					return spans;
				};
			}
			yield break;
		}
		yield return h => [Connect(start, end, 0.22 + h / size)];
		var chord = (d - a).Normalized();
		var up = u - v;
		up -= chord * CadPoint3.Dot(chord, up);
		if (up.Length < 0.01) up = new CadFrame(a, chord, start.Normal).Normal;
		up = up.Normalized();
		var side = CadPoint3.Cross(chord, up).Normalized();
		// Sweep an arch about the chord. The optional landing leg separates
		// adjacent inlets before the tubes begin to turn.
		foreach (double leg in new[] { 0, port.Radius * 1.65 })
		foreach (double angle in new[] { 0, 25, -25, 50, -50, 75, -75, 100, -100, 145, -145, 180 })
		{
			double theta = angle * Math.PI / 180;
			var lift = up * Math.Cos(theta) + side * Math.Sin(theta);
			var target = new CadFrame(d - v * leg, v, end.Normal);
			var across = target.Origin - a;
			if (across.Length < 1e-4) continue;
			foreach (double bias in new[] { 0.5, 0.32, 0.68 })
			{
				yield return h =>
				{
					var crown = new CadFrame(a + across * bias + lift * h, across, lift);
					var first = Connect(start, crown, 0.43);
					var last = Connect(crown, target, 0.43);
					return leg == 0 ? [first, last] : [first, last, Straight(target.Origin, d)];
				};
			}
			if (leg > 0) continue;
			yield return h =>
			{
				var f = new CadFrame(a + across * 0.28 + lift * h, across, lift);
				var g = new CadFrame(a + across * 0.72 - lift * h, across, lift);
				return [Connect(start, f), Connect(f,g), Connect(g,end)];
			};
			// Explicit bent departure and approach, also for return bends.
			yield return h =>
			{
				var p = a + u * (h * 0.65) + lift * (h * 0.35);
				var q = d - v * (h * 0.65) + lift * (h * 0.35);
				if ((p-q).Length < 1e-4 || h < 1e-4) return [];
				if ((q-a).LengthSquared < 1e-10 || (d-p).LengthSquared < 1e-10) return [];
				var f = new CadFrame(p, (q-a), lift);
				var g = new CadFrame(q, (d-p), lift);
				return [Connect(start,f), Connect(f,g), Connect(g,end)];
			};
		}
	}
}
