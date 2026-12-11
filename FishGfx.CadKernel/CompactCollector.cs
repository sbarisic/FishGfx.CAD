namespace FishGfx.Cad;

// Ace Race Parts 27160 mating profile, dimensions in mm relative to the seal.
// https://www.aceraceparts.com/cdn/shop/files/27160_Dim.png
internal static class G25Flange
{
	internal const double Bore = 54, Neck = 63.4, Diameter = 76.2, Pilot = 60;
	internal const double Projection = 1, Back = 17.2 - Projection, Apex = 4.1;
	internal static readonly double Shoulder = Apex + (Diameter-Neck)/2 * Math.Tan(20*Math.PI/180);
}

// Compact collector coordinates are relative to the open outlet, with X along flow.
internal static class CompactCollector
{
	// Contract through the lobes as well as through the round transition.
	private static double JoinArea(CadCollectorSystem system) => system.HasG25
		? 0.70 * system.InletArea + 0.30 * system.OutletArea : system.InletArea;

	internal static double JoinRing(CadCollectorSystem system) =>
		(system.HasG25 ? 0.32 : 0.44) * Math.Sqrt(JoinArea(system)/Math.PI);

	// Lobe center and radius changes over the first third of the downstream
	// blend. Continue the taper across the seam instead of flattening twice.
	internal static (double Center, double Radius) JoinHandle(int count, double ring) =>
		(-0.4*ring, Math.Max(0,4-count)*0.16*ring);

	// Each lobe contributes a circular arc between the bisectors of its adjacent
	// inlets. Integrate the arc and its triangle, then match the combined area.
	internal static double JoinBore(CadCollectorSystem system)
	{
		int count = system.Inlets.Count;
		double alpha = Math.PI / count, d = JoinRing(system);
		double target = JoinArea(system) / count;
		double low = d, high = Math.Sqrt(target*count/Math.PI);
		for (int i = 0; i < 40; ++i)
		{
			double radius = (low + high) / 2;
			double angle = alpha + Math.Asin(d * Math.Sin(alpha) / radius);
			double sector = radius * radius * angle + d * radius * Math.Sin(angle);
			if (sector < target) low = radius;
			else high = radius;
		}
		return (low + high) / 2;
	}

	internal static void Pack(CadCollectorSystem system, IReadOnlyList<RunnerSectionProfile> profiles,
		IReadOnlyList<CadFrame> tips = null, bool addedEnd = false)
	{
		int n = system.Inlets.Count;
		if (profiles.Count != n || n < 2) throw new ArgumentException("Each inlet needs a runner profile.");
		system.OutletProfile = CadCollectorSystem.AreaPreservingOutletProfile(profiles, system.OutletProfile.WallThicknessMillimetres);
		double length = system.AutoLength ? system.OutletProfile.OuterDiameterMillimetres : system.MergeLength;
		if (!double.IsFinite(length) || length <= 0 || !double.IsFinite(system.InletClearance) || system.InletClearance <= 0)
			throw new ArgumentException("Merge length and clearance must be positive.");
		double back = system.OutletKind == CollectorOutletKind.GarrettG25 ? G25Flange.Back : 0;
		if (length <= back + 1e-3)
			throw new ArgumentException("The G25 merge must be longer than the 16.2 mm flange body.");
		if (tips == null)
		{
			var outlet = system.OutletFrame;
			system.OutletFrame = new(outlet.Origin + outlet.Tangent*(length + system.Inlets[0].LocalFrame.Origin.X),
				outlet.Tangent, outlet.Normal);
		}
		system.MergeLength = length;
		system.OutletTransitionSetback = back + 0.46 * (length - back);
		system.BranchEndHandleLength = length / 3;
		system.CompactRadial = true;
		CadPoint3[] directions = new CadPoint3[n];
		if (tips != null)
		{
			var center = tips.Aggregate(CadPoint3.Zero, (sum, p) => sum + p.Origin) / n;
			var axis = tips.Aggregate(CadPoint3.Zero, (sum, p) => sum + p.Tangent);
			if (axis.LengthSquared < 1e-10) axis = tips[0].Tangent;
			var normal = tips.Aggregate(CadPoint3.Zero, (sum, p) => sum + p.Normal);
			var frame = new CadFrame(center,axis,normal);
			// A straight/bend-only graph needs room for its newly inserted connector.
			double lead = addedEnd
				? tips.Max(t => CadPoint3.Dot(t.Origin - center, frame.Tangent)) + length
				: 0;
			system.OutletFrame = new(center + frame.Tangent * (length + lead), frame.Tangent, frame.Normal);
			for (int i = 0; i < n; ++i)
			{
				double a = (i + (n == 4 ? 0.5 : 0)) * Math.Tau / n;
				directions[i] = new(0,Math.Cos(a),Math.Sin(a));
			}
			var local = tips.Select(t => frame.InverseTransformPoint(t.Origin)).ToArray();
			directions = Assign(local, directions);
		}
		else
		{
			for (int i = 0; i < n; ++i)
				directions[i] = (system.Inlets[i].LocalFrame.Origin with { X = 0 }).Normalized();
		}
		double ring = 0;
		for (int i = 0; i < n; i++)
		for (int j = 0; j < i; j++)
		{
			double spacing = profiles[i].ApproximateOuterRadiusMillimetres +
				profiles[j].ApproximateOuterRadiusMillimetres + system.InletClearance;
			ring = Math.Max(ring, spacing / (directions[i] - directions[j]).Length);
		}
		for (int i = 0; i < n; i++)
		{
			var inlet = system.Inlets[i];
			var radial = directions[i];
			inlet.LocalFrame = new(new CadPoint3(-length,0,0) + radial * ring, new(1,0,0), radial);
			inlet.BranchOuterRadiusMillimetres = profiles[i].ApproximateOuterRadiusMillimetres;
			inlet.BranchStartHandleLength = length / 3;
			inlet.MergeStation = 0.5;
			inlet.BranchPath = null;
		}
	}

	// Minimum-cost assignment of runner tips to ring slots (Hungarian algorithm).
	private static CadPoint3[] Assign(CadPoint3[] tips, CadPoint3[] slots)
	{
		int n = slots.Length;
		var u = new double[n+1];
		var v = new double[n+1];
		var match = new int[n+1];
		var previous = new int[n+1];
		for (int i = 1; i <= n; i++)
		{
			match[0] = i;
			int j = 0;
			var distance = Enumerable.Repeat(double.PositiveInfinity,n+1).ToArray();
			var seen = new bool[n+1];
			do
			{
				seen[j] = true;
				int row = match[j], next = 0;
				double delta = double.PositiveInfinity;
				for (int k = 1; k <= n; k++)
				{
					if (seen[k]) continue;
					double cost = -CadPoint3.Dot(tips[row-1], slots[k-1]) - u[row] - v[k];
					if (cost < distance[k]) { distance[k] = cost; previous[k] = j; }
					if (distance[k] < delta) { delta = distance[k]; next = k; }
				}
				for (int k = 0; k <= n; k++)
					if (seen[k]) { u[match[k]] += delta; v[k] -= delta; }
					else distance[k] -= delta;
				j = next;
			} while (match[j] != 0);
			do { match[j] = match[previous[j]]; j = previous[j]; } while (j != 0);
		}
		var result = new CadPoint3[n];
		for (int i = 1; i <= n; i++) result[match[i]-1] = slots[i-1];
		return result;
	}
}
