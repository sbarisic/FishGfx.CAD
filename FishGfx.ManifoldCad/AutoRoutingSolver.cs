using FishGfx.Cad;
using System.Numerics;
using static FishGfx.ManifoldCad.RunnerClearanceService;

namespace FishGfx.ManifoldCad;

internal enum RoutingMode { Shortest, EqualLength }

internal sealed record RoutingRequest(CadCollectorSystem System, RoutePort[] Ports, CurveSettings Settings,
	Route[] Obstacles, Surface[] Surfaces, double[] Bores = null, RoutingMode Mode = RoutingMode.Shortest);
internal sealed record PipePath(int Slot, CubicSpan[] Spans, double Length, double Radius, Route Tube);
internal sealed record RoutingResult(PipePath[] Pipes, double? Target, ClearanceHit Clearance, bool Matched)
{
	internal RunnerTuneResult[] Tuning { get; init; }
	internal string Diagnostic { get; init; }
	internal double Total => Pipes.Sum(p => p.Length);
	internal double Spread => Pipes.Max(p => p.Length) - Pipes.Min(p => p.Length);
}

internal sealed partial class AutoRoutingSolver(RoutingRequest request, CancellationToken token)
{
	private sealed record Seed(Func<double, CubicSpan[]> Family, double Height, double Length, double Radius);
	private readonly Dictionary<(int Port,int Slot), List<Seed>> seeds = new();
	private readonly CadFrame[] ends = request.System.Inlets.Select(request.System.GetWorldInletFrame).ToArray();
	private readonly RoutePort[] ports = request.Ports;
	private readonly CurveSettings settings = request.Settings;
	private Surface[] walls;
	private string limit = "Bend radius or endpoint direction";

	internal static Surface[] Obstacles(Surface[] surfaces,Guid owner,ReferenceMeshState scan) =>
		surfaces.Where(s => s.Collector != owner && (s.Label != "Scan" || scan is { Visible:true, Calibrated:true })).ToArray();

	private Surface CollectorWall(CadCollectorSystem system, double[] bores)
	{
		var vertices = new List<CadMeshVertex>();
		var indices = new List<uint>();
		var faces = new List<CadFaceRange>();
		CompactCollectorMesh.Append(system,system.OutletFrame,bores,vertices,indices,faces);
		token.ThrowIfCancellationRequested();
		foreach (var surface in request.Surfaces)
		{
			if (!Matrix4x4.Invert(surface.Transform,out var inverse)) continue;
			float scale = Vector3.TransformNormal(Vector3.UnitX,surface.Transform).Length();
			if (scale < 1e-9) continue;
			// Test the placed body too. The fixed outlet cannot move out of an
			// obstacle during the pipe search. This is a preview-mesh test.
			var points = vertices.Select(v => Vector3.Transform(new Vector3(v.X,v.Y,v.Z),inverse)).ToArray();
			for (int k = 0; k < indices.Count; k += 3)
			{
				if ((k & 255) == 0) token.ThrowIfCancellationRequested();
				for (int e = 0; e < 3; e++)
				{
					var start = points[indices[k+e]];
					var delta = points[indices[k+(e+1)%3]]-start;
					if (surface.Bvh.Crosses(start,delta) || settings.Clearance > 0 &&
						surface.Bvh.Nearest(start,(float)(settings.Clearance/scale),out _))
						throw new InvalidOperationException($"Collector conflicts with {surface.Label}. Move the outlet.");
				}
			}
		}
		return new("Collector", new(new CadTessellation { Vertices = vertices.ToArray(),
			Indices = indices.ToArray(), Faces = faces.ToArray() },token), null, system.Id, Matrix4x4.Identity);
	}

	private Route SamplePipe(RoutePort port, CubicSpan[] spans, int steps)
	{
		var segments = new List<Segment>();
		var a = port.Start.Origin - port.Start.Tangent * port.Loft;
		double length = 0;
		void Add(CadPoint3 b)
		{
			double size = (b-a).Length;
			if (size > 1e-8) segments.Add(new(port.Id,a,b,port.Radius,length,size));
			length += size;
			a = b;
		}
		Add(port.Start.Origin);
		foreach (var s in spans)
			for (int i = 1; i <= steps; i++) Add(s.At((double)i / steps));
		return new(port.Id,port.Part,request.System.Id,segments.ToArray());
	}

	// For a requested arch, prefer a broad crest to a tight hairpin.
	// Keep tighter alternatives available if space is limited.
	private double PreferredRadius(int i) => ports[i].Radius*(ports[i].ArchHeight > 0 ? 1.5 : 1.05);
	private double RouteCost(int i,double length,double radius) => ports[i].ArchHeight > 0
		? length + 2*Math.Max(0,PreferredRadius(i)-radius) : length;

	private double Required(int i) => Math.Max(ports[i].Radius, settings.MinimumRadius);
	private static double Length(CubicSpan[] spans, double tolerance) =>
		spans.Sum(s => RunnerLength.ArcLength(s, tolerance));

	private bool Locks(int i, CubicSpan[] spans)
	{
		var p = ports[i];
		if (p.Frozen) return spans.SequenceEqual(p.Previous);
		if (!p.Protected) return true;
		if (spans.Length != p.Previous.Length) return false;
		for (int j = 0; j < spans.Length; j++)
		{
			var rule = p.Rules[j];
			var s = spans[j];
			var old = p.Previous[j];
			if (CurveConstraintSolver.Mask(s.D-old.D,rule.LockedAxes).Length > 1e-5 ||
				rule.TangentLocked && ((s.C-s.D)-(old.C-old.D)).Length > 1e-5 ||
				rule.LockedLength > 0 && Math.Abs(RunnerLength.ArcLength(s)-rule.LockedLength) > 0.001) return false;
		}
		return true;
	}

	private List<Seed> Generate(int i, int j)
	{
		var port = ports[i];
		var bank = new List<Seed>();
		bool existing = port.Previous != null;
		double required = Required(i);
		if (port.Frozen)
		{
			if (port.Previous is not { Length:>0 } fixedPath ||
				(fixedPath[0].A-port.Start.Origin).Length>1e-5 ||
				(fixedPath[^1].D-ends[j].Origin).Length>1e-5 ||
				(fixedPath[^1].D-fixedPath[^1].C).Length<1e-6 ||
				CadPoint3.Dot((fixedPath[^1].D-fixedPath[^1].C).Normalized(),ends[j].Tangent)<1-1e-10)
				throw new InvalidOperationException($"Runner {i+1} is locked. Restore the outlet pose or unlock this runner.");
			bank.Add(new(_=>fixedPath,0,port.Loft+Length(fixedPath,0.001),fixedPath.Min(s=>s.MinimumRadius())));
			return bank;
		}
		if (port.ArchHeight > 0)
		{
			if (port.Protected) throw new InvalidOperationException($"Unlock runner {i+1} before adding an arch.");
			foreach (var spans in RunnerPathGenerator.Arches(port,ends[j],request.System.OutletFrame.Tangent))
			{
				token.ThrowIfCancellationRequested();
				double radius = spans.Min(s => s.MinimumRadius(16,required));
				if (radius > required) bank.Add(new(_ => spans,0,port.Loft+Length(spans,0.12),radius));
			}
			return bank;
		}
		double reach = Math.Clamp((port.Start.Origin - ends[j].Origin).Length, 120, 600);
		foreach (var family in RunnerPathGenerator.Families(port, ends[j]))
		{
			token.ThrowIfCancellationRequested();
			for (int step = existing ? -4 : 0; step <= 14; step++)
			{
				double h = reach * step / 14;
				var spans = family(h);
				if (spans.Length == 0 || !Locks(i,spans)) continue;
				double radius = spans.Min(s => s.MinimumRadius(16,required));
				if (radius <= required) continue;
				double length = port.Loft + Length(spans,0.12);
				bank.Add(new(family,h,length,radius));
			}
			existing = false;
		}
		return bank;
	}

	private IEnumerable<Seed> Biarcs(int i, int j)
	{
		var port = ports[i];
		if (port.Protected || port.ArchHeight > 0) yield break;
		double required = Required(i);
		foreach (var spans in RunnerPathGenerator.Biarcs(port.Start,ends[j]))
		{
			token.ThrowIfCancellationRequested();
			double radius = spans.Min(s => s.MinimumRadius(16,required));
			if (radius > required) yield return new(_ => spans,0,port.Loft+Length(spans,0.12),radius);
		}
	}

	// Locate a nearby point on the same continuous family. The final length
	// uses tighter arc bounds than the coarse ranking pass.
	private PipePath Fit(int i, int j, Seed seed, double? goal)
	{
		token.ThrowIfCancellationRequested();
		var p = ports[i];
		var spans = goal is double target ? RunnerLengthOptimizer.FitFamily(seed.Family,seed.Height,
			seed.Length-p.Loft,target-p.Loft,settings.Tolerance) : seed.Family(seed.Height);
		return CheckPath(i,j,spans,goal);
	}

	private PipePath CheckPath(int i, int j, CubicSpan[] spans, double? goal)
	{
		var p = ports[i];
		if (spans.Length == 0 || CadPoint3.Dot(spans[0].B-spans[0].A,p.Start.Tangent) <= 1e-6 ||
			CadPoint3.Dot(spans[^1].D-spans[^1].C,ends[j].Tangent) <= 1e-6) return null;
		double radius = spans.Min(s => s.MinimumRadius(40,Required(i)));
		if (radius <= Required(i) || !Locks(i,spans)) return null;
		double length = p.Loft + Length(spans,0.0005);
		if (goal is double target && Math.Abs(length-target) > settings.Tolerance) return null;
		var tube = SamplePipe(p,spans,14);
		var hit = Measure(tube,request.Obstacles,walls,false,settings.Clearance + 0.1);
		if (hit.Gap < settings.Clearance)
		{
			limit = $"{hit.Object} clearance at port {i+1}";
			return null;
		}
		return new(j,spans,length,radius,tube);
	}

	private static bool Conflict(Route a, Route b, double clearance)
	{
		foreach (var x in a.Segments)
		foreach (var y in b.Segments)
		{
			double distance = x.Radius + y.Radius + clearance;
			if (Math.Min(x.A.X,x.B.X) > Math.Max(y.A.X,y.B.X) + distance ||
				Math.Min(y.A.X,y.B.X) > Math.Max(x.A.X,x.B.X) + distance ||
				Math.Min(x.A.Y,x.B.Y) > Math.Max(y.A.Y,y.B.Y) + distance ||
				Math.Min(y.A.Y,y.B.Y) > Math.Max(x.A.Y,x.B.Y) + distance ||
				Math.Min(x.A.Z,x.B.Z) > Math.Max(y.A.Z,y.B.Z) + distance ||
				Math.Min(y.A.Z,y.B.Z) > Math.Max(x.A.Z,x.B.Z) + distance) continue;
			var (p,q) = Closest(x.A,x.B,y.A,y.B);
			if ((p-q).LengthSquared < distance * distance) return true;
		}
		return false;
	}

	private bool ValidBends(int i, CubicSpan[] spans)
	{
		var frame = ports[i].Start;
		foreach (var s in spans)
		{
			if (NativeMethods.EvaluateCubic(new(frame),new(s.B),new(s.C),new(s.D),Required(i),out var result) != NativeStatus.Ok)
			{
				limit = $"Native bend check at port {i+1}";
				return false;
			}
			frame = result.Exit.ToManaged();
		}
		return true;
	}

	private RoutingResult Certify(PipePath[] pipes, double? target)
	{
		var closest = ClearanceHit.None;
		var refined = new List<Route>(request.Obstacles);
		for (int i = 0; i < pipes.Length; i++)
		{
			token.ThrowIfCancellationRequested();
			var pipe = pipes[i];
			if (!ValidBends(i,pipe.Spans)) return null;
			var tube = SamplePipe(ports[i],pipe.Spans,40);
			var hit = Measure(tube,refined,walls,true);
			if (hit.Gap < settings.Clearance) { limit = $"{hit.Object} clearance at port {i+1}"; return null; }
			if (hit.Gap < closest.Gap) closest = hit;
			refined.Add(tube);
		}
		return new(pipes,target,closest,target is not double goal || pipes.All(p => Math.Abs(p.Length-goal) <= settings.Tolerance));
	}

	// With the other runners held fixed, shorten each tangent arm toward the
	// feasible bend/clearance boundary. Keep the certified group as a fallback.
	private RoutingResult Shorten(RoutingResult initial)
	{
		var pipes = (PipePath[])initial.Pipes.Clone();
		for (int i = 0; i < pipes.Length; i++)
		{
			if (ports[i].Protected) continue;
			// Preserve a small sweep margin where the starting route has one.
			// Driving the inner bend almost to a cusp can invalidate the sewn
			// gas solid even when the centerline is certified.
			double radiusFloor = Math.Min(initial.Pipes[i].Radius,PreferredRadius(i));
			var others = Enumerable.Range(0,pipes.Length).Where(k => k != i)
				.Select(k => SamplePipe(ports[k],pipes[k].Spans,40)).Concat(request.Obstacles).ToArray();
			for (double fraction = 0.4; fraction >= 0.0125; fraction *= 0.5)
			for (int arm = 0; arm < 2*pipes[i].Spans.Length; arm++)
			{
				token.ThrowIfCancellationRequested();
				var pipe = pipes[i];
				var spans = (CubicSpan[])pipe.Spans.Clone();
				int k = arm/2;
				var s = spans[k];
				spans[k] = arm%2 == 0 ? s with { B = CadPoint3.Lerp(s.B,s.A,fraction) }
					: s with { C = CadPoint3.Lerp(s.C,s.D,fraction) };
				var shorter = CheckPath(i,pipe.Slot,spans,null);
				if (shorter == null || shorter.Length >= pipe.Length-0.001) continue;
				if (shorter.Radius < radiusFloor) continue;
				var tube = SamplePipe(ports[i],spans,40);
				if (ValidBends(i,spans) && Measure(tube,others,walls,true,settings.Clearance+0.1).Gap >= settings.Clearance)
					pipes[i] = shorter;
			}
		}
		return Certify(pipes,null) ?? initial;
	}

	private RoutingResult Search(int[][] assignments, double? target, bool equal, bool widen = false, bool tight = false)
	{
		bool shortest = !target.HasValue;
		double spacing = widen && tight ? 0.75 : 3;
		var fitted = new Dictionary<(int,int),PipePath[]>();
		PipePath[] Options(int i, int j)
		{
			if (fitted.TryGetValue((i,j),out var cached)) return cached;
			var choices = new List<PipePath>();
			// A family's lowest arch can collide even when a slightly taller
			// one clears the collector. Keep alternatives for shortest routing.
			var bank = seeds[(i,j)];
			var candidates = tight ? bank.Concat(Biarcs(i,j)) : bank;
			var ranked = shortest
				? candidates.OrderBy(s => RouteCost(i,s.Length,s.Radius)).Take(widen ? 480 : 192)
				: bank.OrderBy(s => Math.Abs(s.Length-target.Value) + 60/s.Radius)
					.DistinctBy(s => s.Family).Take(64);
			foreach (var seed in ranked)
			{
				var option = Fit(i,j,seed,equal ? target : null);
				if (option == null && equal && Math.Abs(seed.Length-target.Value) <= settings.Tolerance)
					option = Fit(i,j,seed,null);
				if (equal && option != null && Math.Abs(option.Length-target.Value) > settings.Tolerance) continue;
				if (option == null) continue;
				var mid = option.Tube.Segments[option.Tube.Segments.Length/2].B;
				if (choices.Any(p => (p.Tube.Segments[p.Tube.Segments.Length/2].B - mid).Length < spacing)) continue;
				// One very short, uncertifiable bend can otherwise occupy every
				// finalist and exclude all valid alternatives for this port.
				if (shortest && !ValidBends(i,option.Spans)) continue;
				choices.Add(option);
				if (choices.Count == (widen ? 64 : shortest ? 20 : 14)) break;
			}
			return fitted[(i,j)] = choices.ToArray();
		}
		var conflicts = new Dictionary<(PipePath,PipePath),bool>();
		double separation = settings.Clearance + Math.Min(0.25, Math.Max(0,request.System.InletClearance-settings.Clearance)/2);
		bool Clashes(PipePath p, PipePath q)
		{
			if (!widen) return Conflict(p.Tube,q.Tube,separation);
			if (conflicts.TryGetValue((p,q),out bool clash)) return clash;
			token.ThrowIfCancellationRequested();
			return conflicts[(p,q)] = Conflict(p.Tube,q.Tube,settings.Clearance);
		}
		var finalists = new List<(PipePath[] Paths,double Score)>();
		foreach (var slots in assignments)
		{
			token.ThrowIfCancellationRequested();
			var beam = new List<(PipePath[] Paths,double Score)> { ([],0) };
			for (int i = 0; i < ports.Length; i++)
			{
				var next = new List<(PipePath[],double)>();
				foreach (var p in Options(i,slots[i]))
				foreach (var partial in beam)
				{
					if (partial.Paths.Any(q => Clashes(p,q))) continue;
					double cost = shortest ? RouteCost(i,p.Length,p.Radius) : Math.Abs(p.Length-target.Value) + 1/p.Radius + 0.003*p.Spans.Length;
					next.Add(([.. partial.Paths,p],partial.Score+cost));
				}
				beam = next.OrderBy(a => a.Item2).Take(widen ? 256 : 32).ToList();
				if (beam.Count == 0) break;
			}
			finalists.AddRange(beam.Take(widen ? 32 : 4));
		}
		foreach (var candidate in finalists.OrderBy(c => c.Score).Take(widen ? 80 : 12))
			if (Certify(candidate.Paths,target) is { } result) return result;
		return null;
	}

	internal RoutingResult Solve()
	{
		token.ThrowIfCancellationRequested();
		if (settings.Clearance > request.System.InletClearance + 1e-6)
			throw new InvalidOperationException("Increase the collector inlet gap to the required pipe clearance.");
		var assignments = PortAssignmentSolver.Enumerate(ports, ends);
		if (assignments.Length == 0) throw new InvalidOperationException("Conflicting inlet pins.");
		double bore = Math.Sqrt(request.System.InletArea / ports.Length / Math.PI);
		var bores = request.Bores ?? Enumerable.Repeat(bore,ports.Length).ToArray();
		// Different size tubes can trade places only with identical inlet
		// profiles. Repacking otherwise changes the user's inlet frames.
		var slotsById = request.System.Inlets.Select((s,i) => (s,i)).Where(x => x.s.Binding != null)
			.ToDictionary(x => x.s.Binding.RunnerId,x => x.i);
		assignments = assignments.Where(s => s.Select((j,i) =>
			Math.Abs(ports[i].Radius-request.System.Inlets[j].BranchOuterRadiusMillimetres) < 1e-6 &&
			(!slotsById.TryGetValue(ports[i].Id,out int old) || Math.Abs(bores[j]-bores[old]) < 1e-6)).All(ok => ok)).ToArray();
		if (assignments.Length == 0) throw new InvalidOperationException("The selected inlet does not match the pipe profile.");
		var collector = CollectorWall(request.System,bores);
		foreach (var obstacle in request.Obstacles)
			if (Measure(obstacle,[],[collector],true,settings.Clearance+0.01) is { Object:"Collector" } hit && hit.Gap < settings.Clearance)
				throw new InvalidOperationException("Collector conflicts with another runner. Move the outlet.");
		walls = [.. request.Surfaces,collector];
		foreach (var slots in assignments)
			for (int i = 0; i < ports.Length; i++)
				if (!seeds.ContainsKey((i,slots[i]))) seeds[(i,slots[i])] = Generate(i,slots[i]);
		if (request.Mode == RoutingMode.Shortest)
		{
			// With less than three pipe radii between the loft and an inlet,
			// try back-to-back bends before spending time widening the arch
			// search. Keep an arch-only pass so similar bends cannot crowd
			// out the alternatives needed to get around an adjacent pipe.
			bool compact = seeds.Keys.Any(pair => !ports[pair.Port].Protected &&
				(ports[pair.Port].Start.Origin-ends[pair.Slot].Origin).Length < 3*ports[pair.Port].Radius);
			var feasible = Search(assignments,null,false,tight:compact)
				?? Search(assignments,null,false,widen:true)
				?? Search(assignments,null,false,widen:true,tight:true);
			if (feasible == null && ports.Any(p => p.ArchHeight > 0))
				throw new InvalidOperationException("No clear arch found. Change Arch mm, allow inlet swaps or move the outlet.");
			if (feasible == null) throw new InvalidOperationException($"No complete route found. Check pipe spacing and locks. {limit}.");
			return Shorten(feasible);
		}
		assignments = assignments.Where(s => s.Select((j,i) => seeds[(i,j)].Count > 0).All(ok => ok)).ToArray();
		if (assignments.Length == 0) throw new InvalidOperationException("No route satisfies the bend radius and locked geometry.");
		double lower = assignments.Min(s => s.Select((j,i) => seeds[(i,j)].Min(seed => seed.Length)).Max());
		bool auto = settings.TargetLength == 0;
		double target = auto ? lower : settings.TargetLength;
		double increment = Math.Clamp(lower * 0.06, 10, 35);
		double low = lower;
		for (int pass = 0; pass < (auto ? 12 : 1); pass++)
		{
			if (Search(assignments,target,true) is { } best)
			{
				if (auto && pass > 0)
					for (int refine = 0; refine < 4; refine++)
					{
						double mid = (low+best.Target.Value)/2;
						if (Search(assignments,mid,true) is { } better) best = better;
						else low = mid;
					}
				return best;
			}
			low = target;
			target += increment;
		}
		return Search(assignments,auto ? lower : settings.TargetLength,false) ??
			throw new InvalidOperationException($"No complete route found. Check pipe spacing and locks. {limit}.");
	}
}
