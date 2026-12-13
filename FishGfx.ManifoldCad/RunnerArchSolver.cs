using FishGfx.Cad;

namespace FishGfx.ManifoldCad;

internal sealed record RunnerTuneResult(RunnerLengthIntent Intent, double Baseline, double Height, double Error);
internal sealed record RouteBaseline(RoutingResult Answer, RunnerClearanceService.Surface[] Walls);
internal sealed record LengthPreview(RouteBaseline Basis, RoutingResult Answer);

internal static class RunnerArchSolver
{
	internal sealed record Shape(CubicSpan[] Spans,double Height,double Score);

	// Lightweight quadrature for root finding only. CheckPath uses bounded arc lengths.
	private static double Estimate(CubicSpan[] spans)
	{
		double length = 0;
		foreach (var s in spans)
		{
			var p = s.A;
			var coarse = p;
			for (int k = 1; k <= 16; k++)
			{
				var q = s.At(k/16d);
				// Richardson extrapolation cancels the leading chord error.
				length += (q-p).Length * (4d/3);
				if ((k&1)==0)
				{
					length -= (q-coarse).Length/3;
					coarse=q;
				}
				p = q;
			}
		}
		return length;
	}

	internal static Func<double,CubicSpan[]> Raise(CubicSpan[] old,CadPoint3 up)
	{
		if (old.Length == 1)
		{
			var (left,right) = old[0].Split(0.5);
			old = [left,right];
		}
		return h =>
		{
			var result = new CubicSpan[old.Length];
			CadPoint3 offset = default;
			for (int i=0;i<old.Length;i++)
			{
				var s=old[i];
				var next=i==old.Length-1 ? default : up*(h*Math.Sin(Math.PI*(i+1)/old.Length));
				result[i]=new(s.A+offset,s.B+offset,s.C+next,s.D+next);
				offset=next;
			}
			return result;
		};
	}

	private static IEnumerable<Func<double,CubicSpan[]>> Forms(RoutePort port,CadFrame end,
		CadPoint3 outlet,PipePath basis,bool broad)
	{
		var up = RunnerPathGenerator.ArchAxis(port.Start,end,outlet);
		// Deform the existing low route first. Splitting a single span gives
		// small additions a smooth landing without changing either end frame.
		yield return Raise(basis.Spans,up);
		foreach (var form in RunnerPathGenerator.ArchForms(port,end,outlet,broad)) yield return form;
		var delta = end.Origin-port.Start.Origin;
		var side = CadPoint3.Cross(delta.Normalized(),up);
		foreach (var shift in new[] { 0,1,-1,2,-2 })
		foreach (var shoulder in new[] { 0.2,0.3,0.4 })
		foreach (var arm in new[] { 0.4,0.55,0.7 })
			yield return h =>
			{
				var lift = up*h+side*(shift*port.Radius);
				var a = new CadFrame(port.Start.Origin+delta*shoulder+lift,delta,up);
				var b = new CadFrame(end.Origin-delta*shoulder+lift,delta,up);
				return [RunnerPathGenerator.Connect(port.Start,a,arm),RunnerPathGenerator.Straight(a.Origin,b.Origin),
					RunnerPathGenerator.Connect(b,end,arm)];
			};
	}

	internal static IEnumerable<Shape> Find(RoutePort port,CadFrame end,CadPoint3 outlet,PipePath basis,
		double target,double required,double? manual,int direction,bool broad,CancellationToken token)
	{
		var options = new List<Shape>();
		double goal=target-port.Loft;
		void Consider(CubicSpan[] spans,double h)
		{
			double radius = spans.Min(s => s.MinimumRadius(20,required));
			if (radius <= required) return;
			double error = manual.HasValue ? 0 : Math.Abs(Estimate(spans)-goal);
			double score = error*20+Math.Max(0,required*1.5-radius)*2+0.02* Math.Abs(h)+0.1*spans.Length;
			options.Add(new(spans,h,score));
		}
		var forms=manual.HasValue ? RunnerPathGenerator.ArchForms(port,end,outlet) : Forms(port,end,outlet,basis,broad);
		foreach (var form in forms)
		{
			token.ThrowIfCancellationRequested();
			if (manual is double height)
			{
				Consider(form(height*direction),height*direction);
				continue;
			}
			double high=Math.Min(2000,Math.Max(30,goal*0.75));
			double h0=0, f0=Estimate(form(0))-goal;
			for (int i=1;i<=6;i++)
			{
				double h1=high*i*i/36;
				var spans=form(h1*direction);
				double f1=Estimate(spans)-goal;
				if (f0*f1<=0)
				{
					double a=h0,b=h1;
					for (int k=0;k<12;k++)
					{
						double m=(a+b)/2;
						if ((Estimate(form(m*direction))-goal)*f0>0) a=m;
						else b=m;
					}
					double h=(a+b)/2*direction;
					Consider(form(h),h);
				}
				else if (!broad && (Math.Abs(f1)<8 || i==6)) Consider(spans,h1*direction);
				h0=h1;
				f0=f1;
			}
		}
		return options.OrderBy(s=>s.Score);
	}
}

internal sealed partial class AutoRoutingSolver
{
	private sealed record Choice(PipePath Pipe,double Height,double Cost);

	// Solve all zero-offset routes together once. Only length edits can reuse
	// this immutable result. Pose, locks, assignment and obstacle changes reset it.
	internal LengthPreview Tune(RunnerLengthIntent[] intents,RouteBaseline cached=null,
		int selected=-1,Action<string> progress=null)
	{
		if (request.Mode!=RoutingMode.Shortest || intents.Length!=ports.Length ||
			intents.Any(x=>!x.Valid)) throw new ArgumentException("Invalid length tuning request.");
		token.ThrowIfCancellationRequested();
		progress?.Invoke("Finding shortest paths");
		var basis=cached ?? new RouteBaseline(Solve(),walls);
		walls=basis.Walls;
		var paths=basis.Answer.Pipes;
		int n=paths.Length;
		var goals=paths.Select((p,i)=>p.Length+intents[i].Extra).ToArray();
		var original = new PipePath[n];
		for (int i=0;i<n;i++)
		{
			var p=ports[i];
			var end=ends[paths[i].Slot];
			if (p.Previous is { Length:>0 } prev && (prev[^1].D-end.Origin).Length<1e-5 &&
				(prev[0].A-p.Start.Origin).Length<1e-5 &&
				(prev[^1].D-prev[^1].C).Length>1e-8 && CadPoint3.Dot((prev[^1].D-prev[^1].C).Normalized(),end.Tangent)>1-1e-10)
				original[i]=CheckPath(i,paths[i].Slot,prev,null);
			if (intents[i].Locked && original[i]==null)
				throw new InvalidOperationException($"Runner {i+1} is locked. Restore its outlet position or unlock it.");
		}
		bool Active(int i)=>intents[i].Extra>0 || intents[i].ManualHeight.HasValue;
		var candidates=Enumerable.Range(0,n).Select(_=>new List<Choice>()).ToArray();
		double Error(int i,PipePath p)=>intents[i].Locked || intents[i].ManualHeight.HasValue || !Active(i) ? 0 : p.Length-goals[i];
		void Add(int i,PipePath p,double height,double cost)
		{
			if (p==null) return;
			double error=Math.Abs(Error(i,p));
			var options=candidates[i];
			double score=cost+10000*Math.Max(0,error-settings.Tolerance)+error;
			var mid=p.Tube.Segments[p.Tube.Segments.Length/2].B;
			if (options.Any(c=>c.Cost<=score && (c.Pipe.Tube.Segments[c.Pipe.Tube.Segments.Length/2].B-mid).Length<1)) return;
			if (ValidBends(i,p.Spans)) options.Add(new(p,height,score));
		}
		for (int i=0;i<n;i++)
		{
			if (intents[i].Locked || selected>=0 && selected!=i && original[i]!=null && Math.Abs(Error(i,original[i]))<=settings.Tolerance)
				Add(i,original[i],intents[i].ManualHeight??0,0);
			else if (!Active(i)) Add(i,paths[i],0,0);
			else if (ports[i].Protected) throw new InvalidOperationException($"Unlock the constrained sections on runner {i+1} before tuning.");
		}

		void FitArch(int i,int direction,bool broad)
		{
			if (!Active(i) || intents[i].Locked || ports[i].Protected) return;
			var found=RunnerArchSolver.Find(ports[i],ends[paths[i].Slot],request.System.OutletFrame.Tangent,paths[i],
				goals[i],Required(i),intents[i].ManualHeight,direction,broad,token);
			int start=candidates[i].Count;
			int checkedCount=0;
			foreach (var candidate in found)
			{
				token.ThrowIfCancellationRequested();
				if (++checkedCount>180 || candidates[i].Count-start>=20) break;
				var pipe=CheckPath(i,paths[i].Slot,candidate.Spans,null);
				if (pipe==null) continue;
				Add(i,pipe,candidate.Height,1+Math.Max(0,1.5*Required(i)-pipe.Radius)*2+(direction<0 ? 50 : 0));
			}
		}

		RoutingResult Best()
		{
			var beam=new List<(Choice[] Group,double Cost)> { ([],0) };
			for (int i=0;i<n;i++)
			{
				var next=new List<(Choice[] Group,double Cost)>();
				foreach (var c in candidates[i].OrderBy(p=>p.Cost))
				{
					token.ThrowIfCancellationRequested();
					foreach (var state in beam)
						if (!state.Group.Any(q=>Conflict(c.Pipe.Tube,q.Pipe.Tube,settings.Clearance)))
							next.Add(([..state.Group,c],state.Cost+c.Cost));
				}
				beam=next.OrderBy(s=>s.Cost).Take(128).ToList();
				if (beam.Count==0) return null;
			}
			foreach (var (group,_) in beam.Take(20))
			{
				var result=Certify(group.Select(c=>c.Pipe).ToArray(),null);
				if (result==null) continue;
				var info=group.Select((c,i)=>new RunnerTuneResult(!intents[i].Locked && intents[i].ManualHeight.HasValue && c.Pipe!=original[i]
					? intents[i] with { Extra=Math.Max(0,c.Pipe.Length-paths[i].Length) } : intents[i],
					paths[i].Length,c.Height,Error(i,c.Pipe))).ToArray();
				bool matched=info.All(t=>Math.Abs(t.Error)<=settings.Tolerance);
				return result with { Tuning=info,Matched=matched,Diagnostic=matched ? null : limit };
			}
			return null;
		}

		progress?.Invoke("Fitting runner lengths");
		for (int i=0;i<n;i++) if (candidates[i].Count==0) FitArch(i,1,false);
		var best=Best();
		if (best?.Matched==true) return new(basis,best);
		progress?.Invoke("Checking neighboring pipes");
		for (int i=0;i<n;i++)
		{
			if (intents[i].Locked) continue;
			if (Active(i)) { FitArch(i,1,true); continue; }
			Add(i,paths[i],0,10);
			if (ports[i].Protected) continue;
			int j=paths[i].Slot;
			if (!seeds.TryGetValue((i,j),out var bank)) seeds[(i,j)]=bank=Generate(i,j);
			foreach (var seed in bank.Concat(Biarcs(i,j)).OrderBy(s=>s.Length).Take(160))
			{
				if (candidates[i].Count>=24) break;
				Add(i,Fit(i,j,seed,null),0,20+seed.Length*0.01);
			}
		}
		best=Best() ?? best;
		if (best?.Matched==true) return new(basis,best);
		progress?.Invoke("Trying the opposite side");
		for (int i=0;i<n;i++) FitArch(i,-1,true);
		best=Best() ?? best;
		if (best?.Matched==true) return new(basis,best);
		for (int i=0;i<n;i++)
			if (!intents[i].Locked && intents[i].ManualHeight==null) Add(i,paths[i],0,30);
		best=Best() ?? best;
		if (best==null)
			throw new InvalidOperationException($"No clear arch found. {limit}. Change height or check locks.");
		return new(basis,best);
	}
}
