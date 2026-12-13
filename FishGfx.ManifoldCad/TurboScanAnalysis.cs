using System.Numerics;
using FishGfx.Cad;
using FishGfx.Graphics;

namespace FishGfx.ManifoldCad;

internal sealed class TurboScanAnalysis : IDisposable
{
	internal sealed record Hits(Guid Id,int[] Counts,Vertex3[] Points,Vector3 Center,bool Preview);
	internal sealed record Cell(Vector3 Center,Vector3[] Points);
	internal sealed record Samples(Cell[] Cells,float Radius,int Length)
	{
		internal static Samples Build(Vector3[] points,float scale)
		{
			// Rigid changes of scan alignment preserve the diameter of a cell.
			const float pitch=24;
			var bins=points.GroupBy(p=>
			{
				Vector3 v=p*(scale/pitch);
				return new Vector3(MathF.Floor(v.X),MathF.Floor(v.Y),MathF.Floor(v.Z));
			});
			return new(bins.Select(g=>new Cell((g.Key+new Vector3(.5f))*(pitch/scale),g.ToArray())).ToArray(),
				pitch*.867f,points.Length);
		}
	}
	internal sealed record Request(long Epoch,Samples Samples,Matrix4x4 Model,TurboPlacement[] Poses)
	{
		internal bool Matches(Request other) => other!=null && Epoch==other.Epoch && Samples==other.Samples &&
			Model==other.Model && Poses.AsSpan().SequenceEqual(other.Poses);
	}

	internal static Hits Measure(TurboPlacement pose,Samples samples,Matrix4x4 model,CancellationToken token,int stride=1)
	{
		var inv=new Matrix4x4[5];
		for(int i=0;i<5;i++) Matrix4x4.Invert(pose.Matrix(i),out inv[i]);
		var parts=TurboModelDefinition.All.Value;
		var counts=new int[4];
		var points=new List<Vertex3>();
		Vector3 center=default;
		Span<int> candidates=stackalloc int[5];
		float rodLength=(float)pose.RodLength;
		foreach(var cell in samples.Cells)
		{
			token.ThrowIfCancellationRequested();
			var middle=Vector3.Transform(cell.Center,model);
			int n=0;
			for(int i=0;i<5;i++)
			{
				if(!pose.Shows(i)) continue;
				var q=Vector3.Transform(middle,inv[i]);
				if(i==4)
				{
					float r=samples.Radius;
					if(q.Z*rodLength < -r || (q.Z-1)*rodLength>r || q.X*q.X+q.Y*q.Y>(r+4)*(r+4)) continue;
				}
				else if(!parts[i].Intersects(q,samples.Radius)) continue;
				candidates[n++]=i;
			}
			if(n==0) continue;
			for(int k=0;k<cell.Points.Length;k+=stride)
			{
				var p=Vector3.Transform(cell.Points[k],model);
				bool any=false;
				for(int j=0;j<n;j++)
				{
					int i=candidates[j];
					var q=Vector3.Transform(p,inv[i]);
					bool inside=i==4 ? q.Z>=0 && q.Z<=1 && q.X*q.X+q.Y*q.Y<=16 : parts[i].Contains(q);
					if(!inside) continue;
					counts[Math.Min(i,3)]++;
					any=true;
					if(i==3) break;
				}
				if(!any) continue;
				points.Add(new Vertex3(p,new Color(255,66,73)));
				center+=p;
			}
		}
		return new(pose.Id,counts,points.ToArray(),center/Math.Max(1,points.Count),stride>1);
	}

	// Keep a sparse, pose-correct overlay while the detailed worker is catching up.
	private Request preview;
	private Hits[] sparse;
	private Hits[] Preview(Request request)
	{
		if(request.Matches(preview)) return sparse;
		preview=request;
		int stride=Math.Max(8,request.Samples.Length/18000);
		sparse=request.Poses.Select(p=>Measure(p,request.Samples,request.Model,default,stride)).ToArray();
		return sparse;
	}

	private Request active;
	private Task<Hits[]> job;
	private CancellationTokenSource cancel;
	private long started;
	internal string Error { get; private set; }

	internal Hits[] Update(Request request)
	{
		if(request==null)
		{
			Dispose();
			return [];
		}
		if(request.Matches(active))
		{
			if(job.IsFaulted) Error=job.Exception.GetBaseException().Message;
			return job.IsCompletedSuccessfully ? job.Result : Preview(request);
		}
		// During motion never present a completed check for an older pose.
		if(active!=null && Environment.TickCount64-started<55) return Preview(request);
		Dispose();
		active=request;
		started=Environment.TickCount64;
		cancel=new();
		var token=cancel.Token;
		job=Task.Run(()=>request.Poses.Select(p=>Measure(p,request.Samples,request.Model,token)).ToArray(),token);
		return Preview(request);
	}

	public void Dispose()
	{
		cancel?.Cancel();
		cancel?.Dispose();
		if(job!=null) _=job.ContinueWith(t=>{_=t.Exception;},TaskContinuationOptions.OnlyOnFaulted);
		cancel=null;
		job=null;
		active=null;
		preview=null;
		sparse=null;
		Error=null;
	}
}

internal sealed partial class ManifoldCadApplication
{
	private readonly TurboScanAnalysis turboScan=new();
	private string turboStatus;
	private void UpdateTurboAnalysis()
	{
		var scan=viewport.Reference;
		turboStatus=null;
		TurboScanAnalysis.Request request=null;
		if(viewport.Turbos.Length==0) turboStatus="Turbo hidden";
		else if(loadingScan!=null) turboStatus="Loading scan...";
		else if(scan is not {Usable:true}) turboStatus="Scan unavailable";
		else if(!scan.State.Visible) turboStatus="Scan hidden";
		else
		{
			var task=scan.TurboSamples();
			if(task.IsCompletedSuccessfully) request=new(projectEpoch,task.Result,scan.Model,viewport.Turbos);
			else turboStatus=task.IsFaulted?"Sampling failed":"Indexing scan...";
		}
		viewport.TurboHits=turboScan.Update(request);
		if(turboScan.Error!=null) turboStatus="Scan analysis failed";
	}
	private string[] TurboNotes(TurboPlacement p)
	{
		var h=viewport.TurboHits.FirstOrDefault(x=>x.Id==p.Id);
		string status=!p.Settings.Visible?"Turbo hidden":turboStatus??(h==null?"Updating scan overlaps...":
			viewport.Reference.State.Calibrated?"Estimated scan overlaps":"UNCALIBRATED - approximate hits");
		if(h==null) return [status,"",""];
		if(h.Preview) status=viewport.Reference.State.Calibrated?"Live subset - refining":"UNCALIBRATED - live subset";
		else if(h.Points.Length==0 && p.Settings.Parts!=0) status="No sampled overlap detected";
		var c=h.Counts;
		string Count(int i)=>p.Shows(i)?c[i].ToString("N0"):"hidden";
		return [status,$"Turbine {Count(0)}   Bearing {Count(1)}",
			$"Compressor {Count(2)}   IWG {Count(3)}"];
	}
	private void ShowTurboHits(TurboPlacement p)
	{
		if(viewport.TurboHits.FirstOrDefault(h=>h.Id==p.Id) is not {} hits)
		{ ui.SetStatus(turboStatus??"Waiting for scan results."); return; }
		if(hits.Preview){ui.SetStatus("Refining scan overlaps...");return;}
		if(hits.Points.Length==0){ui.SetStatus("No sampled overlap detected. Scan coverage may be incomplete.");return;}
		StoreTurbo(p,p.Settings with {Highlight=true});
		viewport.CenterHits(hits.Center);
	}
}
