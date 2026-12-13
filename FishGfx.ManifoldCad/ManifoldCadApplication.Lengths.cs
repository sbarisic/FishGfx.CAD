using System.Numerics;
using FishGfx.Cad;
using FishGfx.Graphics;

namespace FishGfx.ManifoldCad;

internal sealed partial class ManifoldCadApplication
{
	private RunnerLength CurrentLength(CadRunner runner)
	{
		if (!evaluations.TryGetValue(runner.Id, out var result) || result.EditRevision != runner.EditRevision)
			return default;
		if (result.GenerationStamp.OwnerKind == CadGenerationOwnerKind.CollectorSystem &&
			!project.CollectorSystems.Any(c => c.GenerationStamp == result.GenerationStamp)) return default;
		if (curveSession?.Original.Id==runner.Id && curveDrag!=null && viewport.Dragging==curveDrag)
			return new(RunnerLengthOptimizer.Length(curveSession,curveSession.Current),true,curveDrag.IsInvalid);
		return RunnerLength.Measure(result, viewport.Dragging, runner.Id == extensionRunner ? builder.Draft : null);
	}

	private static readonly Vector3[] RunnerPalette = [new(64,215,250),new(130,236,133),new(198,146,255),new(250,156,102),new(255,209,94),new(250,133,173)];
	private readonly List<(CadRect Rect,int Index)> lengthRows = new();
	private bool lengthsCollapsed;
	private int firstRunner, menuRunner, lastRunnerClick=-1;
	private long runnerClickTime;
	private static readonly string[] runnerActions=["Tune length","Frame runner","Isolate runner","Edit curve","Toggle route lock"];

	private void RouteRows(float h)
	{
		lengthRows.Clear();
		var r=builder.Routing;
		if (ui.ModelOpen || ui.ReferenceOpen || viewport.EditingScan || builder.Draft!=null || Reviewing ||
			r!=null && r.Layout==null || r==null && builder.Tool is not (BuildTool.Select or BuildTool.Move or BuildTool.CurveEdit)) return;
		int count=r?.Sources.Count??project.Runners.Count;
		if (count==0) return;
		float y=h-123;
		lengthRows.Add((new(15,y,300,26),-1));
		if (lengthsCollapsed) return;
		int visible=Math.Min(count, Math.Max(1,(int)((y-HudBottom-161)/28)));
		firstRunner=Math.Clamp(firstRunner,0,count-visible);
		for (int i=0;i<visible;i++) lengthRows.Add((new(15,y-=28,300,27),firstRunner+i));
		lengthRows.Add((new(15,y-=27,300,26),-2));
		if (r!=null && r.Mode==RoutingMode.Shortest)
		{
			lengthRows.Add((new(15,y-30,148,27),-3));
			lengthRows.Add((new(166,y-30,149,27),-4));
		}
	}

	private Guid RowId(int index) => builder.Routing is {} r ? r.Sources[index].Id : project.Runners[index].Id;

	private void FrameRunner(int index)
	{
		var r=builder.Routing;
		var tube=r?.Answer?.Pipes[index].Tube ?? viewport.Routes.FirstOrDefault(x=>x.Id==RowId(index));
		if (tube==null || tube.Segments.Length==0) return;
		var points=tube.Segments.SelectMany(x=>new[] { x.A,x.B }).ToArray();
		var center=points.Aggregate(CadPoint3.Zero,(sum,p)=>sum+p)/points.Length;
		viewport.FrameCurve(center,points.Max(p=>(center-p).Length)+tube.Segments[0].Radius);
	}

	private void RunnerAction(string action,int i)
	{
		ui.FinishCurveField();
		var id=RowId(i);
		if (action=="Frame runner") { afterBuild = null; FrameRunner(i); return; }
		if (builder.Routing is {} r)
		{
			r.Selected=i;
			if (action=="Isolate runner") { r.Isolate=!r.Isolate; return; }
			if (action=="Edit curve") { ui.SetStatus("Apply or discard the routing preview before editing curves."); return; }
			if (action=="Toggle route lock") RouteAction(r.Intent(i).Locked?"Unlock runner":"Lock runner");
			if (action=="Tune length" || r.Mode==RoutingMode.Shortest && r.Page!=1) RouteAction("Length");
			ui.Inspect(true);
			return;
		}
		if (DeferInteraction($"{action} ({project.Runners[i].Name})", () => RunnerAction(action, i))) return;
		SelectRunner(id);
		if (action is "Isolate runner" or "Edit curve")
		{
			if (builder.Tool!=BuildTool.CurveEdit) SwitchTool(BuildTool.CurveEdit);
			viewport.Isolated=action=="Isolate runner" && viewport.Isolated!=id ? id : null;
			ui.Inspect(true);
			return;
		}
		if (project.ActiveCollectorSystem is not { CompactRadial:true } system)
		{
			ui.Inspect(true);
			ui.SetStatus("Connect this runner to a compact collector to tune its length.");
			return;
		}
		BeginRouting(system,id);
		if (action=="Toggle route lock") RouteAction(builder.Routing.Intent(builder.Routing.Selected).Locked?"Unlock runner":"Lock runner");
	}

	private bool HandleLengthRows(Vector2 mouse,bool click)
	{
		if (builder.Routing is {} session) session.Hover=null;
		viewport.HoverRunner=null;
		if (menu!=null || viewport.PointerBusy || viewport.Dragging!=null) return false;
		foreach (var (rect,i) in lengthRows)
		{
			if (!rect.Contains(mouse)) continue;
			if (scrollDelta!=0) firstRunner=Math.Max(0,firstRunner-Math.Sign(scrollDelta));
			if (i>=0)
			{
				if (builder.Routing is {} r) r.Hover=i;
				else viewport.HoverRunner=RowId(i);
				if (input.WasMouseButtonPressed(MouseButton.Right))
				{
					menuRunner=i;
					contextPosition=new(mouse.X,Math.Max(200,mouse.Y));
					menu="Runner actions";
				}
			}
			if (!click) return true;
			if (i==-1) lengthsCollapsed=!lengthsCollapsed;
			else if (i==-3) TryOperation(()=>RouteAction("Match longest"));
			else if (i==-4) TryOperation(()=>RouteAction("Reset extras"));
			else if (i>=0)
			{
				long now=Environment.TickCount64;
				bool twice=lastRunnerClick==i && now-runnerClickTime<390;
				lastRunnerClick=i; runnerClickTime=now;
				TryOperation(()=>RunnerAction(twice?"Frame runner":"Select runner",i));
			}
			return true;
		}
		return false;
	}

	private void DrawRunnerLengths(RenderPass pass,float w,float h)
	{
		var r=builder.Routing;
		double min=double.PositiveInfinity,max=0;
		bool equal=r?.Mode==RoutingMode.EqualLength;
		if (!lengthsCollapsed)
		{
			if (r?.Answer is {} answer) { min=0; max=answer.Spread; }
			else if (r==null)
			{
				foreach(var runner in project.Runners)
				{
					var measurement=CurrentLength(runner);
					if (measurement.Available) { min=Math.Min(min,measurement.Millimetres); max=Math.Max(max,measurement.Millimetres); }
				}
			}
		}
		foreach (var (rect,i) in lengthRows)
		{
			float x=rect.X,y=rect.Y;
			bool active=i>=0 && (r==null?ActiveRunner?.Id==RowId(i):r.Selected==i);
			bool hot=rect.Contains(input.MousePosition);
			pass.FillRectangle(x,y,rect.Width,rect.Height,active?new Color(92,64,28):hot?new Color(52,65,78):i<0?Ink:Slate);
			void Text(float offset,string value,Color color) => pass.DrawText(font,new(x+offset,y+7),value,color,13);
			if (i==-1)
			{
				Text(10,lengthsCollapsed?"+  RUNNERS":r==null?"-  RUNNERS":"- Port > In",TextColor);
				if (!lengthsCollapsed) Text(108,equal?"mm     Error    Min R":"mm     Extra    Min R",Muted);
			}
			else if (i==-2)
			{
				Text(10,double.IsFinite(min)?$"Spread {max-min:F1} mm":"Calculating...",Muted);
				Text(151,equal?"Click to select":"Click to tune",Accent);
			}
			else if (i==-3) Text(14,"Match longest",TextColor);
			else if (i==-4) Text(14,"Reset extras",TextColor);
			else
			{
				var id=RowId(i);
				var pipe=r?.Answer?.Pipes[i];
				var intent=r?.Intent(i)??project.Runners[i].LengthIntent;
				var value=r==null ? CurrentLength(project.Runners[i]) : default;
				double? length=pipe?.Length ?? (value.Available ? value.Millimetres : null);
				double offset=equal ? (length-r.Answer?.Target)??0 : intent.Extra;
				bool changed=pipe!=null && r.Sources[i].Previous is {} old && !SameRoute(old,pipe.Spans);
				if (changed) pass.FillRectangle(x+293,y+7,3,13,Accent);
				var rgb=RunnerPalette[i%RunnerPalette.Length];
				pass.FillRectangle(x+4,y+4,4,19,new Color((byte)rgb.X,(byte)rgb.Y,(byte)rgb.Z));
				string name=r==null?project.Runners[i].Name.Replace("Runner - ",""):$"{i+1} > {r.Slot(i)+1}";
				bool warning=value.Invalid || equal && Math.Abs(offset)>r.Settings.Tolerance || r?.Answer?.Tuning is {} t && Math.Abs(t[i].Error)>r.Settings.Tolerance;
				Text(14,(warning?"!":intent.Locked?"#":r?.Pins.ContainsKey(i)==true?"*":"")+name[..Math.Min(name.Length,10)],warning?new Color(255,120,87):active?Accent:TextColor);
				Text(98,length is double l?$"{l,6:F1}":"   ...",TextColor);
				Text(165,$"{offset,6:+0.#;-0.#;0}",Math.Abs(offset)>0.01?Accent:Muted);
				var rad=pipe?.Radius ?? CachedRadius(id);
				Text(233,double.IsFinite(rad)?$"{rad,6:F1}":"    --",Muted);
			}
		}
	}

	private readonly Dictionary<Guid,(RunnerEvaluationResult Source,double Radius)> lengthRadii=new();
	private double CachedRadius(Guid id)
	{
		if (!evaluations.TryGetValue(id,out var eval) || eval.EditFeatures==null) return double.NaN;
		if (lengthRadii.TryGetValue(id,out var entry) && ReferenceEquals(entry.Source,eval)) return entry.Radius;
		double radius=eval.EditFeatures.Where(f=>f.Kind==RunnerFeatureKind.CubicBezier)
			.Select(f=>CubicSpan.From(f).MinimumRadius()).DefaultIfEmpty(double.NaN).Min();
		lengthRadii[id]=(eval,radius);
		return radius;
	}
}
