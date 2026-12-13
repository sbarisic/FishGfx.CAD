using System.Numerics;
using FishGfx.Cad;
using FishGfx.Graphics;

namespace FishGfx.ManifoldCad;

internal sealed partial class ManifoldCadApplication
{

	private Guid turboId;
	private bool rodDetails, skipSlider;
	private TurboPlacement turboBefore;
	private TurboGrip? turboGrip;

	private TurboPlacement CurrentTurbo() => TurboPlacements().FirstOrDefault(p=>p.Id==turboId);
	private void OpenTurbo(Guid? preferred=null)
	{
		if(builder.Collector!=null) { ui.SetStatus("Connect the collector before clocking the turbo."); return; }
		if (builder.Draft!=null || Reviewing || viewport.EditingScan || builder.Routing is {Layout:null}) return;
		var id=builder.Routing?.Layout?.Id ?? preferred ?? project.ActiveCollectorSystem?.Id;
		var poses=TurboPlacements().ToArray();
		var p=poses.FirstOrDefault(x=>x.Id==id) ?? (builder.Routing==null ? poses.FirstOrDefault() : null);
		if(p==null) { ui.SetStatus("Select a compact collector with a G25 outlet.",true); return; }
		ui.FinishAngle(false);
		turboId=p.Id;
		project.View.ShowTurbos=true;
		ui.ShowTurbo();
		UpdateTurboPanel();
	}

	private void UpdateTurboPanel()
	{
		if(!ui.TurboOpen) return;
		var p=CurrentTurbo();
		if(p==null) { ui.Inspect(false); return; }
		var title=builder.Routing!=null?"AUTO ROUTE / TURBO":project.CollectorSystems.First(c=>c.Id==p.Id).Name;
		ui.TurboInfo(p,title.Length>25?title[..25]:title,builder.Routing!=null,rodDetails,TurboNotes(p));
	}

	private void StoreTurbo(TurboPlacement p,TurboOverlayState s)
	{
		if(builder.Routing is {} r && r.Layout?.Id==p.Id) r.Turbo=s;
		else project.View.Turbos[p.Id]=s;
	}

	private void CommitTurboDrag()
	{
		var before=turboBefore;
		turboBefore=null;
		turboGrip=null;
		if(before==null || CurrentTurbo() is not {} p || p.Id!=before.Id) return;
		if(before.Settings.InletDegrees==p.Settings.InletDegrees && before.Settings.CompressorDegrees==p.Settings.CompressorDegrees) return;
		if(builder.Routing is {} route)
		{
			route.TurboUndo.Push(before.Settings);
			route.TurboRedo.Clear();
			return;
		}
		static CurveEditHistory.State Snapshot(TurboPlacement value) => new([],Guid.Empty,null,null,
			Turbo:new(value.Id,value.Settings.InletDegrees,value.Settings.CompressorDegrees));
		curveHistory.Check(project);
		curveHistory.Record(Snapshot(before),Snapshot(p));
		curveHistory.Mark(project);
	}
	private void CancelTurboDrag()
	{
		if(turboBefore is {} p) StoreTurbo(p,p.Settings);
		turboBefore=null;
		turboGrip=null;
	}
	private void SetTurboNumber(int i,double value,bool drag)
	{
		if(skipSlider || CurrentTurbo() is not {} p || !double.IsFinite(value)) return;
		if(drag && Shift && turboGrip==null && i!=2)
		{
			var start=turboBefore?.Settings??p.Settings;
			var old=i==0?start.InletDegrees:start.CompressorDegrees;
			value=old+(value-old)*.1;
		}
		if(drag && Ctrl && i!=2) value=Math.Round(value/5)*5;
		turboBefore??=p;
		var s=p.Settings;
		StoreTurbo(p,i switch
		{
			0=>s with {InletDegrees=TurboPlacement.Wrap(value)},
			1=>s with {CompressorDegrees=TurboPlacement.Wrap(value)},
			_=>s with {Opacity=(int)Math.Clamp(value,10,100)}
		});
		if(!drag) CommitTurboDrag();
	}
	private void TurboAction(string action)
	{
		if(action=="Open") { OpenTurbo(); return; }
		if(CurrentTurbo() is not {} p) return;
		var s=p.Settings;
		switch(action)
		{
			case "Close": case "Back to route": ui.Inspect(builder.Routing!=null); return;
			case "Next":
				var all=TurboPlacements().ToArray();
				OpenTurbo(all[(Array.FindIndex(all,x=>x.Id==p.Id)+1)%all.Length].Id); return;
			case "Frame turbo": viewport.FocusTurbo(p); return;
			case "Along V-band": viewport.FocusTurbo(p,p.Inlet); return;
			case "Along shaft": viewport.FocusTurbo(p,new CadFrame(p.Inlet.Origin,p.Inlet.Normal,p.Inlet.Tangent)); return;
			case "V -5": case "V +5": SetTurboNumber(0,s.InletDegrees+(action=="V -5"?-5:5),false); return;
			case "C -5": case "C +5": SetTurboNumber(1,s.CompressorDegrees+(action=="C -5"?-5:5),false); return;
			case "Reset V": SetTurboNumber(0,40,false); return;
			case "Reset C": SetTurboNumber(1,0,false); return;
			case "Rod details": rodDetails=!rodDetails; return;
			case "Show overlaps": ShowTurboHits(p); return;
			case "Export Fit Study STEP": ui.Execute(action); return;
			case "Visible": project.View.ShowTurbos=true; StoreTurbo(p,s with {Visible=!s.Visible}); return;
			case "Highlight hits": StoreTurbo(p,s with {Highlight=!s.Highlight}); return;
			default:
				int bit=action switch {"Turbine"=>1,"Bearing"=>2,"Compressor"=>4,"Wastegate"=>8,_=>0};
				StoreTurbo(p,s with {Parts=s.Parts^bit}); return;
		}
	}

	// Work in the projected basis of each ring. A nearly edge-on ring falls
	// back to sliding along its major axis rather than dividing by zero.
	private readonly record struct TurboGrip(int Index,Vector2 Center,Vector2 X,Vector2 Y,Vector2 Start)
	{
		internal Vector2 At(double a)=>Center+X*(float)Math.Cos(a)+Y*(float)Math.Sin(a);
		internal double Change(Vector2 p)
		{
			static float Cross(Vector2 a,Vector2 b)=>a.X*b.Y-a.Y*b.X;
			var det=Cross(X,Y);
			if(Math.Abs(det)<450)
			{
				var axis=X.LengthSquared()>Y.LengthSquared()?X:Y;
				return Vector2.Dot(p-Start,Vector2.Normalize(axis));
			}
			var x=X; var y=Y;
			double Angle(Vector2 d)=>Math.Atan2(Cross(x,d),Cross(d,y));
			double delta=Angle(p-Center)-Angle(Start-Center);
			return Math.Atan2(Math.Sin(delta),Math.Cos(delta))*180/Math.PI;
		}
	}
	private CadRect TurboBounds()
	{
		var b=CadLayout.Viewport(window.Width,window.Height,builder.GraphOpen);
		return viewport.Quad?CadViewport.PanelRect(b,viewport.Pane):b;
	}
	private IEnumerable<TurboGrip> Rings(TurboPlacement p)
	{
		if(!project.View.ShowTurbos || !p.Settings.Visible) yield break;
		var b=TurboBounds();
		for(int i=0;i<2;i++)
		{
			var f=p.Inlet;
			var center=i==0?f.Origin:TurboPlacement.Point(f,new(-97,-46,70));
			var pos=viewport.Project(center);
			if(!CadViewport.IsProjectedPointInClip(pos)) continue;
			Vector2 c=new(pos.X,pos.Y);
			Vector2 Projected(CadPoint3 v)
			{
				var q=viewport.Project(center+v);
				return new Vector2(q.X,q.Y)-c;
			}
			var x=Projected(i==0?f.Normal:f.Binormal);
			var y=Projected(i==0?f.Binormal:f.Tangent);
			float scale=(i==0?58:76)/Math.Max(x.Length(),y.Length());
			if(float.IsFinite(scale)) yield return new(i,c+b.Minimum,x*scale,y*scale,default);
		}
	}
	private void DrawTurboRings(RenderPass pass)
	{
		if(CurrentTurbo() is not {} p) return;
		var b=TurboBounds();
		foreach(var ring in Rings(p))
		{
			var color=ring.Index==0?Accent:TurboModelDefinition.Colors[2];
			for(int i=0;i<72;i++)
			{
				var a=ring.At(i*Math.Tau/72);
				var end=ring.At((i+1)*Math.Tau/72);
				if(b.Contains(a)&&b.Contains(end)) pass.DrawLine(new Vertex2(a,color),new Vertex2(end,color),turboGrip?.Index==ring.Index?4:2);
			}
			var point=ring.At((ring.Index==0?p.Settings.InletDegrees:p.Settings.CompressorDegrees)*Math.PI/180);
			if(b.Contains(point)) pass.FillRectangle(point.X-5,point.Y-5,10,10,color);
		}
	}

	private bool HandleTurbo(Vector2 mouse,bool click)
	{
		bool down=input.IsMouseButtonDown(MouseButton.Left);
		if(!down) skipSlider=false;
		if(turboBefore!=null)
		{
			if(input.WasKeyPressed(Key.Escape))
			{
				skipSlider=down;
				CancelTurboDrag();
				return true;
			}
			if(turboGrip is {} g && CurrentTurbo() is {} p)
			{
				if(Vector2.DistanceSquared(mouse,g.Start)>=9)
				{
					double start=g.Index==0?turboBefore.Settings.InletDegrees:turboBefore.Settings.CompressorDegrees;
					SetTurboNumber(g.Index,start+g.Change(mouse)*(Shift?.1:1),true);
				}
				else StoreTurbo(p,turboBefore.Settings);
			}
			if(!down) CommitTurboDrag();
			return true;
		}
		if(menu!=null || viewport.EditingScan || viewport.PointerBusy || viewport.Dragging!=null || Reviewing) return false;
		if(ui.TurboOpen)
		{
			if(input.WasKeyPressed(Key.Escape))
			{
				if(ui.Typing){ ui.FinishAngle(true); ui.ClearFocus(); }
				else TurboAction("Close");
				return true;
			}
			if(!ui.Typing)
			{
				if(input.WasKeyPressed(Key.F)){TurboAction("Frame turbo");return true;}
				if(input.WasKeyPressed(Key.H)){TurboAction("Visible");return true;}
				if(Ctrl && (input.WasKeyPressed(Key.Z)||input.WasKeyPressed(Key.Y)))
				{
					bool redo=input.WasKeyPressed(Key.Y);
					if(builder.Routing is {} r)
					{
						if((redo?r.TurboRedo:r.TurboUndo).TryPop(out var prev))
						{
							(redo?r.TurboUndo:r.TurboRedo).Push(r.Turbo);
							r.Turbo=r.Turbo with {InletDegrees=prev.InletDegrees,CompressorDegrees=prev.CompressorDegrees};
						}
					}
					else TryOperation(()=>HistoryStep(redo));
					return true;
				}
			}
		}
		if(!click || ui.Covers(mouse) || !TurboBounds().Contains(mouse) || buttons.Any(b=>b.Rect.Contains(mouse))) return false;
		if(ui.TurboOpen && CurrentTurbo() is {} active)
		{
			foreach(var ring in Rings(active))
				if(Enumerable.Range(0,96).Any(i=>Vector2.DistanceSquared(mouse,ring.At(i*Math.Tau/96))<=64))
				{
					ui.FinishAngle(false);
					turboBefore=CurrentTurbo();
					turboGrip=ring with { Start=mouse };
					return true;
				}
		}
		if(builder.Tool==BuildTool.Select && !builder.Active && viewport.PickTurbo(TurboBounds(),mouse) is Guid id)
		{
			OpenTurbo(id);
			return true;
		}
		return false;
	}
}
