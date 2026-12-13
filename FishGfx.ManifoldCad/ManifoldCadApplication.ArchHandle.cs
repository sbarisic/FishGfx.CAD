using System.Numerics;
using FishGfx.Cad;
using FishGfx.Graphics;

namespace FishGfx.ManifoldCad;

internal sealed partial class ManifoldCadApplication
{
	private sealed record ArchGrip(AutoRouteSession Session, int Index, Vector2 Center, Vector2 Axis,
		double Height, Func<double,CubicSpan[]> Raise);
	private ArchGrip archDrag;
	private Vector2 archStart;
	private double archChange, archLength;
	private CubicSpan[] archGhost;

	private Vector2 RouteScreen(CadPoint3 p)
	{
		var v=viewport.Project(p);
		return new Vector2(v.X,v.Y)+CadLayout.Viewport(window.Width,window.Height,builder.GraphOpen).Minimum;
	}

	private ArchGrip ArchHandle()
	{
		if (builder.Routing is not { Page:4, Answer.Tuning: {} tuning } r || !ui.InspectorOpen ||
			r.Intent(r.Selected).Locked || r.Sources[r.Selected].Protected || viewport.PointerBusy) return null;
		int i=r.Selected;
		var pipe=r.Answer.Pipes[i];
		var end=r.Layout.GetWorldInletFrame(r.Layout.Inlets[pipe.Slot]);
		var start=r.Sources[i].Start;
		if ((start.Origin-end.Origin).Length<0.001) return null;
		var up=RunnerPathGenerator.ArchAxis(start,end,r.Layout.OutletFrame.Tangent);
		if (tuning[i].Height<0) up=up*(-1);
		var middle=pipe.Spans.Length/2;
		var apex=pipe.Spans[middle].At(pipe.Spans.Length%2==0?0:0.5);
		var center=RouteScreen(apex);
		var axis=(RouteScreen(apex+up*10)-center)/10;
		if (axis.LengthSquared()<0.01f || !float.IsFinite(axis.LengthSquared())) return null;
		return new(r,i,center,axis,Math.Abs(tuning[i].Height),RunnerArchSolver.Raise(pipe.Spans,up));
	}

	private bool HandleArch(Vector2 mouse,bool click)
	{
		if (archDrag==null)
		{
			if (menu!=null || ui.Covers(mouse) || ArchHandle() is not {} grip ||
				Vector2.DistanceSquared(mouse,grip.Center)>14*14) return false;
			if (click)
			{
				ui.FinishCurveField();
				if (grip.Session.Answer==null) return true;
				archStart=mouse;
				archDrag=grip;
				archChange=0;
			}
			return true;
		}
		var g=archDrag;
		var r=g.Session;
		if (input.WasKeyPressed(Key.Escape) || builder.Routing!=r || r.Selected!=g.Index || r.Answer==null)
		{
			archDrag=null;
			archGhost=null;
			return true;
		}
		var delta=mouse-archStart;
		archChange=delta.LengthSquared()<9 ? 0 : Vector2.Dot(delta,g.Axis)/g.Axis.LengthSquared()*(Shift?0.1:1);
		if (Ctrl) archChange=Math.Round(archChange/5)*5;
		archChange=Math.Clamp(archChange,-g.Height,Math.Max(0,2000-g.Height));
		archGhost=g.Raise(archChange);
		archLength=r.Drafts[g.Index].Loft+archGhost.Sum(s=>RunnerLength.ArcLength(s));
		if (!input.IsMouseButtonDown(MouseButton.Left))
		{
			archDrag=null;
			archGhost=null;
			if (Math.Abs(archChange)>0.001)
			{
				if (r.Intent(g.Index).ManualHeight.HasValue && g.Height+archChange>0)
					TryOperation(()=>SetTune(r,null,g.Height+archChange));
				else TryOperation(()=>SetTune(r,Math.Max(0,archLength-r.Baseline.Answer.Pipes[g.Index].Length),null));
			}
		}
		return true;
	}

	private void DrawArch(RenderPass pass)
	{
		var g=archDrag??ArchHandle();
		if (g==null || g.Session!=builder.Routing) return;
		var p=g.Center+g.Axis*(float)(archDrag==null ? 0 : archChange);
		if (p.Y<110 || p.Y>window.Height-72 || ui.Covers(p)) return;
		var d=Vector2.Normalize(g.Axis);
		var n=new Vector2(-d.Y,d.X);
		void Line(Vector2 a,Vector2 b) => pass.DrawLine(new Vertex2(a,Accent),new Vertex2(b,Accent),2);
		Line(p-23*d,p+23*d);
		foreach (int sign in new[] {-1,1})
		{
			Line(p+sign*24*d,p+sign*16*d+n*6);
			Line(p+sign*24*d,p+sign*16*d-n*6);
		}
		pass.FillRectangle(p.X-7,p.Y-7,14,14,Ink);
		pass.FillRectangle(p.X-4,p.Y-4,8,8,Accent);
		string text=archDrag==null?"Drag arch":$"~{archLength:F1} mm";
		pass.FillRectangle(p.X+15,p.Y-11,98,23,Ink);
		pass.DrawText(font,p+new Vector2(22,-6),text,Accent,13);
	}

	private void PickPreview(AutoRouteSession r,Vector2 mouse,bool click)
	{
		if (r.Answer==null || viewport.PointerBusy) return;
		float best=16*16;
		for (int i=0;i<r.Sources.Count;i++)
		{
			if (r.Isolate && r.Selected!=i) continue;
			foreach (var s in r.Answer.Pipes[i].Tube.Segments)
			{
				var a=RouteScreen(s.A);
				var ab=RouteScreen(s.B)-a;
				var t=Math.Clamp(Vector2.Dot(mouse-a,ab)/Math.Max(1e-6f,ab.LengthSquared()),0,1);
				float distance=Vector2.DistanceSquared(mouse,a+t*ab);
				if (distance<best) { r.Hover=i; best=distance; }
			}
		}
		if (click && r.Hover is int index) RunnerAction("Select runner",index);
	}
}
