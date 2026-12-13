using System.Numerics;
using FishGfx.Graphics;

namespace FishGfx.ManifoldCad;

internal sealed partial class ManifoldCadApplication
{
	private static readonly Color Ink = new(16, 21, 28, 248);
	private static readonly Color Slate = new(36, 44, 54, 248);
	private static readonly Color TextColor = new(216, 225, 233);
	private static readonly Color Muted = new(153, 170, 190);
	private static readonly Color Accent = new(255, 179, 62);
	private static readonly string[] Tools = ["Select", "Runner", "Collector", "Move", "Curve Edit"];
	private static readonly string[] Files = ["New Project", "Import STEP", "Import Reference Mesh", "Replace", "Open Project", "Save Project", "Save Draft", "Flange fillets", "Export STEP", "Export Fit Study STEP", "Export Gas", "Export CFD"];
	private static readonly string[] Views = ["Fit", "Ortho", "Top", "Front", "Right", "Bottom", "Back", "Left", "Isometric", "Along tangent", "Flange plane", "Collector plane", "Show Turbos", "Four views", "Gizmo", "Pick Ray"];
	private static readonly string[] Advanced = ["Add Node", "Arrange graph", "Row", "Circular", "Staggered"];
	private static readonly string[] Planes = ["XY", "XZ", "YZ"];
	private string menu;
	private readonly List<(CadRect Rect, string Name, bool Active)> buttons = new();
	private float HudBottom => builder.GraphOpen ? CadLayout.GraphHeight : 0;

	private void LayoutHud()
	{
		float w = window.Width, h = window.Height;
		buttons.Clear();
		void Top(float x, float width, string label, bool active = false) =>
			buttons.Add((new(x,h-40,width,32), label, active || menu == label));
		Top(158, 60, "File");
		Top(222, 60, "View");
		Top(286, 77, "Model", ui.ModelOpen);
		Top(367, 77, "Graph", builder.GraphOpen);
		Top(448, 98, "Inspector", ui.InspectorOpen && !ui.TurboOpen);
		Top(550, 104, "Reference", ui.ReferenceOpen);
		if(w>980) Top(658,72,"Turbo",ui.TurboOpen);
		if (!builder.Active && !viewport.EditingScan && w>1160 && !builder.GraphOpen)
		{
			Top(734,65,"Undo");
			Top(803,65,"Redo");
		}
		if (builder.GraphOpen && w > 1010) Top(734, 93, "Advanced");
		if (w > 920) Top(w-242, 92, "Fit");
		Top(w-146, 132, "Rebuild");
		for (int i = 0; i < Tools.Length; i++)
			buttons.Add((new((w-Tools.Length*141+4)/2+i*141, HudBottom+45, 137, 42), Tools[i], (int)builder.Tool == i));
		if (builder.Tool == BuildTool.Collector && !builder.Active)
			buttons.Add((new((w-360)/2, HudBottom+94, 178, 32), "Place & Auto Route", false));
		if (!ui.ReferenceOpen && builder.Tool is BuildTool.Move or BuildTool.Select or BuildTool.Collector && !builder.Active && project.ActiveCollectorSystem?.CompactRadial == true)
			buttons.Add((new(w/2+2, HudBottom+94, 178, 32), "Auto Route Runners", false));
		if (!ui.ReferenceOpen && builder.Tool is BuildTool.Select or BuildTool.Move && !builder.Active &&
			project.ActiveCollectorSystem?.CompactRadial==true && ActiveRunner!=null &&
			project.ActiveCollectorSystem.Inlets.Any(x=>x.Binding?.RunnerId==ActiveRunner.Id))
			buttons.Add((new((w-360)/2, HudBottom+94, 178, 32), "Tune length", false));
		if (HasSelectedSection && builder.Routing == null && (project.ActiveCollectorSystem == null || builder.Tool == BuildTool.CurveEdit))
			buttons.Add((new((w-154)/2, HudBottom+94, 154, 32), "Delete section", false));
		if (!viewport.EditingScan && builder.Draft==null && !Reviewing)
		{
			var center=CubeCenter;
			if (builder.Tool==BuildTool.CurveEdit)
				buttons.Add((new(center.X-64,center.Y-141,128,26),viewport.AdvancedHandles?"All handles":"Waypoints",viewport.AdvancedHandles));
			if (builder.Tool==BuildTool.CurveEdit) buttons.Add((new(center.X-64,center.Y-110,128,26),viewport.Pipes.ToString(),false));
			buttons.Add((new(center.X-64,center.Y-79,63,26),"Ortho",viewport.IsOrtho));
			if (builder.Tool==BuildTool.CurveEdit) buttons.Add((new(center.X+3,center.Y-79,61,26),"Quad",viewport.Quad));
		}
		StartButtons(w,h);
		RouteRows(h);
		if (menu=="Runner actions")
		{
			for(int i=0;i<runnerActions.Length;i++)
				buttons.Add((new(contextPosition.X,contextPosition.Y-(i+1)*32,208,32),runnerActions[i],false));
			return;
		}
		if (menu=="Curve")
		{
			for(int i=0;i<curveMenu.Length;i++)
				buttons.Add((new(contextPosition.X,contextPosition.Y-(i+1)*32,208,32),curveMenu[i],false));
			return;
		}
		if (menu == null) return;
		var entries = menu == "File" ? Files.Concat(Enumerable.Range(0,recentProjects.Count).Select(RecentEntry)).ToArray() : menu == "View" ? Views : Advanced;
		float x = menu == "File" ? 158 : menu == "View" ? 222 : 658;
		for (int i = 0; i < entries.Length; i++)
			buttons.Add((new(x,h-81-i*34,210,34),entries[i],entries[i] == "Flange fillets" && project.FlangeFillets || entries[i]=="Show Turbos" && project.View.ShowTurbos));
	}

	private bool HandleHud(Vector2 mouse)
	{
		LayoutHud();
		bool click = input.WasMouseButtonPressed(MouseButton.Left);
		if (autoImport && autoRenderedFrames < 2)
		{
			string target = autoRenderedFrames == 0 ? "File" : "Import STEP";
			CadRect rect = buttons.Single(button => button.Name == target).Rect;
			mouse = (rect.Minimum + rect.Maximum) * 0.5f;
			click = true;
		}
		if (ui.Modal)
		{
			if (input.WasKeyPressed(Key.Escape)) ui.CloseNewProject(false);
			return true;
		}
		if (afterBuild != null && !ui.Typing && menu == null && input.WasKeyPressed(Key.Escape))
		{
			afterBuild = null;
			ui.SetStatus("Queued action cancelled.");
			return true;
		}
		if (HandleTurbo(mouse,click)) return true;
		if (ui.ScrollInspector(mouse,scrollDelta)) return true;
		if (archDrag!=null) return HandleArch(mouse,click);
		if (HandleLengthRows(mouse,click)) return true;
		if (HandleArch(mouse,click)) return true;
		if (HandleViewCube(mouse)) return true;
		if (!Reviewing && !ui.Typing && input.WasKeyPressed(Key.V) && currentScan != null && loadingScan == null) ScanCommand("Visible");
		if (viewport.EditingScan)
		{
			if (input.WasKeyPressed(Key.Escape)) { ui.ClearFocus(); EndScanEdit(false); return true; }
			if (!ui.Typing && input.WasKeyPressed(Key.Backspace) && viewport.ScanTool is ReferenceTool.Match or ReferenceTool.Scale or ReferenceTool.Measure)
				ScanCommand("Undo");
			if (click && !ui.Covers(mouse)) ui.ClearFocus();
			return ui.Covers(mouse) || mouse.Y >= window.Height - 48 || mouse.Y < 94;
		}
		if (!builder.Active && builder.GraphOpen && CadLayout.Graph(window.Width).Contains(mouse) &&
			input.WasKeyPressed(Key.Escape) && !ui.Covers(mouse)) return false;
		if (input.WasKeyPressed(Key.Escape))
		{
			if (ui.Typing) { ui.FinishCurveField(true); ui.ClearFocus(); }
			else if (Reviewing) CancelProposal();
			else if (menu != null) menu = null;
			else if (!viewport.CancelActiveIm3dManipulation() && !CancelGizmoDraft() && !viewport.CancelBezierDraft())
			{
				if (builder.Tool == BuildTool.CurveEdit && builder.Draft != null) CancelExtension();
				else if (builder.Active || builder.Tool != BuildTool.Select) SwitchTool(BuildTool.Select);
				else if (ui.ReferenceOpen) ui.ShowReference(false);
				else if (ui.InspectorOpen) ui.Inspect(false);
				else if (ui.ModelOpen) ui.ToggleModel();
			}
			return true;
		}
		if (!ui.Typing && !viewport.PointerBusy)
		{
			for (int i = 0; i < Tools.Length; i++)
				if (input.WasKeyPressed((Key)((int)Key.Alpha1 + i)) && (int)builder.Tool != i) SwitchTool((BuildTool)i);
			if (!builder.Active && builder.Tool != BuildTool.CurveEdit && Ctrl && (input.WasKeyPressed(Key.Z) || input.WasKeyPressed(Key.Y)))
				TryOperation(() => HistoryStep(input.WasKeyPressed(Key.Y)));
			if ((builder.Tool == BuildTool.Move || builder.Routing?.Layout != null) && input.WasKeyPressed(Key.R)) ui.Execute("Gizmo");
		}
		for (int i = buttons.Count - 1; i >= 0; --i)
		{
			var button = buttons[i];
			if (!button.Rect.Contains(mouse)) continue;
			if (click) Activate(button.Name);
			return true;
		}
		if (menu != null) { if (click) menu = null; return true; }
		if (mouse.Y >= window.Height - 48 || ui.Covers(mouse) ||
			(mouse.Y >= HudBottom && mouse.Y < HudBottom+38)) return true;
		if (click) ui.ClearFocus();
		return false;
	}

	private void Activate(string name)
	{
		ui.ClearFocus();
		if (menu=="Runner actions")
		{
			menu=null;
			if (runnerActions.Contains(name)) TryOperation(()=>RunnerAction(name,menuRunner));
			return;
		}
		if (menu=="Curve")
		{
			menu=null;
			if (curveMenu.Contains(name)) TryOperation(()=>ContextAction(name));
			return;
		}
		if (name is "File" or "View" or "Advanced")
		{
			menu = menu == name ? null : name;
			return;
		}
		menu = null;
		int tool = Array.IndexOf(Tools, name);
		if (tool >= 0) { if ((int)builder.Tool != tool) SwitchTool((BuildTool)tool); return; }
		if (!builder.Active && name.StartsWith("Recent "))
		{
			for(int i=0;i<recentProjects.Count;i++)
				if (name==RecentEntry(i)) { OpenProject(recentProjects[i]); return; }
			return;
		}
		if (name == "New Project")
		{
			ui.ConfirmNewProject(project.View.Reference != null || loadingScan != null, () => TryOperation(NewProject));
			return;
		}
		if (builder.Draft?.IsExtension == true && name == "Inspector") return;
		if (Enum.TryParse<CadStandardView>(name,out var standard)) { viewport.SetView(standard); return; }
		if(name=="Turbo") { TryOperation(()=> { if(ui.TurboOpen) TurboAction("Close"); else OpenTurbo(); }); return; }
		if(name=="Show Turbos") { project.View.ShowTurbos=!project.View.ShowTurbos; return; }
		if (builder.Active && name is not ("Fit" or "Ortho" or "Top" or "Front" or "Right" or "Inspector"))
		{
			ui.SetStatus("Finish construction or press Esc before changing the project.", true);
			return;
		}
		switch (name)
		{
			case "Undo": case "Redo": TryOperation(()=>HistoryStep(name=="Redo")); break;
			case "Tune length": TryOperation(()=>BeginRouting(project.ActiveCollectorSystem,ActiveRunner.Id)); break;
			case "Arrange graph": nodeCanvas.Arrange(ActiveGraph,CadLayout.Graph(window.Width)); break;
			case "Import flange STEP": ui.Execute("Import STEP"); break;
			case "Open project file": ui.Execute("Open Project"); break;
			case "Place & Auto Route": TryOperation(() => BeginRouting(null)); break;
			case "Auto Route Runners": TryOperation(() => BeginRouting(project.ActiveCollectorSystem)); break;
			case "All handles": case "Waypoints": viewport.AdvancedHandles=!viewport.AdvancedHandles; break;
			case "Transparent": case "Solid": case "Centerlines": CurveAction(name); break;
			case "Quad": case "Four views":
				if (builder.Tool!=BuildTool.CurveEdit) SwitchTool(BuildTool.CurveEdit);
				viewport.SetQuad(!viewport.Quad);
				break;
			case "Along tangent": TryOperation(()=>viewport.Align(Session().Feature.ExitFrame)); break;
			case "Flange plane":
				if (evaluation?.EditFeatures?.FirstOrDefault() is { } first) viewport.Align(first.EntryFrame);
				break;
			case "Collector plane":
				if (project.ActiveCollectorSystem is { } collector) viewport.Align(collector.OutletFrame);
				break;
			case "Delete section": TryOperation(DeleteSelectedSection); break;
			case "Reference": ui.ShowReference(!ui.ReferenceOpen); break;
			case "Flange fillets": TryOperation(() => SetFillets(!project.FlangeFillets, true)); break;
			case "Model":
				if (builder.Tool is BuildTool.Runner or BuildTool.Collector) SwitchTool(BuildTool.Select);
				ui.ToggleModel();
				break;
			case "Inspector": ui.Inspect(ui.TurboOpen || !ui.InspectorOpen); break;
			case "Graph":
				if (builder.Tool is not (BuildTool.Select or BuildTool.CurveEdit)) SwitchTool(BuildTool.Select);
				builder.GraphOpen = !builder.GraphOpen;
				break;
			default: ui.Execute(name); break;
		}
	}

	private string Hint() => ui.TurboOpen ? "Drag rings    Shift  Fine    Ctrl  Snap 5 deg    F  Frame    H  Hide    Esc  Cancel    RMB  Orbit" : builder.Tool switch
	{
		BuildTool.Runner when builder.Draft == null => $"CLICK  Start at port     H  {(builder.AllPorts ? "Large ports" : "Show all holes")}     RMB  Orbit     MMB  Pan",
		BuildTool.Runner => $"{Planes[builder.Draft.Plane]}   LMB  Place    Shift  Height    Tab  Plane    F  Flip    Backspace  Undo point    Enter  Finish    Esc  Cancel",
		BuildTool.Collector when builder.Routing is { Layout: null } => "Click ports to toggle    H  All holes    Enter  Place collector    Esc  Cancel",
		BuildTool.Collector when builder.Routing is { Page:4 } => "Click a runner    Drag arch    Shift  Fine    Ctrl  Snap 5 mm    Esc  Cancel    RMB  Orbit",
		BuildTool.Collector when builder.Routing != null => "Drag outlet to reroute    R  Translate / rotate    Esc  Discard    RMB  Orbit",
		BuildTool.Collector => $"{builder.Selected.Count} ends    C  Layout [{builder.Layout}]    " + (builder.Collector == null
			? "Click ends    Enter  Preview    Esc  Cancel" : $"{Planes[collectorPlane]}   Tab  Plane    Shift  Height    R  Rotate    Enter  Connect    Esc  Cancel"),
		BuildTool.CurveEdit when builder.Draft != null => $"{Planes[builder.Draft.Plane]}   LMB  Extend    Shift  Height    Tab  Plane    Backspace  Undo point    Enter  Finish    Esc  Cancel",
		BuildTool.CurveEdit => "XYZ  Axis    Shift+XYZ  Plane    Ctrl  Snap    Alt  Free    F  Frame    Ctrl+Z/Y  History    RMB  Menu / Orbit",
		BuildTool.Move => "Drag gizmo    R  Translate / rotate    Esc  Cancel",
		_ => "LMB  Select    Double-click  Split curve    Delete  Remove section    RMB  Orbit    MMB  Pan    Wheel  Zoom",
	};

	private void DrawHud(RenderPass pass)
	{
		LayoutHud();
		float w = window.Width, h = window.Height;
		void Label(float x, float y, string text, Color color, float size = 14) =>
			pass.DrawText(font, new(x,y), text, color, size);
		pass.FillRectangle(0,h-48,w,48,Ink);
		pass.FillRectangle(0,h-48,w,1,Slate);
		pass.FillRectangle(16,h-33,4,19,Accent);
		Label(30,h-32,"MANIFOLD",TextColor,19);
		var progress = rebuildProgress ?? (Finishing ? new BuildProgress(finishStarted,"Fusing flange and testing outside fillets") : null);
		double seconds = progress == null ? 0 : (Environment.TickCount64 - progress.Started) / 1000.0;
		if (w > 1080)
		{
			bool stale = progress != null || (project.FlangeFillets && !FinishReady) || builder.Active || project.Runners.Any(r => !r.ExactBuild.IsCurrent)
				|| project.CollectorSystems.Any(c => !c.ExactBuild.IsCurrent);
			Label(w-357,h-30,progress != null ? $"BUILD {seconds:F0}s" : stale ? "DRAFT" : FinishReady ? $"R{finish.Radius:F1} mm" : "CURRENT",stale ? Accent : new Color(90,218,162));
		}
		pass.FillRectangle(0,HudBottom,w,36,Ink);
		Label(18,HudBottom+11,viewport.EditingScan ? ScanPrompt() + "     Esc  Cancel     RMB  Orbit     MMB  Pan" : Hint(),Muted,13);
		var mouse = input.MousePosition;
		if (autoDraw && builder.Draft?.Cursor is { } cursor)
		{
			var projected = viewport.Project(cursor);
			mouse = new Vector2(projected.X, projected.Y);
		}
		DrawWorkspace(pass,w,h);
		if (!ui.Modal && menu==null) { DrawArch(pass); DrawRunnerLengths(pass,w,h); }
		foreach (var (rect,name,active) in buttons)
		{
			if (viewport.EditingScan && Array.IndexOf(Tools,name) >= 0) continue;
			bool hover = rect.Contains(mouse);
			int tool = Array.IndexOf(Tools,name);
			pass.FillRectangle(rect.X,rect.Y,rect.Width,rect.Height,active ? Accent : hover ? new Color(58,72,86) : Slate);
			if (tool >= 0)
			{
				Color ink = active ? Ink : Accent;
				Label(rect.X+10,rect.Y+14,(tool+1).ToString(),ink,14);
				float x = rect.X+34, y = rect.Y+21;
				void Edge(float a,float b,float c,float d) =>
					pass.DrawLine(new Vertex2(new(x+a,y+b),ink),new Vertex2(new(x+c,y+d),ink),1.7f);
				switch (tool)
				{
					case 0: Edge(-5,7,-4,-6); Edge(-5,7,6,0); Edge(6,0,-4,-6); break;
					case 1: Edge(-7,-6,-2,-6); Edge(-2,-6,3,6); Edge(3,6,8,6); break;
					case 2: Edge(-6,-6,1,0); Edge(-6,6,1,0); Edge(1,0,7,0); break;
					case 4: Edge(-7,-5,-4,3); Edge(-4,3,4,5); Edge(4,5,7,-4); Edge(-6,-5,-9,-5); Edge(6,-4,9,-4); break;
					case 3: Edge(-7,0,7,0); Edge(0,-7,0,7); Edge(0,7,3,4); Edge(7,0,4,3); break;
				}
			}
			Label(rect.X+(tool >= 0 ? 49 : 12),rect.Y+(rect.Height-14)/2,name,active ? Ink : TextColor);
		}
		if (!ui.ReferenceOpen && menu == null && currentScan?.State is { Visible: true, Calibrated: false })
		{
			float scanEdge = w - (ui.InspectorOpen ? CadLayout.RightWidth : 0) - 140;
			pass.FillRectangle(scanEdge-198,h-118,183,25,Ink);
			Label(scanEdge-188,h-111,"SCAN  /  UNCALIBRATED",Accent,13);
		}
		string status = progress == null ? ui.Status : $"Rebuilding  {seconds:F1}s  /  {progress.Stage}";
		if (afterBuild != null) status += $"  /  {afterBuild.Label} queued (Esc to cancel)";
		if (status.Length > 0 && menu == null)
		{
			float x = ui.ModelOpen ? 276 : 15;
			int max = Math.Max(10, (int)((w-x-(ui.InspectorOpen || ui.ReferenceOpen ? 340 : 16))/7.6f));
			string text = status.ReplaceLineEndings(" ");
			if (text.Length > max) text = text[..(max-3)] + "...";
			pass.FillRectangle(x,h-88,text.Length*7.6f+24,28,Ink);
			Label(x+10,h-80,text,progress != null ? Accent : ui.Error ? new Color(255,115,91) : Muted,13);
		}
		if (!Reviewing && !viewport.EditingScan && menu == null && !ui.Modal)
		{
			if (builder.Draft==null) DrawCube(pass);
		}
		if (builder.Measurement != null && !ui.Covers(mouse))
		{
			float x = Math.Clamp(mouse.X+20,0,Math.Max(0,w-355));
			float y = Math.Clamp(mouse.Y-44,Math.Min(96,h/3),Math.Max(96,h-130));
			pass.FillRectangle(x,y,345,29,Ink);
			Label(x+10,y+8,builder.Measurement,builder.Warning ? new Color(255,98,80) : new Color(87,220,239),13);
		}
	}
}
