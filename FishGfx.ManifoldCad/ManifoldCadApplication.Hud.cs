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
	private static readonly string[] Files = ["Import STEP", "Import Reference Mesh", "Replace", "Open Project", "Save Project", "Save Draft", "Export STEP", "Export Gas", "Export CFD"];
	private static readonly string[] Views = ["Fit", "Ortho", "Top", "Front", "Right", "Gizmo", "Pick Ray"];
	private static readonly string[] Advanced = ["Add Node", "Row", "Circular", "Staggered"];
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
		Top(448, 98, "Inspector", ui.InspectorOpen);
		Top(550, 104, "Reference", ui.ReferenceOpen);
		if (builder.GraphOpen && w > 1010) Top(658, 93, "Advanced");
		if (w > 920) Top(w-242, 92, "Fit");
		Top(w-146, 132, "Rebuild");
		for (int i = 0; i < Tools.Length; i++)
			buttons.Add((new((w-Tools.Length*141+4)/2+i*141, HudBottom+45, 137, 42), Tools[i], (int)builder.Tool == i));
		if (HasSelectedSection)
			buttons.Add((new((w-154)/2, HudBottom+94, 154, 32), "Delete section", false));
		if (menu == null) return;
		var entries = menu == "File" ? Files : menu == "View" ? Views : Advanced;
		float x = menu == "File" ? 158 : menu == "View" ? 222 : 658;
		for (int i = 0; i < entries.Length; i++)
			buttons.Add((new(x,h-81-i*34,210,34),entries[i],false));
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
		if (ui.Modal) return true;
		if (!ui.Typing && input.WasKeyPressed(Key.V) && currentScan != null && loadingScan == null) ScanCommand("Visible");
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
			if (ui.Typing) ui.ClearFocus();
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
			if (builder.Tool == BuildTool.Move && input.WasKeyPressed(Key.R)) ui.Execute("Gizmo");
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
		if (name is "File" or "View" or "Advanced")
		{
			menu = menu == name ? null : name;
			return;
		}
		menu = null;
		int tool = Array.IndexOf(Tools, name);
		if (tool >= 0) { if ((int)builder.Tool != tool) SwitchTool((BuildTool)tool); return; }
		if (builder.Draft?.IsExtension == true && name == "Inspector") return;
		if (builder.Active && name is not ("Fit" or "Ortho" or "Top" or "Front" or "Right" or "Inspector"))
		{
			ui.SetStatus("Finish construction or press Esc before changing the project.", true);
			return;
		}
		switch (name)
		{
			case "Delete section": TryOperation(DeleteSelectedSection); break;
			case "Reference": ui.ShowReference(!ui.ReferenceOpen); break;
			case "Model":
				if (builder.Tool is BuildTool.Runner or BuildTool.Collector) SwitchTool(BuildTool.Select);
				ui.ToggleModel();
				break;
			case "Inspector": ui.Inspect(!ui.InspectorOpen); break;
			case "Graph":
				if (builder.Tool is not (BuildTool.Select or BuildTool.CurveEdit)) SwitchTool(BuildTool.Select);
				builder.GraphOpen = !builder.GraphOpen;
				break;
			default: ui.Execute(name); break;
		}
	}

	private string Hint() => builder.Tool switch
	{
		BuildTool.Runner when builder.Draft == null => $"CLICK  Start at port     H  {(builder.AllPorts ? "Large ports" : "Show all holes")}     RMB  Orbit     MMB  Pan",
		BuildTool.Runner => $"{Planes[builder.Draft.Plane]}   LMB  Place    Shift  Height    Tab  Plane    F  Flip    Backspace  Undo point    Enter  Finish    Esc  Cancel",
		BuildTool.Collector => $"{builder.Selected.Count} ends    C  Layout [{builder.Layout}]    " + (builder.Collector == null
			? "Click ends    Enter  Preview    Esc  Cancel" : $"{Planes[collectorPlane]}   Tab  Plane    Shift  Height    R  Rotate    Enter  Connect    Esc  Cancel"),
		BuildTool.CurveEdit when builder.Draft != null => $"{Planes[builder.Draft.Plane]}   LMB  Extend    Shift  Height    Tab  Plane    Backspace  Undo point    Enter  Finish    Esc  Cancel",
		BuildTool.CurveEdit => "Drag  Reshape    +  Extend    Double-click  Split    Delete  Remove section    Esc  Select    RMB  Orbit    MMB  Pan",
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
		if (w > 1080)
		{
			bool stale = builder.Active || project.Runners.Any(r => !r.ExactBuild.IsCurrent)
				|| project.CollectorSystems.Any(c => !c.ExactBuild.IsCurrent);
			Label(w-357,h-30,stale ? "DRAFT" : "CURRENT",stale ? Accent : new Color(90,218,162));
		}
		pass.FillRectangle(0,HudBottom,w,36,Ink);
		Label(18,HudBottom+11,viewport.EditingScan ? ScanPrompt() + "     Esc  Cancel     RMB  Orbit     MMB  Pan" : Hint(),Muted,13);
		var mouse = input.MousePosition;
		if (autoDraw && builder.Draft?.Cursor is { } cursor)
		{
			var projected = viewport.Project(cursor);
			mouse = new Vector2(projected.X, projected.Y);
		}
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
			pass.FillRectangle(w-198,h-118,183,25,Ink);
			Label(w-188,h-111,"SCAN  /  UNCALIBRATED",Accent,13);
		}
		if (ui.Status.Length > 0 && menu == null)
		{
			float x = ui.ModelOpen ? 276 : 15;
			int max = Math.Max(10, (int)((w-x-(ui.InspectorOpen || ui.ReferenceOpen ? 340 : 16))/7.6f));
			string text = ui.Status.ReplaceLineEndings(" ");
			if (text.Length > max) text = text[..(max-3)] + "...";
			pass.FillRectangle(x,h-88,text.Length*7.6f+24,28,Ink);
			Label(x+10,h-80,text,ui.Error ? new Color(255,115,91) : Muted,13);
		}
		if (builder.Tool == BuildTool.CurveEdit && !viewport.EditingScan && menu == null && !ui.Modal)
			DrawRunnerLengths(pass,w,h);
		if (builder.Measurement != null && !ui.Covers(mouse))
		{
			float x = Math.Clamp(mouse.X+20,0,Math.Max(0,w-355));
			float y = Math.Clamp(mouse.Y-44,Math.Min(96,h/3),Math.Max(96,h-130));
			pass.FillRectangle(x,y,345,29,Ink);
			Label(x+10,y+8,builder.Measurement,builder.Warning ? new Color(255,98,80) : new Color(87,220,239),13);
		}
	}
}
